/*
  esp32cam_circle.ino - graduated-circle reader for the push-to system.

  An AI-Thinker ESP32-CAM watches a code band fixed around one of the
  telescope circles. The band is the GC9 scheme:
    - 9 fixed-pitch data cells carrying a 9-bit Gray code
      (288 codes on the HA circle: one cell = 5 min of hour angle,
       360 codes on the DEC circle: one cell = 30 arcmin)
    - one dark start marker 12 cells wide, followed by ONE white gap
      cell, so the marker can never merge with dark data cells. The
      longest possible dark run of data cells is 9 (all-ones), so the
      12-cell marker is always the widest dark run in the view.
      Adjacent code blocks are separated by at least one white cell.

  Marker: 12 cells wide. Data cells: pitch CAL_CELL_PX px.
  Guard: widest dark run must be ~12 cells, else decode fails.

  Decode per frame: threshold the code band, find the widest dark run
  (the marker), sample 9 fixed-width windows after it, threshold each
  average to a bit, Gray-decode, map to HA hours or DEC degrees.

  Flash with CIRCLE_AXIS set to AXIS_HA or AXIS_DEC, then point the
  host console at http://<this-ip>/pos which answers:

      AXIS=HA|DEC
      CODE=<decoded Gray index, 0..287 or 0..359>
      DELTA=<pointer offset from the strip centre, in 5-min sectors,
             or 'none' if the pointer was not measured>
      VALUE=<HA hours | DEC degrees> (fine when FINE=1, else coarse)
      FINE=<1 if VALUE uses the pointer offset, 0 for the coarse value>

  Band geometry (strip-column range, expected cell pitch in pixels)
  depends on camera-to-circle distance: calibrate CAL_CELL_PX and
  STRIP_COL_* first.
*/

#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <stdarg.h>
/*
  lwip statistics: tcp.xmit counts retransmitted segments. Multi-second
  /jpg send stalls with a single 'send=' phase = TCP retransmission
  timeouts on the WiFi link; this counter proves it per request.
*/
#include "lwip/stats.h"

#define AXIS_HA  0
#define AXIS_DEC 1
/*
  Compile-time axis selection: edit this line, or leave it and pass
  -DCIRCLE_AXIS=1 (AXIS_DEC) with
  arduino-cli compile --build-property "compiler.cpp.extra_flags=..."
  so the same file serves both cameras.
*/
#ifndef CIRCLE_AXIS
#define CIRCLE_AXIS AXIS_HA
#endif

/*
  Working framesize when PSRAM is available (decode geometry scales with
  the frame). SVGA (800x600) sustains ~5.6 fps with the OV3660 at 20 MHz
  XCLK / fixed exposure -- the biggest image that still meets the 5 fps
  target; XGA drops to ~2.8 fps. See GET /bench for the measured ladder.
*/
#ifndef CIRCLE_FRAMESIZE
#define CIRCLE_FRAMESIZE FRAMESIZE_SVGA
#endif

#define N_BITS 9

/*
  AI-Thinker ESP32-CAM pin map. The core does not define these; every
  sketch carries its own (see the CameraWebServer example's
  camera_pins.h). Guarded so other maps can replace them via -D.
*/
#ifndef PWDN_GPIO_NUM
#define PWDN_GPIO_NUM    32
#define RESET_GPIO_NUM   -1
#define XCLK_GPIO_NUM     0
#define SIOD_GPIO_NUM    26
#define SIOC_GPIO_NUM    27
#define Y9_GPIO_NUM      35
#define Y8_GPIO_NUM      34
#define Y7_GPIO_NUM      39
#define Y6_GPIO_NUM      36
#define Y5_GPIO_NUM      21
#define Y4_GPIO_NUM      19
#define Y3_GPIO_NUM      18
#define Y2_GPIO_NUM       5
#define VSYNC_GPIO_NUM   25
#define HREF_GPIO_NUM    23
#define PCLK_GPIO_NUM    22
#endif

#define MARKER_CELLS 12
#define GAP_CELLS 1
/*
  Geometry for radial code strips (parallel to the graduated bars),
  as on the real instrument (geometry.svg, standard scale: 5-min
  spacing = 7.4 mm, one cell = 0.5265 mm): the mobile part moves
  VERTICALLY through the FOV (the tangential direction is the camera's
  Y axis), the radial direction is X. A code strip is 27 cells laid
  out along X ([2 lead][12 marker][1 gap][9 Gray, MSB at the strip's
  left/inner end][3 tail]) = 14.2 mm, 2.0 mm tall tangentially
  (~3.9 cells), centered on its 5-min mark (one strip per 7.4 mm).
  The strips live in a radial band on the LEFT of the FOV; a drawn
  VERTICAL SEPARATOR LINE (VSEP, ~0.3 mm) separates the mobile part
  (codes + graduations) from the fixed part. The graduation ticks
  extend LEFTWARD from VSEP: long = 5-min ticks at each strip's
  height (~0.66 of the 5-min spacing D -- always more than D/2),
  short = 1-min ticks at the fifths (~D/3). The fixed pointer line
  runs parallel to the marks (horizontal) at a fixed height near
  mid-FOV, from the RIGHT FRAME BORDER all the way LEFT to VSEP -- it
  never crosses the tic band or the code band; the decoder reads the
  strip closest to that height.

  CAL_CELL_PX     radial cell pitch in px at 640 columns (VGA-
                  calibrated; scaled by width/640). Default 19 = the
                  measured FOV (13.5 mm tangential over 600 px -> 44.4
                  px/mm -> 18 mm radial over 800 px at SVGA -> 23.4
                  px/cell -> 18.7 at 640). With the default strip
                  region this is also the max (27 cells must fit it).
                  Runtime-adjustable without re-flashing via
                  GET /celpx?v=N (NVS-persisted; ?v=0 restores this
                  default).
  STRIP_COL_*     columns covered by the strips' radial extent
                  (scaled the same way). Defaults 50..580 cover the
                  16.13 mm code zone when it fills the 18 mm radial
                  FOV (aim: strip left edge at/near the FOV left
                  edge); the coverage scan runs over these columns
                  only, so the graduated marks (in their own band,
                  >= 16.73 mm from the strip's left edge) and the
                  pointer never enter it; the run-height filter
                  additionally rejects any thin horizontal artifact.
                  Check placement with /jpg + /debug band stats.
  CIRCLE_STRIP_FLIP  set to 1 if the data cells read opposite to the
                  painted order (window 0 = MSB = the data cell
                  nearest the marker by default).

  Fine reading: beyond the coarse whole-strip code (5-min / 0.5-deg
  resolution), the sketch measures the fixed pointer line's height
  inside the pointer zone (right of the rim; the only ink there) and
  refines VALUE by the pointer-vs-strip-centre offset, in sectors
  (5-min steps). Needs the pointer zone inside the frame, i.e. the
  full-anatomy framing (CAL_CELL_PX ~13); at the close framing the
  zone falls outside the frame and VALUE silently degrades to the
  coarse value (FINE=0 in /pos).
  POINTER_COL_START  first column of the pointer-zone scan, at the
                  640-column reference, scaled like the rest; the
                  scan runs from there to the RIGHT FRAME BORDER (the
                  pointer extends from VSEP to the border, so it is
                  the only ink in that band). Default 545 sits just
                  right of the VSEP line (rim/VSEP at 529 in the
                  full-anatomy framing at CAL ~13; VSEP ~0.3 mm =
                  ~8 px there). At the close framing the column falls
                  outside the frame and fine reading automatically
                  falls back to coarse (FINE=0 in /pos).
  SECTOR_CELLS    5-min spacing in cells (7.4 / 0.5265 mm): converts
                  the measured pointer-to-strip-centre offset in px
                  to sectors.
  CIRCLE_FINE_FLIP  FALLBACK only: the fine-correction direction is
                  normally learned automatically from the second code
                  strip in view (sticky in RAM, see autoDir in
                  decodeFb; /debug reports it as fine dir=). Set this
                  to 1 if codes increase UPWARD in the frame and the
                  FOV rarely shows two strips at once (default 0:
                  codes increase downward, as painted and as in the
                  test targets).
*/
#define CAL_CELL_PX 19
#define STRIP_COL_START 50
#define STRIP_COL_END 580
#define SECTOR_CELLS 14.056f
#ifndef POINTER_COL_START
#define POINTER_COL_START 545
#endif
#ifndef CIRCLE_STRIP_FLIP
#define CIRCLE_STRIP_FLIP 0
#endif
#ifndef CIRCLE_FINE_FLIP
#define CIRCLE_FINE_FLIP 0
#endif
/*
  Fine-reading processing parameters for the pointer zone. The codes
  are PRINTED (high contrast, predictable) but the graduations and the
  pointer are ENGRAVED on brass - contrast and background level can
  differ, so the pointer zone gets its own threshold and its own
  knobs. All three are runtime-tunable (and NVS-persisted) via
  GET /finecal: ?cov=F (min dark coverage fraction of the zone's
  columns for a pointer row), ?thin=F (max run height in cells for the
  pointer to count as thin), ?thr=N (manual zone threshold, 0 = auto
  Otsu over the zone's own pixels), ?default=1 restores these.
*/
#ifndef POINTER_COV_FRAC
#define POINTER_COV_FRAC 0.70f
#endif
#ifndef POINTER_THIN_FRAC
#define POINTER_THIN_FRAC 0.70f
#endif

const char* WIFI_SSID = "your-ssid";
const char* WIFI_PASS = "your-password";

/*
  Fixed address. Leave STATIC_IP empty for DHCP; set all three to pin
  the camera to a known address - the INDI driver and push_to.py
  defaults assume the HA reader at 192.168.4.1 and the DEC reader at
  192.168.4.2. All three must be set for static mode to engage.
*/
const char* STATIC_IP   = "192.168.1.41";
const char* STATIC_GW   = "192.168.1.1";
const char* STATIC_SN   = "255.255.255.0";

WebServer server(80);
camera_fb_t* fb = NULL;

bool camReady = false;
esp_err_t camErr = ESP_FAIL;
unsigned long camInitCount = 0;
unsigned long bmpGrabMs = 0;
unsigned long bmpSendMs = 0;
unsigned long bmpTotalMs = 0;
unsigned long bmpCount = 0;
size_t jpgLen = 0;
unsigned long jpgMs = 0;
unsigned long jpgGrabMs = 0;
unsigned long jpgConvMs = 0;
unsigned long jpgSendMs = 0;
unsigned long jpgCount = 0;
unsigned long posCount = 0;
unsigned long posFailCount = 0;
/* Fine-reading stats (/pos only, so /bench sweeps don't pollute them). */
unsigned long fineCount = 0;
unsigned long fineMiss = 0;
float lastFineDelta = NAN;
bool fineSeen = false;
/*
  Sensor orientation (GET /flip, NVS-persisted). Some OV3660 modules
  scan bottom-up: /jpg looks flipped upside down (mirrored, NOT
  rotated 180 deg). A vertical flip inverts the Y direction, i.e. the
  direction codes sweep and the fine-reading DELTA sign -- correct it
  at the sensor so the painted geometry (codes increasing downward,
  CIRCLE_FINE_FLIP 0) holds as in the test targets.
*/
int sensorVflip = 0;
int sensorHmirror = 0;
/* Pointer-zone processing parameters (GET /finecal, NVS-persisted). */
float pzCovFrac = POINTER_COV_FRAC;
float pzThinFrac = POINTER_THIN_FRAC;
int pzThrOverride = 0;     /* 0 = auto: Otsu over the zone's pixels */
int lastPzThr = -1;
unsigned long lastGetMs = 0;
unsigned long lastDecodeMs = 0;
unsigned long wifiDisc = 0;
unsigned long loopStalls = 0;
unsigned long maxLoopGapMs = 0;
/*
  Manual flash-LED control (GET /led): -1 = no manual state (the
  optional heartbeat blinker owns the pin), 0 = off, 1..255 = on at
  that PWM level. The flash LED is GPIO4 on the AI-Thinker board.
*/
int ledManual = -1;

/*
  Runtime-adjustable CAL_CELL_PX (GET /celpx). Holds the radial cell
  pitch in px at the 640-column reference, same units as the CAL_CELL_PX
  define (the compile-time value is the default); persisted in NVS so a
  calibrated value survives reboots and re-flash.
*/
int cellPx640 = CAL_CELL_PX;
Preferences prefs;

/*
  Bench heartbeat: blinks the on-board (flash) LED without blocking.
  Set to 0 to disable (recommended for the dome: the LED is bright and
  points at the circle).
*/
#define HEARTBEAT_LED_MS 0
#define HEARTBEAT_LED_PIN 4

/*
  Verbose serial logging. Every log line carries a [ uptime ] timestamp,
  so a stalled phase is visible by the gap between consecutive lines.
  Watch with the fixed monitor: dtr=off,rts=off (see README).

  What to look for when the device feels unresponsive:
   - "loop stall: N ms"     the single-threaded WebServer was blocked N ms
                            (a handler doing a slow grab/encode/send); every
                            other HTTP client queues behind it, and pings
                            can be delayed the same way. The [req] lines
                            before it show WHICH request did it and from
                            what address (rogue browser tab stuck on /bmp
                            or /jpg serializes everything).
   - "wifi DISCONNECTED"    link loss (reason code) - would explain
                            packet loss directly.
   - "beat" lines every 10 s  a MISSING beat means the whole loop is
                            starved; the heap/psram/rssi fields track
                            fragmentation and link quality.
   - "[decode] fb_get FAILED" / slow get= - sensor or driver problem.
   - "[jpg] conv=..."       frame2jpg time alone (measured 10.5 s once on
                            hardware - this line proves/disproves it).
*/
#ifndef VERBOSE_SERIAL
#define VERBOSE_SERIAL 1
#endif
/* Periodic heartbeat log line; 0 disables. */
#ifndef HEARTBEAT_LOG_MS
#define HEARTBEAT_LOG_MS 10000
#endif

#if VERBOSE_SERIAL
void logts(const char* fmt, ...) {
  unsigned long ms = millis();
  Serial.printf("[%6lu.%03lu] ", ms / 1000UL, ms % 1000UL);
  va_list ap;
  va_start(ap, fmt);
  Serial.vprintf(fmt, ap);
  va_end(ap);
}
#define VLOG(...) logts(__VA_ARGS__)
#else
#define VLOG(...) do {} while (0)
#endif

float angleFromCode(int n) {
  if (CIRCLE_AXIS == AXIS_HA) {
    if (n < 0 || n >= 288) return NAN;
    return (n * 5.0f) / 60.0f;
  }
  if (n < 0 || n >= 360) return NAN;
  return -90.0f + n * 0.5f;
}

/*
  Human-readable axis value: HH:MM.xxxx hours (HA) or DD:MM.xxxx
  degrees (DEC). For the VALUE_HM= reply line and the serial logs;
  VALUE= itself stays decimal for the machine consumers.
*/
String fmtHM(float v) {
  bool neg = v < 0;
  float a = neg ? -v : v;
  int units = (int)a;
  float mins = (a - units) * 60.0f;
  if (mins >= 59.9995f) {          /* rounding must not give MM=60 */
    units++;
    mins = 0.0f;
  }
  char buf[16];
  snprintf(buf, sizeof(buf), "%s%02d:%07.4f", neg ? "-" : "", units, mins);
  return String(buf);
}

uint16_t grayToBinary(uint16_t g) {
  uint16_t b = g;
  b ^= (b >> 8);
  b ^= (b >> 4);
  b ^= (b >> 2);
  b ^= (b >> 1);
  return b & ((1 << N_BITS) - 1);
}

int otsuThreshold(const uint32_t* hist, int total) {
  float sum = 0.0f;
  for (int i = 0; i < 256; i++) sum += (float)i * hist[i];
  float sumB = 0.0f;
  int wB = 0;
  int wF = total;
  float maxVar = -1.0f;
  int best = 127;
  for (int t = 0; t < 256; t++) {
    wB += hist[t];
    if (wB == 0) continue;
    wF = total - wB;
    if (wF == 0) break;
    sumB += (float)t * hist[t];
    float mB = sumB / wB;
    float mF = (sum - sumB) / wF;
    float var = (float)wB * (float)wF * (mB - mF) * (mB - mF);
    if (var > maxVar) {
      maxVar = var;
      best = t;
    }
  }
  return best;
}

int findWidestDarkRun(const uint8_t* v, int len, uint8_t thr, int* width_out) {
  int bestStart = -1;
  int bestW = 0;
  int curStart = -1;
  for (int i = 0; i <= len; i++) {
    bool dark = (i < len) && (v[i] <= thr);
    if (dark && curStart < 0) {
      curStart = i;
    } else if (!dark && curStart >= 0) {
      int w = i - curStart;
      if (w > bestW) {
        bestW = w;
        bestStart = curStart;
      }
      curStart = -1;
    }
  }
  *width_out = bestW;
  return bestStart;
}

/*
  Decode a radial code strip. The mobile pattern moves vertically in
  the FOV: the camera's Y axis is tangential, X radial. Steps: Otsu
  over the strip columns -> per-row dark coverage -> strip = the
  height-filtered coverage run closest to mid-FOV height (that is
  where the fixed pointer sits; the pointer itself stays right of the
  strip columns, and the height filter rejects any thin horizontal
  artifact) -> radial profile along the strip's rows -> Otsu +
  dark/white midpoint -> widest dark
  run (12-cell marker) with the 11..13-cell guard -> 9 Gray windows ->
  binary code.
*/
/*
  Last decode failure reason, for the HTTP error replies (cleared on
  success). Stage-by-stage so a 503 says exactly what failed:
  frame grab / strip-colum region / strip-in-view (coverage) / marker
  run / data windows. push_to.py shows it verbatim.
*/
char decodeErr[112];
/*
  Last fine-reading failure reason (cleared on fine success). Shown as
  a FINE_ERR= line in /pos when FINE=0 and in /debug; /pos consumers
  ignore unknown lines (they scan for VALUE=), so it is safe to add.
*/
char fineErr[128];
/*
  Fine-correction direction relative to the coarse code, learned from
  the second strip in view (see decodeFb): +1 = codes advance downward
  along +Y, -1 = upward, 0 = not determined yet. Sticky across frames.
*/
int autoDir = 0;

/*
  Decode the code strip occupying rows y0..y1 (exclusive) of the frame
  with the radial profile pipeline: average the strip's rows -> Otsu ->
  widest dark run (the 12-cell marker, 11..13-cell guard) -> 9 fixed
  windows after the gap -> Gray. Returns the code (0..2^N_BITS-1) or
  -1; *pitch_out (when non-NULL) gets the measured cell pitch in px.
  quiet=1 for the secondary-strip direction probe: clipped strips at
  the frame edge fail often and must not touch decodeErr.
*/
int decodeStripCode(camera_fb_t* fb, int cStart, int cEnd,
                    int y0, int y1, int cellPx, int quiet,
                    float* pitch_out) {
  const int w = fb->width;
  const int profLen = cEnd - cStart;
  const int sr = y1 - y0;
  static uint32_t hist[256];
  static uint8_t prof[1600];
  for (int x = 0; x < profLen; x++) {
    unsigned long acc = 0;
    for (int y = 0; y < sr; y++) {
      acc += fb->buf[(size_t)(y0 + y) * w + cStart + x];
    }
    prof[x] = (uint8_t)(acc / sr);
  }
  memset(hist, 0, sizeof(hist));
  for (int x = 0; x < profLen; x++) hist[prof[x]]++;
  int thr = otsuThreshold(hist, profLen);
  float darkSum = 0.0f;
  long darkCnt = 0;
  float whiteSum = 0.0f;
  long whiteCnt = 0;
  for (int v = 0; v < 256; v++) {
    if (!hist[v]) continue;
    if (v <= thr) {
      darkSum += (float)v * hist[v];
      darkCnt += hist[v];
    } else {
      whiteSum += (float)v * hist[v];
      whiteCnt += hist[v];
    }
  }
  float bitThr = thr;
  if (darkCnt > 0 && whiteCnt > 0) {
    bitThr = 0.5f * (darkSum / darkCnt + whiteSum / whiteCnt);
  }
  int markerW = 0;
  int markerStart = findWidestDarkRun(prof, profLen, thr, &markerW);
  if (markerStart < 0) {
    if (!quiet) {
      snprintf(decodeErr, sizeof(decodeErr),
               "no dark run in strip (thr=%d) - all white?", thr);
    }
    return -1;
  }
  if (markerW < 11 * cellPx || markerW > 13 * cellPx) {
    if (!quiet) {
      snprintf(decodeErr, sizeof(decodeErr),
               "widest dark run=%dpx, marker should be 11..13x cell=%dpx "
               "- CAL_CELL_PX? region covers marks?", markerW, cellPx);
    }
    return -1;
  }
  float pitch = (float)markerW / MARKER_CELLS;
  if (pitch_out) *pitch_out = pitch;
  uint16_t gray = 0;
  int bandStart = markerStart + markerW + (int)(GAP_CELLS * pitch + 0.5f);
  for (int i = 0; i < N_BITS; i++) {
    int x0 = bandStart + (int)(i * pitch + 0.5f);
    int x1 = bandStart + (int)((i + 1) * pitch + 0.5f);
    if (x0 < 0 || x1 <= x0 || x1 > profLen) {
      if (!quiet) {
        snprintf(decodeErr, sizeof(decodeErr),
                 "data cells run past strip end (bit %d ends %d, strip %dpx) "
                 "- pitch/calibration?", i, x1, profLen);
      }
      return -1;
    }
    unsigned long acc = 0;
    for (int x = x0; x < x1; x++) acc += prof[x];
    float avg = (float)acc / (x1 - x0);
    if (avg <= bitThr) {
#if CIRCLE_STRIP_FLIP
      gray |= (1 << i);
#else
      gray |= (1 << (N_BITS - 1 - i));
#endif
    }
  }
  return (int)grayToBinary(gray);
}

bool decodeFb(camera_fb_t* fb, int* code_out, float* delta_out) {
  if (delta_out) *delta_out = NAN;   /* fine offset in sectors */
  int w = fb->width;
  int h = fb->height;
  int cStart = (int)(STRIP_COL_START * w / 640.0f + 0.5f);
  int cEnd = (int)(STRIP_COL_END * w / 640.0f + 0.5f);
  int cols = cEnd - cStart;
  if (cStart < 0 || cols <= 0 || cEnd > w ||
          fb->len < (size_t)((size_t)h * w)) {
    snprintf(decodeErr, sizeof(decodeErr),
             "strip columns %d..%d out of frame %dx%d", cStart, cEnd, w, h);
    esp_camera_fb_return(fb);
    return false;
  }
  /*
    Geometry is calibrated for VGA (cellPx640 = CAL_CELL_PX units at 640
    columns; runtime-adjustable via GET /celpx); scale with the frame
    width (the radial direction is X). PSRAM-less modules get QVGA so
    the grayscale framebuffer fits in DRAM.
  */
  int cellPx = (int)(cellPx640 * w / 640.0f + 0.5f);
  if (cellPx < 1) cellPx = 1;

  /* uint32_t bins: a strip region can hold >65535 pixels of one level. */
  static uint32_t hist[256];
  static uint16_t rowcov[1200];
  memset(hist, 0, sizeof(hist));
  memset(rowcov, 0, sizeof(uint16_t) * h);

  /* Pass 1: level histogram over the strip columns -> global threshold. */
  for (int y = 0; y < h; y++) {
    const uint8_t* line = fb->buf + (size_t)y * w;
    for (int x = cStart; x < cEnd; x++) hist[line[x]]++;
  }
  int thr = otsuThreshold(hist, cols * h);

  /* Pass 2: dark coverage per row within the strip columns. */
  for (int y = 0; y < h; y++) {
    const uint8_t* line = fb->buf + (size_t)y * w;
    int cov = 0;
    for (int x = cStart; x < cEnd; x++) {
      if (line[x] <= thr) cov++;
    }
    rowcov[y] = (uint16_t)cov;
  }

  /*
    Strip rows: coverage runs of at least 30% of the columns (the
    marker alone gives 12/27 = 0.44 of the strip; the margin absorbs
    region-alignment slop) and at least 0.7 cells tall (the horizontal
    pointer line is thinner). Of the qualifying runs take the one
    closest to mid-height -- the fixed pointer selects the current
    strip -- and also track the second-best run: with a 2.66-sector
    FOV a neighbouring strip is almost always visible too, and its
    code tells which way codes advance along Y (fine-correction
    direction, see below).
  */
  int minCov = (int)(0.30f * cols);
  int minHeight = (int)(0.7f * cellPx);
  if (minHeight < 1) minHeight = 1;
  int stripY0 = -1, stripY1 = -1;
  int strip2Y0 = -1, strip2Y1 = -1;
  long bestDist = -1;
  long bestDist2 = -1;
  int rs = -1;
  /* diagnostics: best coverage seen and tallest run seen (any height) */
  int maxCov = 0;
  int maxRunH = 0;
  for (int y = 0; y <= h; y++) {
    bool good = (y < h) && (rowcov[y] >= minCov);
    if (y < h && rowcov[y] > maxCov) maxCov = rowcov[y];
    if (good && rs < 0) {
      rs = y;
    } else if (!good && rs >= 0) {
      if (y - rs > maxRunH) maxRunH = y - rs;
      if (y - rs >= minHeight) {
        long dist = (long)(rs + y) / 2 - h / 2;
        if (dist < 0) dist = -dist;
        if (bestDist < 0 || dist < bestDist) {
          bestDist2 = bestDist;
          strip2Y0 = stripY0;
          strip2Y1 = stripY1;
          bestDist = dist;
          stripY0 = rs;
          stripY1 = y;
        } else if (bestDist2 < 0 || dist < bestDist2) {
          bestDist2 = dist;
          strip2Y0 = rs;
          strip2Y1 = y;
        }
      }
      rs = -1;
    }
  }
  if (stripY0 < 0) {
    if (maxCov < minCov) {
      snprintf(decodeErr, sizeof(decodeErr),
               "nothing dark enough in strip columns "
               "(max_cov=%d/%d need=%d thr=%d) - exposure?",
               maxCov, cols, minCov, thr);
    } else {
      snprintf(decodeErr, sizeof(decodeErr),
               "no strip tall enough (max_run_h=%dpx need>=%dpx cell=%dpx) "
               "- only thin lines (pointer/marks) in view?",
               maxRunH, minHeight, cellPx);
    }
    esp_camera_fb_return(fb);
    return false;
  }

  /* Radial profile + marker + Gray decode, via the shared helper. */
  float pitch = 0.0f;
  int code = decodeStripCode(fb, cStart, cEnd, stripY0, stripY1,
                             cellPx, 0, &pitch);
  if (code < 0) {
    esp_camera_fb_return(fb);
    return false;
  }

  /*
    Direction of the fine correction, learned from the second strip
    in view: decode it and see whether the neighbouring code sits
    above or below the primary. Codes advance along the sweep
    direction (strip2 below strip1 with c2 = code+1 -> codes grow
    downward, dir=+1; c2 = code-1 -> dir=-1; mirrored above).
    Sticky in RAM: re-confirmed on nearly every frame since the FOV
    spans 2.66 sectors. Falls back to CIRCLE_FINE_FLIP when no
    second strip has been decoded yet.
  */
  if (strip2Y0 >= 0) {
    int c2 = decodeStripCode(fb, cStart, cEnd, strip2Y0, strip2Y1,
                             cellPx, 1, NULL);
    if (c2 >= 0) {
      int wrap = (CIRCLE_AXIS == AXIS_HA) ? 288 : 360;
      long dy = 0.5f * (strip2Y0 + strip2Y1 - 1) -
                0.5f * (stripY0 + stripY1 - 1);
      if (c2 == (code + 1) % wrap) {
        autoDir = (dy >= 0) ? 1 : -1;
      } else if (c2 == (code - 1 + wrap) % wrap) {
        autoDir = (dy >= 0) ? -1 : 1;
      }
    }
  }
  int dir = autoDir ? autoDir : (CIRCLE_FINE_FLIP ? -1 : 1);
  /*
    Fine reading: measure the fixed pointer line's height in the
    pointer zone (right of the rim; the only ink there) and express it
    as an offset from the decoded strip's centre, in sectors. Only
    runs THINNER than a strip count (the pointer line is 1-2 px in the
    real framing; a strip is >= 0.7 cells tall) and the run nearest
    mid-FOV height wins -- the pointer is mounted there. Every
    failure gets a reason in fineErr (shown as FINE_ERR= in /pos when
    FINE=0, and in /debug), with the numbers that matter:
    zone-in-frame / coverage vs threshold / run heights / delta range.
  */
  float delta = NAN;
  fineErr[0] = 0;
  /*
    The pointer runs from VSEP (just left of POINTER_COL_START) to the
    right frame border, so the scan goes from POINTER_COL_START to
    the frame edge -- no end constant to keep in sync with framing.
  */
  int pStart = (int)(POINTER_COL_START * w / 640.0f + 0.5f);
  int pEnd = w;
  int pcols = pEnd - pStart;
  if (pStart < 0 || pcols < 8) {
    snprintf(fineErr, sizeof(fineErr),
             "pointer zone col %d..%d out of frame %dx%d - full-anatomy "
             "framing (CAL~13) needed for fine",
             pStart, pEnd, w, h);
  } else {
    /*
      The pointer zone gets its OWN threshold: the graduations and
      pointer are engraved on brass (different contrast/background
      than the printed codes), so do NOT reuse the strip-column
      threshold. Otsu over the zone's own pixels, or a manual
      override (/finecal?thr=N).
    */
    memset(hist, 0, sizeof(hist));
    for (int y = 0; y < h; y++) {
      const uint8_t* line = fb->buf + (size_t)y * w;
      for (int x = pStart; x < pEnd; x++) hist[line[x]]++;
    }
    long pzTotal = (long)pcols * h;
    int pzThr = pzThrOverride > 0 ? pzThrOverride
                                  : otsuThreshold(hist, (int)pzTotal);
    lastPzThr = pzThr;
    long pzDark = 0;
    for (int v = 0; v <= pzThr; v++) pzDark += hist[v];
    int minCovP = (int)(pzCovFrac * pcols);
    if (minCovP < 1) minCovP = 1;
    int thinMax = (int)(pzThinFrac * cellPx);
    if (thinMax < 1) thinMax = 1;
    if (pzDark * 500 < pzTotal) {   /* < 0.2% dark: no pointer ink */
      snprintf(fineErr, sizeof(fineErr),
               "pointer zone: too few dark px (%ld/%ld thr=%d) - pointer "
               "not over the zone or contrast too low (/finecal?thr=)",
               pzDark, pzTotal, pzThr);
    } else {
      int prs = -1;
      long bestDistP = -1;
      int ptrY0 = -1, ptrY1 = -1;
      int pzMaxCov = 0;      /* best pointer-zone coverage seen */
      int maxThinH = 0;      /* tallest thin (pointer-like) run seen */
      int maxTallH = 0;      /* tallest run rejected as strip-like */
      for (int y = 0; y <= h; y++) {
        bool good = false;
        if (y < h) {
          const uint8_t* line = fb->buf + (size_t)y * w;
          int cov = 0;
          for (int x = pStart; x < pEnd; x++) {
            if (line[x] <= pzThr) cov++;
          }
          if (cov > pzMaxCov) pzMaxCov = cov;
          good = cov >= minCovP;
        }
        if (good && prs < 0) {
          prs = y;
        } else if (!good && prs >= 0) {
          if (y - prs < thinMax) {   /* thin run: pointer, not a strip */
            if (y - prs > maxThinH) maxThinH = y - prs;
            long distP = (long)(prs + y) / 2 - h / 2;
            if (distP < 0) distP = -distP;
            if (bestDistP < 0 || distP < bestDistP) {
              bestDistP = distP;
              ptrY0 = prs;
              ptrY1 = y;
            }
          } else if (y - prs > maxTallH) {
            maxTallH = y - prs;
          }
          prs = -1;
        }
      }
      if (pzMaxCov < minCovP) {
        snprintf(fineErr, sizeof(fineErr),
                 "pointer zone cols %d..%d: max_cov=%d/%d need=%d thr=%d "
                 "- pointer too faint (exposure?) or not over the zone "
                 "(/finecal cov=/thr=)",
                 pStart, pEnd, pzMaxCov, pcols, minCovP, pzThr);
      } else if (ptrY0 < 0) {
        snprintf(fineErr, sizeof(fineErr),
                 "pointer zone: dark runs but none thin (thin_max=%dpx, "
                 "rejected_up_to=%dpx, thin_limit=%dpx) - zone covers "
                 "strips/marks or pointer merged into a run (/finecal thin=)",
                 maxThinH, maxTallH, thinMax);
      } else {
        float ptrY = 0.5f * (ptrY0 + ptrY1 - 1);
        float stripY = 0.5f * (stripY0 + stripY1 - 1);
        float sectorPx = pitch * SECTOR_CELLS;
        /* dir: +1 codes advance downward (+Y), -1 upward (auto-learned). */
        delta = (float)dir * (ptrY - stripY) / sectorPx;
        /* Sanity: the pointer belongs to the decoded strip's sector. */
        if (delta > 0.55f || delta < -0.55f) {
          snprintf(fineErr, sizeof(fineErr),
                   "pointer offset %.2f sectors out of range "
                   "(ptrY=%.1f stripY=%.1f sectorPx=%.1f)",
                   delta, ptrY, stripY, sectorPx);
          delta = NAN;
        }
      }
    }
  }
  if (delta_out) *delta_out = delta;

  esp_camera_fb_return(fb);
  *code_out = code;
  decodeErr[0] = 0;
  return true;
}

bool decodeCircle(int* code_out, float* delta_out) {
  if (!camReady) return false;
  unsigned long t0 = millis();
  fb = esp_camera_fb_get();
  lastGetMs = millis() - t0;
  if (!fb) {
    snprintf(decodeErr, sizeof(decodeErr), "frame grab failed after %lu ms",
             lastGetMs);
    VLOG("[decode] %s\n", decodeErr);
    return false;
  }
  /* decodeFb releases the buffer itself on every path */
  unsigned long t1 = millis();
  bool ok = decodeFb(fb, code_out, delta_out);
  lastDecodeMs = millis() - t1;
  VLOG("[decode] get=%lu ms decode=%lu ms ok=%d code=%d delta=%s value=%s\n",
       lastGetMs, lastDecodeMs, (int)ok, ok ? *code_out : -1,
       ok && delta_out && !isnan(*delta_out) ?
       String(*delta_out, 3).c_str() : "none",
       ok ? fmtHM(angleFromCode(*code_out)).c_str() : "-");
  if (ok && delta_out && isnan(*delta_out) && fineErr[0]) {
    VLOG("[decode] fine: %s\n", fineErr);
  }
  return ok;
}

/*
  Wrap a route so every request is logged with its duration and the
  client's address (the Arduino WebServer serves ONE client at a time -
  a single slow or wedged request serializes everything else).
*/
#define ROUTE(path, fn) server.on(path, HTTP_GET, []() { \
    unsigned long t0 = millis(); \
    VLOG("[req] GET %s from %s\n", path, \
         server.client().remoteIP().toString().c_str()); \
    fn(); \
    VLOG("[req] %s done in %lu ms\n", path, millis() - t0); \
  })

/*
  Text response helper: mirrors every response on Serial, so the same
  information is available on the console (watch with dtr=off,rts=off --
  see README) and over HTTP.
*/
void reply(int code, String msg) {
  if (!msg.endsWith("\n")) msg += "\n";
  Serial.printf("[HTTP %d %s] %s", code, server.uri().c_str(), msg.c_str());
  server.send(code, "text/plain", msg);
}

void handlePos() {
  posCount++;
  int code = -1;
  float delta = NAN;
  if (!camReady) {
    posFailCount++;
    reply(503, "ERROR=camera not ready err=0x" +
          String((unsigned)camErr, HEX) + "\n");
    return;
  }
  if (!decodeCircle(&code, &delta)) {
    posFailCount++;
    reply(503, String("ERROR=") +
          (decodeErr[0] ? decodeErr : "decode failed") + "\n");
    return;
  }
  float value = angleFromCode(code);
  if (isnan(value)) {
    String msg = "ERROR=code out of range " + String(code) + "\n";
    reply(503, msg);
    return;
  }
  /*
    Fine reading: VALUE gets the pointer-refined angle when the
    pointer was measured (FINE=1), else the coarse whole-strip value
    (FINE=0). Consumers parsing VALUE keep working either way.
  */
  bool fine = !isnan(delta);
  if (fine) {
    if (CIRCLE_AXIS == AXIS_HA) {
      value = ((code + delta) * 5.0f) / 60.0f;
      if (value < 0) value += 24.0f;
    } else {
      value = -90.0f + (code + delta) * 0.5f;
    }
    fineCount++;
    lastFineDelta = delta;
    fineSeen = true;
  } else {
    fineMiss++;
  }
  String msg = "AXIS=";
  msg += (CIRCLE_AXIS == AXIS_HA) ? "HA" : "DEC";
  msg += "\nCODE=" + String(code);
  msg += "\nDELTA=";
  msg += fine ? String(delta, 5) : String("none");
  msg += "\nVALUE=";
  msg += String(value, 5);
  msg += "\nVALUE_HM=" + fmtHM(value);   /* human-readable HH:MM.xxxx */
  msg += "\nFINE=" + String(fine ? 1 : 0);
  if (!fine && fineErr[0]) {
    msg += "\nFINE_ERR=";
    msg += fineErr;      /* why the pointer was not measured */
  }
  msg += "\n";
  reply(200, msg);
}

void handleRaw() {
  posCount++;
  int code = -1;
  float delta = NAN;
  if (!camReady) {
    posFailCount++;
    reply(503, "ERROR=camera not ready err=0x" +
          String((unsigned)camErr, HEX) + "\n");
    return;
  }
  if (!decodeCircle(&code, &delta)) {
    posFailCount++;
    reply(503, String("ERROR=") +
          (decodeErr[0] ? decodeErr : "decode failed") + "\n");
    return;
  }
  reply(200, String(code) + "\n");
}

esp_err_t cameraInit() {
  /*
    Blob goes to PSRAM when the module has one (VGA grayscale needs a
    ~300 kB contiguous buffer, too big for DRAM); PSRAM-less clones get
    QVGA so the framebuffer fits in DRAM (decode scales geometry).
  */
  bool psram = psramFound();

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_GRAYSCALE;
  config.frame_size = psram ? CIRCLE_FRAMESIZE : FRAMESIZE_QVGA;
  config.jpeg_quality = 12;
  config.fb_count = 1;
  config.fb_location = psram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (camReady) {
    unsigned long tDeinit = millis();
    esp_camera_deinit();
    camReady = false;
    VLOG("[camera] deinit done in %lu ms\n", millis() - tDeinit);
  }
  unsigned long tInit = millis();
  esp_err_t err = esp_camera_init(&config);
  VLOG("[camera] init %s in %lu ms (try %lu)\n",
       err == ESP_OK ? "OK" : "FAILED", millis() - tInit, camInitCount + 1);
  camErr = err;
  camReady = (err == ESP_OK);
  camInitCount++;
  if (camReady) {
    sensor_t* s = esp_camera_sensor_get();
    /*
      Fixed exposure: AEC/AGC off, manual AEC value (OV3660/OV2640:
      0..1200). Tune with /debug's frame grab: dark cells should land
      well under ~100, white cells well over ~180 (see README).
    */
    s->set_exposure_ctrl(s, 0);
    s->set_aec_value(s, 300);
    s->set_gain_ctrl(s, 0);
    s->set_agc_gain(s, 0);
    s->set_awb_gain(s, 0);
    s->set_wb_mode(s, 0);
    s->set_special_effect(s, 0);
    /* Orientation correction (see /flip); defaults match the artwork. */
    s->set_vflip(s, sensorVflip);
    s->set_hmirror(s, sensorHmirror);
  }
  if (!camReady) {
    Serial.printf("camera init failed 0x%x (try %lu)\n", err, camInitCount);
  } else {
    VLOG("[camera] sensor configured: fixed exposure, gain 0\n");
  }
  return err;
}

void handleDebug() {
  unsigned long tDbg = millis();
  String msg;
  msg += "AXIS=";
  msg += (CIRCLE_AXIS == AXIS_HA) ? "HA" : "DEC";
  msg += "\n";
  msg += "cam_ready=" + String(camReady ? "yes" : "no") + "\n";
  msg += "cam_init_err=0x" + String((unsigned)camErr, HEX) + "\n";
  msg += "cam_init_tries=" + String(camInitCount) + "\n";
  msg += "psram_size=" + String(ESP.getPsramSize()) + "\n";
  msg += "psram_free=" + String(ESP.getFreePsram()) + "\n";
  msg += "heap_free=" + String(ESP.getFreeHeap()) + "\n";
  msg += "ip=" + WiFi.localIP().toString() + "\n";
  msg += "rssi=" + String(WiFi.RSSI()) + "\n";
  if (bmpCount) {
    msg += "bmp_frames=" + String(bmpCount) + " grab_ms=" +
           String(bmpGrabMs) + " send_ms=" + String(bmpSendMs) +
           " total_ms=" + String(bmpTotalMs) + "\n";
  }
  if (jpgLen) {
    msg += "jpg_len=" + String(jpgLen) + " jpg_grab_ms=" +
           String(jpgGrabMs) + " jpg_conv_ms=" + String(jpgConvMs) +
           " jpg_send_ms=" + String(jpgSendMs) + " jpg_ms=" +
           String(jpgMs) + "\n";
  }
  msg += "pos_count=" + String(posCount) + " pos_fail=" +
         String(posFailCount) + "\n";
  msg += "last_get_ms=" + String(lastGetMs) + " last_decode_ms=" +
         String(lastDecodeMs) + "\n";
  msg += "wifi_status=" + String(WiFi.status()) + " wifi_disc=" +
         String(wifiDisc) + "\n";
  msg += "loop_stalls=" + String(loopStalls) + " loop_max_gap_ms=" +
         String(maxLoopGapMs) + "\n";
  msg += "led=" + String(ledManual > 0 ? "on level=" + String(ledManual)
                                       : String("off")) + "\n";
  msg += "celpx=" + String(cellPx640) +
         (cellPx640 == CAL_CELL_PX ? String(" (default)") : String("")) +
         "\n";
  msg += "vflip=" + String(sensorVflip) + " hmirror=" +
         String(sensorHmirror) + "\n";
  msg += "fine=" + String(fineCount) + "/" + String(fineMiss) +
         " dir=" +
         String(autoDir > 0 ? "+1" : (autoDir < 0 ? "-1" : "unknown")) +
         " last_delta=";
  msg += fineSeen ? String(lastFineDelta, 3) : String("none");
  msg += "\n";
  msg += "fine_err=";
  msg += fineErr[0] ? fineErr : "none";
  msg += "\n";
  msg += "finecal cov=" + String(pzCovFrac, 2) + " thin=" +
         String(pzThinFrac, 2) + " thr=";
  msg += pzThrOverride > 0 ? String(pzThrOverride) : String("auto");
  msg += " last_pz_thr=" + String(lastPzThr) + "\n";
#if LWIP_STATS && TCP_STATS
  /*
    tcp_xmit = retransmitted TCP segments since boot. Growing fast =
    the WiFi link is dropping frames (interference / weak supply);
    every lost segment can stall a TCP send for seconds.
  */
  const struct stats_glob* st = stats_get();
  msg += "tcp_xmit=" + String((unsigned long)st->tcp.xmit) +
         " tcp_err=" + String((unsigned long)st->tcp.err) +
         " link_drop=" + String((unsigned long)st->link.drop) +
         " ip_drop=" + String((unsigned long)st->ip.drop) +
         " mem_err=" + String((unsigned long)st->mem.err) + "\n";
#endif
  if (camReady) {
    sensor_t* s = esp_camera_sensor_get();
    if (s) {
      msg += "sensor=0x" + String(s->id.PID, HEX);
      msg += " ver 0x" + String(s->id.VER, HEX);
      msg += " mid 0x" + String(s->id.MIDL, HEX);
      msg += String(s->id.PID) == String(14036) ? " (OV3660)" : "";
      msg += String(s->id.PID) == String(9720) ? " (OV2640)" : "";
      msg += "\n";
    }
    camera_fb_t* d = esp_camera_fb_get();
    if (d) {
      msg += "dbg_grab_ms=" + String(millis() - tDbg) + "\n";
      msg += "frame=" + String(d->width) + "x" + String(d->height) +
             " len=" + String(d->len) + "\n";
      /* Level statistics over the calibrated strip columns. */
      int bw = d->width;
      int bh = d->height;
      int cs = (int)(STRIP_COL_START * bw / 640.0f + 0.5f);
      int ce = (int)(STRIP_COL_END * bw / 640.0f + 0.5f);
      if (cs < 0) cs = 0;
      if (ce > bw) ce = bw;
      if (ce > cs && d->len >= (size_t)((size_t)bh * bw)) {
        unsigned long mn = 255, mx = 0, sum = 0, cnt = 0;
        for (int y = 0; y < bh; y++) {
          const uint8_t* line = d->buf + (size_t)y * bw;
          for (int x = cs; x < ce; x++) {
            unsigned v = line[x];
            if (v < mn) mn = v;
            if (v > mx) mx = v;
            sum += v;
            cnt++;
          }
        }
        msg += "band_cols=" + String(cs) + ".." + String(ce) + "\n";
        msg += "band_min=" + String(mn) + " band_max=" + String(mx) +
               " band_mean=" + String(sum / cnt) + "\n";
      }
      esp_camera_fb_return(d);
    } else {
      msg += "frame=GRAB FAILED\n";
    }
  }
  reply(200, msg);
  VLOG("[/debug] replied (%u bytes)\n", (unsigned)msg.length());
}

void handleReinit() {
  esp_err_t err = cameraInit();
  if (err == ESP_OK) {
    reply(200, "camera initialized\n");
  } else {
    reply(503, "ERROR=camera init failed err=0x" +
          String((unsigned)err, HEX) + "\n");
  }
}

/* Framesize selector by name for /bench. */
static bool framesizeFromName(String n, framesize_t* out) {
  n.toLowerCase();
  if (n == "qqvga") *out = FRAMESIZE_QQVGA;
  else if (n == "qvga") *out = FRAMESIZE_QVGA;
  else if (n == "vga") *out = FRAMESIZE_VGA;
  else if (n == "svga") *out = FRAMESIZE_SVGA;
  else if (n == "xga") *out = FRAMESIZE_XGA;
  else if (n == "hd") *out = FRAMESIZE_HD;
  else if (n == "sxga") *out = FRAMESIZE_SXGA;
  else if (n == "uxga") *out = FRAMESIZE_UXGA;
  else return false;
  return true;
}

/*
  Timing benchmark: sensor read (fresh-frame wait) vs decode, at the
  current framesize or across the whole ladder with ?all=1.
    /bench                 measure current size
    /bench?fs=vga          measure after switching to VGA (restored after)
    /bench?fs=uxga&keep=1  switch and stay there
    /bench?all=1           sweep qqvga..uxga, restore original size
  The 'get_ms' figure is the wait for one FRESH frame after releasing the
  previous buffer (fb_count=1, GRAB_LATEST), i.e. the sensor period; the
  achievable continuous rate is 1000/get_ms fps.
*/
void handleBench() {
  if (!camReady) {
    reply(503, "ERROR=camera not ready err=0x" +
          String((unsigned)camErr, HEX) + "\n");
    return;
  }
  sensor_t* s = esp_camera_sensor_get();
  if (!s) {
    reply(503, "ERROR=no sensor\n");
    return;
  }
  framesize_t origFs = (framesize_t)s->status.framesize;
  bool restore = true;

  String body = "";
  if (server.hasArg("all")) {
    static const framesize_t ladder[] = {
      FRAMESIZE_QQVGA, FRAMESIZE_QVGA, FRAMESIZE_VGA, FRAMESIZE_SVGA,
      FRAMESIZE_XGA, FRAMESIZE_HD, FRAMESIZE_SXGA, FRAMESIZE_UXGA
    };
    for (unsigned i = 0; i < sizeof(ladder) / sizeof(ladder[0]); i++) {
      if (s->set_framesize(s, ladder[i]) != 0) {
        body += "fs=" + String((int)ladder[i]) + " set failed\n";
        continue;
      }
      delay(150);
      camera_fb_t* fb = esp_camera_fb_get();
      if (fb) esp_camera_fb_return(fb);
      unsigned long t0 = micros();
      fb = esp_camera_fb_get();
      unsigned long getUs = micros() - t0;
      if (!fb) {
        body += "get failed\n";
        continue;
      }
      unsigned long t1 = micros();
      int code = -1;
      float fdelta = NAN;
      bool ok = decodeFb(fb, &code, &fdelta);
      unsigned long decUs = micros() - t1;
      float getMs = getUs / 1000.0f;
      body += "fs=" + String((int)ladder[i]) +
              " " + String(fb->width) + "x" + String(fb->height) +
              " get_ms=" + String(getMs, 1) +
              " decode_ms=" + String(decUs / 1000.0f, 2) +
              " fps_max=" + String(1000.0f / getMs, 1) +
              " ok=" + (ok ? String("yes code=") + String(code) : String("no")) +
              (ok && !isnan(fdelta) ?
               String(" fine=") + String(fdelta, 3) : String("")) +
              "\n";
    }
    s->set_framesize(s, origFs);
    delay(150);
    reply(200, body);
    return;
  }

  if (server.hasArg("fs")) {
    framesize_t fs;
    if (!framesizeFromName(server.arg("fs"), &fs)) {
      reply(400, "ERROR=bad fs name\n");
      return;
    }
    if (s->set_framesize(s, fs) != 0) {
      reply(503, "ERROR=set_framesize failed\n");
      return;
    }
    if (server.hasArg("keep")) restore = false;
    delay(150);
  }

  camera_fb_t* fb = esp_camera_fb_get();
  if (fb) esp_camera_fb_return(fb);
  unsigned long t0 = micros();
  fb = esp_camera_fb_get();
  unsigned long getUs = micros() - t0;
  if (!fb) {
    if (restore) {
      s->set_framesize(s, origFs);
      delay(150);
    }
    reply(503, "ERROR=grab failed\n");
    return;
  }
  int fw = fb->width, fh = fb->height;
  unsigned long t1 = micros();
  int code = -1;
  float fdelta = NAN;
  bool ok = decodeFb(fb, &code, &fdelta);
  unsigned long decUs = micros() - t1;
  float getMs = getUs / 1000.0f;
  String msg = "frame=" + String(fw) + "x" + String(fh) +
               " get_ms=" + String(getMs, 1) +
               " decode_ms=" + String(decUs / 1000.0f, 2) +
               " fps_max=" + String(1000.0f / getMs, 1) + "\n";
  msg += ok ? ("decode=ok code=" + String(code) +
               " value=" + String(angleFromCode(code), 5) + "\n")
            : "decode=failed\n";
  if (restore) {
    s->set_framesize(s, origFs);
    delay(150);
  }
  reply(200, msg);
}

/*
  Runtime CAL_CELL_PX: GET /celpx reports, ?v=N sets (NVS-persisted),
  ?v=0 or ?default=1 restores the compile-time default. Same 640-column
  reference units as the define: effective pitch at frame width W is
  v*W/640 px. Use /raw + /pos error messages to iterate, /debug to see
  the current value.
*/
/*
  Sensor orientation: GET /flip reports, ?v=0|1 sets vflip,
  ?h=0|1 sets hmirror (both can be combined; NVS-persisted, applied on
  every (re)init). Use ?v=1 when /jpg shows the scene flipped upside
  down (a vertical mirror, common on OV3660 modules) -- that also
  restores the expected sweep direction and DELTA sign.
*/
void handleFlip() {
  bool changed = false;
  if (server.hasArg("v")) {
    int v = server.arg("v").toInt();
    if (v != 0 && v != 1) {
      reply(400, "ERROR=v must be 0 or 1\n");
      return;
    }
    sensorVflip = v;
    prefs.putInt("vflip", v);
    changed = true;
  }
  if (server.hasArg("h")) {
    int v = server.arg("h").toInt();
    if (v != 0 && v != 1) {
      reply(400, "ERROR=h must be 0 or 1\n");
      return;
    }
    sensorHmirror = v;
    prefs.putInt("hmirror", v);
    changed = true;
  }
  if (changed && camReady) {
    sensor_t* s = esp_camera_sensor_get();
    if (s) {
      s->set_vflip(s, sensorVflip);
      s->set_hmirror(s, sensorHmirror);
    }
  }
  String msg = "VFLIP=" + String(sensorVflip);
  msg += "\nHMIRROR=" + String(sensorHmirror);
  msg += changed ? "\n(saved)\n" : "\n";
  reply(200, msg);
}

/*
  Pointer-zone processing parameters (see POINTER_COV_FRAC above):
  GET /finecal reports, ?cov=F / ?thin=F / ?thr=N set (NVS-persisted),
  ?default=1 restores the compile-time defaults. For the engraved
  brass graduations/pointer whose contrast differs from the printed
  codes: ?thr=0 (default) = auto Otsu over the zone's own pixels,
  ?thr=N = manual threshold; ?cov= lowers the per-row dark-coverage
  bar if the engraved pointer is faint; ?thin= widens the thin-run
  limit if the engraved pointer line is thicker than ~0.7 cell.
*/
void handleFineCal() {
  bool changed = false;
  bool bad = false;
  String err;
  if (server.hasArg("default")) {
    pzCovFrac = POINTER_COV_FRAC;
    pzThinFrac = POINTER_THIN_FRAC;
    pzThrOverride = 0;
    prefs.putFloat("pzcov", pzCovFrac);
    prefs.putFloat("pzthin", pzThinFrac);
    prefs.putInt("pzthr", pzThrOverride);
    reply(200, "POINTER_ZONE defaults restored\n");
    return;
  }
  if (server.hasArg("cov")) {
    float v = server.arg("cov").toFloat();
    if (v < 0.10f || v > 0.95f) {
      bad = true;
      err = "ERROR=cov out of range (0.10..0.95)\n";
    } else {
      pzCovFrac = v;
      prefs.putFloat("pzcov", v);
      changed = true;
    }
  }
  if (!bad && server.hasArg("thin")) {
    float v = server.arg("thin").toFloat();
    if (v < 0.1f || v > 1.5f) {
      bad = true;
      err = "ERROR=thin out of range (0.1..1.5 x cell)\n";
    } else {
      pzThinFrac = v;
      prefs.putFloat("pzthin", v);
      changed = true;
    }
  }
  if (!bad && server.hasArg("thr")) {
    int v = server.arg("thr").toInt();
    if (v < 0 || v > 255) {
      bad = true;
      err = "ERROR=thr out of range (0=auto, 1..255)\n";
    } else {
      pzThrOverride = v;
      prefs.putInt("pzthr", v);
      changed = true;
    }
  }
  if (bad) {
    reply(400, err);
    return;
  }
  String msg = "POINTER_ZONE cov=" + String(pzCovFrac, 2) +
               " thin=" + String(pzThinFrac, 2) + " thr=";
  msg += pzThrOverride > 0 ? String(pzThrOverride) : String("auto");
  msg += " last_thr=" + String(lastPzThr);
  msg += changed ? "\n(saved)\n" : "\n";
  reply(200, msg);
}

void handleCellPx() {
  if (server.hasArg("v")) {
    int v = server.arg("v").toInt();
    if (v <= 0) {
      v = CAL_CELL_PX;
      prefs.putInt("celpx", v);
      cellPx640 = v;
      reply(200, "CAL_CELL_PX=" + String(v) + " (compile default)\n");
      return;
    }
    if (v > 32) {
      reply(400, "ERROR=v out of range (1..32 at 640 cols)\n");
      return;
    }
    cellPx640 = v;
    prefs.putInt("celpx", v);
    reply(200, "CAL_CELL_PX=" + String(v) + " (saved)\n");
    return;
  }
  String msg = "CAL_CELL_PX=" + String(cellPx640);
  if (cellPx640 == CAL_CELL_PX) msg += " (compile default)";
  msg += "\n";
  reply(200, msg);
}

/*
  Flash LED (GPIO4, AI-Thinker) on/off on demand - handy for aiming and
  focusing, and for testing how illumination changes the decode.
    /led            report current state
    /led?on=1       on at full brightness (or ?on=1&level=0..255)
    /led?on=0       off (returns the pin to the heartbeat blinker)
  Manual control suspends the heartbeat blinker until turned off again.
  NOTE: the LED points at the circle - with fixed exposure, extra light
  shifts the band levels (check with /debug); turn it off for /pos.
*/
void handleLed() {
  if (server.hasArg("on")) {
    int on = server.arg("on").toInt();
    if (on) {
      int level = 255;
      if (server.hasArg("level")) {
        level = server.arg("level").toInt();
        if (level < 0) level = 0;
        if (level > 255) level = 255;
      }
      ledManual = level;
      analogWrite(HEARTBEAT_LED_PIN, level);
      reply(200, "LED=on level=" + String(level) + "\n");
    } else {
      ledManual = -1;
      analogWrite(HEARTBEAT_LED_PIN, 0);
      digitalWrite(HEARTBEAT_LED_PIN, LOW);
      reply(200, "LED=off\n");
    }
    return;
  }
  reply(200, String("LED=") +
         (ledManual > 0 ? String("on level=") + String(ledManual)
                        : String("off")) + "\n");
}

/*
  Raw TCP throughput test: streams n bytes of 0x00, no camera involved.
  'time curl -o /dev/null http://<ip>/fill?n=300000' separates the radio
  link from everything else. lwip's send buffer is only 5744 bytes in the
  prebuilt core, so each burst waits for the client's ACK; a healthy
  link still manages several MB/s, a bad one stalls ~200 ms per segment.
*/
void handleFill() {
  long n = server.hasArg("n") ? server.arg("n").toInt() : 100000;
  if (n < 0) n = 100000;
  if (n > 2000000) n = 2000000;
  static uint8_t zeros[1436];       /* one full TCP segment */
  memset(zeros, 0, sizeof(zeros));
  server.setContentLength((size_t)n);
  server.send(200, "application/octet-stream", "");
  server.client().setNoDelay(true);
#if LWIP_STATS && TCP_STATS
  u32_t xmit0 = stats_get()->tcp.xmit;
#endif
  unsigned long t0 = millis();
  size_t left = (size_t)n;
  while (left > 0) {
    size_t want = left < sizeof(zeros) ? left : sizeof(zeros);
    size_t got = server.client().write(zeros, want);
    if (got == 0) break;            /* client gone */
    left -= got;
  }
  unsigned long ms = millis() - t0;
  unsigned long sent = (unsigned long)n - left;
#if LWIP_STATS && TCP_STATS
  Serial.printf("[/fill] %lu of %ld bytes in %lu ms (%lu kB/s) "
                "tcp_retrans=%u\n", sent, n, ms,
                ms > 0 ? sent / ms : sent, (unsigned)(stats_get()->tcp.xmit - xmit0));
#else
  Serial.printf("[/fill] %lu of %ld bytes in %lu ms (%lu kB/s)\n",
                sent, n, ms, ms > 0 ? sent / ms : sent);
#endif
}

/*
  Current frame as a small JPEG. The grayscale BMP is ~301 kB and slow to
  push; the frame2jpg() conversion (esp32-camera built-in) shrinks it 10-20x
  for aiming and focusing, with no pixformat switching -- /pos keeps decoding
  the same grayscale frames as always.
  Optional quality: /jpg?q=30..95 (default 85). Lower q = smaller payload
  = fewer TCP segments exposed to WiFi retransmission stalls.
*/
void handleJpg() {
  if (!camReady) {
    reply(503, "ERROR=camera not ready err=0x" +
          String((unsigned)camErr, HEX) + "\n");
    return;
  }
  unsigned long tGrab = millis();
  camera_fb_t* d = esp_camera_fb_get();
  jpgGrabMs = millis() - tGrab;
  if (!d) {
    reply(503, "ERROR=grab failed\n");
    return;
  }
  int q = 85;
  if (server.hasArg("q")) {
    q = server.arg("q").toInt();
    if (q < 30) q = 30;
    if (q > 95) q = 95;
  }
  unsigned long tConv = millis();
  uint8_t* jpg = NULL;
  size_t jlen = 0;
  bool ok = frame2jpg(d, q, &jpg, &jlen);
  jpgConvMs = millis() - tConv;
  esp_camera_fb_return(d);
  if (!ok || !jpg) {
    reply(503, "ERROR=jpeg conversion failed\n");
    return;
  }
#if LWIP_STATS && TCP_STATS
  u32_t xmit0 = stats_get()->tcp.xmit;
#endif
  unsigned long tSend = millis();
  server.setContentLength(jlen);
  server.send(200, "image/jpeg", "");
  server.client().setNoDelay(true);
  server.client().write(jpg, jlen);
  free(jpg);
  jpgSendMs = millis() - tSend;
#if LWIP_STATS && TCP_STATS
  u32_t retx = stats_get()->tcp.xmit - xmit0;
#endif
  jpgLen = jlen;
  jpgMs = millis() - tGrab;
  jpgCount++;
#if LWIP_STATS && TCP_STATS
  Serial.printf("[/jpg] %u bytes q=%d: grab=%lu ms conv=%lu ms send=%lu ms "
                "total=%lu ms tcp_retrans=%u\n", (unsigned)jpgLen, q,
                jpgGrabMs, jpgConvMs, jpgSendMs, jpgMs, (unsigned)retx);
#else
  Serial.printf("[/jpg] %u bytes q=%d: grab=%lu ms conv=%lu ms send=%lu ms "
                "total=%lu ms\n", (unsigned)jpgLen, q,
                jpgGrabMs, jpgConvMs, jpgSendMs, jpgMs);
#endif
}

/* Current frame as an 8-bit grayscale BMP, viewable in a browser. */
void handleBmp() {
  if (!camReady) {
    reply(503, "ERROR=camera not ready err=0x" +
          String((unsigned)camErr, HEX) + "\n");
    return;
  }
  unsigned long t0 = millis();
  camera_fb_t* d = esp_camera_fb_get();
  if (!d) {
    reply(503, "ERROR=grab failed\n");
    return;
  }
  unsigned long t1 = millis();
  int w = d->width;
  int h = d->height;
  uint32_t rowSize = (w + 3) & ~3u;
  uint32_t dataOff = 54u + 1024u;
  uint32_t fileSize = dataOff + rowSize * (uint32_t)h;

  uint8_t hdr[54];
  uint32_t u32 = fileSize;
  int32_t i32;
  hdr[0] = 'B';
  hdr[1] = 'M';
  memcpy(hdr + 2, &u32, 4);
  u32 = 0;
  memcpy(hdr + 6, &u32, 4);
  u32 = dataOff;
  memcpy(hdr + 10, &u32, 4);
  u32 = 40;
  memcpy(hdr + 14, &u32, 4);
  i32 = w;
  memcpy(hdr + 18, &i32, 4);
  i32 = -h;  /* negative height = top-down rows */
  memcpy(hdr + 22, &i32, 4);
  uint16_t u16 = 1;
  memcpy(hdr + 26, &u16, 2);
  u16 = 8;
  memcpy(hdr + 28, &u16, 2);
  u32 = 0;
  memcpy(hdr + 30, &u32, 4);
  u32 = rowSize * (uint32_t)h;
  memcpy(hdr + 34, &u32, 4);
  u32 = 0;
  memcpy(hdr + 38, &u32, 4);
  memcpy(hdr + 42, &u32, 4);
  u32 = 256;
  memcpy(hdr + 46, &u32, 4);
  memcpy(hdr + 50, &u32, 4);

  static uint8_t pal[1024];
  for (int i = 0; i < 256; i++) {
    pal[i * 4 + 0] = (uint8_t)i;
    pal[i * 4 + 1] = (uint8_t)i;
    pal[i * 4 + 2] = (uint8_t)i;
    pal[i * 4 + 3] = 0;
  }

  static uint8_t rowBuf[1600];
  /*
    One sendContent per 640-byte row + Nagle turns /bmp into a minute
    of 40ms-stalled writes. Batch rows into big chunks and disable
    Nagle on the socket.
  */
  static uint8_t chunk[8192];
  uint32_t chunkLen = 0;
  server.setContentLength(fileSize);
  server.send(200, "image/bmp", "");
  server.client().setNoDelay(true);
  server.sendContent((const char*)hdr, sizeof(hdr));
  server.sendContent((const char*)pal, sizeof(pal));
  for (int y = 0; y < h; y++) {
    memcpy(rowBuf, d->buf + (size_t)y * w, w);
    if (rowSize > (uint32_t)w) memset(rowBuf + w, 0, rowSize - w);
    memcpy(chunk + chunkLen, rowBuf, rowSize);
    chunkLen += rowSize;
    if (chunkLen > sizeof(chunk) - rowSize || y == h - 1) {
      server.sendContent((const char*)chunk, chunkLen);
      chunkLen = 0;
    }
    if (!server.client().connected()) {
      break;
    }
  }
  esp_camera_fb_return(d);
  bmpGrabMs = t1 - t0;
  bmpSendMs = millis() - t1;
  bmpTotalMs = millis() - t0;
  bmpCount++;
  Serial.printf("[/bmp] %dx%d in %lu ms (grab %lu ms, send %lu ms)\n",
                w, h, bmpTotalMs, bmpGrabMs, bmpSendMs);
}

void setup() {
  Serial.begin(115200);
  /*
    Flash LED off from the start (GPIO4 floats until pinned; it must
    not add light to the fixed-exposure decode).
  */
  pinMode(HEARTBEAT_LED_PIN, OUTPUT);
  digitalWrite(HEARTBEAT_LED_PIN, LOW);

  /* Load the persisted cell-pitch calibration (default = the define). */
  prefs.begin("circ", false);
  cellPx640 = prefs.getInt("celpx", CAL_CELL_PX);
  if (cellPx640 < 1 || cellPx640 > 32) cellPx640 = CAL_CELL_PX;
  sensorVflip = prefs.getInt("vflip", 0);
  sensorHmirror = prefs.getInt("hmirror", 0);
  if (sensorVflip != 0 && sensorVflip != 1) sensorVflip = 0;
  if (sensorHmirror != 0 && sensorHmirror != 1) sensorHmirror = 0;
  pzCovFrac = prefs.getFloat("pzcov", POINTER_COV_FRAC);
  pzThinFrac = prefs.getFloat("pzthin", POINTER_THIN_FRAC);
  pzThrOverride = prefs.getInt("pzthr", 0);
  if (pzCovFrac < 0.10f || pzCovFrac > 0.95f) pzCovFrac = POINTER_COV_FRAC;
  if (pzThinFrac < 0.1f || pzThinFrac > 1.5f) pzThinFrac = POINTER_THIN_FRAC;
  if (pzThrOverride < 0 || pzThrOverride > 255) pzThrOverride = 0;
  VLOG("[nvs] CAL_CELL_PX=%d vflip=%d hmirror=%d pz_cov=%.2f pz_thin=%.2f "
       "pz_thr=%d\n", cellPx640, sensorVflip, sensorHmirror,
       pzCovFrac, pzThinFrac, pzThrOverride);
  VLOG("=== esp32cam_circle boot: axis=%s verbose-serial=%d ===\n",
       (CIRCLE_AXIS == AXIS_HA) ? "HA" : "DEC", VERBOSE_SERIAL);

  /*
    WiFi event logging: disconnects with reason code are the first thing
    to check when pings go missing.
  */
  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
    if (event == ARDUINO_EVENT_WIFI_STA_CONNECTED) {
      VLOG("[wifi] STA connected\n");
    } else if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
      wifiDisc++;
      VLOG("[wifi] STA DISCONNECTED reason=%d\n",
           info.wifi_sta_disconnected.reason);
    } else if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
      VLOG("[wifi] GOT_IP %s rssi=%d\n",
           WiFi.localIP().toString().c_str(), WiFi.RSSI());
    }
  });

  WiFi.mode(WIFI_STA);
  /*
    Modem sleep (default on) throttles TCP badly; a circle reader is
    mains powered - keep the radio awake.
  */
  WiFi.setSleep(false);
  if (STATIC_IP[0] && STATIC_GW[0] && STATIC_SN[0])
  {
    IPAddress ip, gw, sn;
    if (!ip.fromString(STATIC_IP) || !gw.fromString(STATIC_GW) ||
            !sn.fromString(STATIC_SN))
    {
      Serial.println("bad STATIC_IP/STATIC_GW/STATIC_SN, falling back to DHCP");
    }
    else
    {
      WiFi.config(ip, gw, sn);
      Serial.printf("static config: %s gw %s\n", STATIC_IP, STATIC_GW);
    }
  }
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  VLOG("[wifi] begin: ssid=%s\n", WIFI_SSID);
  Serial.print("connecting");
  unsigned long tConn = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(250);
    Serial.print(".");
    if ((millis() - tConn) % 10000UL < 250) {
      VLOG("[wifi] still connecting after %lu s (status=%d)\n",
           (millis() - tConn) / 1000, WiFi.status());
    }
  }
  Serial.printf("\nIP: %s\n", WiFi.localIP().toString().c_str());
  VLOG("[wifi] connected in %lu s, rssi=%d dBm, channel=%d\n",
       (millis() - tConn) / 1000, WiFi.RSSI(), WiFi.channel());

  ROUTE("/pos", handlePos);
  ROUTE("/raw", handleRaw);
  ROUTE("/debug", handleDebug);
  ROUTE("/bmp", handleBmp);
  ROUTE("/jpg", handleJpg);
  ROUTE("/bench", handleBench);
  ROUTE("/fill", handleFill);
  ROUTE("/led", handleLed);
  ROUTE("/celpx", handleCellPx);
  ROUTE("/flip", handleFlip);
  ROUTE("/finecal", handleFineCal);
  ROUTE("/init", handleReinit);
  server.begin();
  VLOG("[http] web server up on port 80, initializing camera\n");

  cameraInit();
  VLOG("=== setup done, entering loop ===\n");
}

void loop() {
  /*
    Stall detector: any blocking operation (slow handler, wedged client,
    starved task) shows up as a long gap between loop() iterations. The
    Arduino WebServer is single-threaded: while a handler runs, pings
    still work (lwip runs in its own task) but every OTHER http request
    queues behind it.
  */
  static unsigned long lastIter = 0;
  unsigned long now = millis();
  if (lastIter != 0) {
    unsigned long gap = now - lastIter;
    if (gap > 250) {
      loopStalls++;
      if (gap > maxLoopGapMs) maxLoopGapMs = gap;
      VLOG("[loop] STALL: %lu ms since previous iteration\n", gap);
    }
  }
  lastIter = now;

  server.handleClient();

#if HEARTBEAT_LOG_MS > 0
  static unsigned long lastBeat = 0;
  if (now - lastBeat >= HEARTBEAT_LOG_MS) {
    lastBeat = now;
    VLOG("[beat] up=%lus heap=%u psram_free=%u rssi=%ddBm wifi=%d "
         "disc=%lu stalls=%lu max_gap=%lums pos=%lu/%lu jpg=%lu\n",
         millis() / 1000, (unsigned)ESP.getFreeHeap(),
         (unsigned)ESP.getFreePsram(), WiFi.RSSI(), WiFi.status(),
         wifiDisc, loopStalls, maxLoopGapMs, posCount, posFailCount,
         jpgCount);
  }
#endif

#if HEARTBEAT_LED_MS > 0
  static unsigned long lastBlink = 0;
  static bool ledOn = false;
  unsigned long now = millis();
  if (ledManual < 0 && now - lastBlink >= HEARTBEAT_LED_MS) {
    lastBlink = now;
    ledOn = !ledOn;
    digitalWrite(HEARTBEAT_LED_PIN, ledOn);
  }
#endif
}
