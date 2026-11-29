# Push-to system for the University telescope

Two ESP32-CAMs read the existing graduated circles (one per axis) and
report coarse HA / DEC on demand. A Python console computes LST from the
observatory coordinates and UTC, converts real HA to RA, drives a
convergence tone (rising pitch as the telescope nears the target, double
beep inside tolerance) and shows target/real coordinates plus LST on a
text-only terminal display. Fine resolution comes later from the
original graduation marks (the long marks of each code cell), with the
short marks providing sub-cell interpolation.

```
        HA circle (288 codes, 5 min/code)          DEC circle (360 codes, 0.5 deg/code)
        ESP32-CAM #1 ---HTTP /pos--.               ESP32-CAM #2 ---HTTP /pos--.
                                   v                                          v
        +--------------------------------------------------------------+
        | push_to.py: LST(site, UTC) -> rRA = LST - rHA                |
        |   tone pitch ~ angular error   double beep on tolerance      |
        |   terminal: target RA/DEC, real HA/DEC/RA, LST, error, tone  |
        +--------------------------------------------------------------+
```

## Field-of-view layout (both axes)

Standard scale reference (geometry.svg): the spacing between 5-min
graduations is **7.4 mm** on the HA circle; one code cell is then
0.5265 mm (27 cells = 14.2 mm). Porting to DEC changes only the scale
reference (the DEC circle's 0.5 deg code spacing in mm) and the code
count (360 instead of 288); the 9-bit code serves both.

As on the real instrument: the mobile part (the graduated circle)
moves VERTICALLY through the camera FOV -- the tangential direction is
the camera's Y axis, the radial direction is X. The graduated marks
and the code strips are horizontal bands, and the code cells are laid
out ALONG THE RADIUS (left to right in the frame). Each code strip is

```
[2-cell white lead-in][marker: 12 dark cells][white gap: 1 cell][9 data cells][3-cell white tail]
```

27 cells wide (along X = 14.2 mm), 2.0 mm tall (along Y, centered on
its 5-min mark; one strip per 7.4 mm). The FOV has two radial bands
side by side, plus the fixed pointer (all from geometry.svg):

| element | radial (X) size | notes |
|---|---|---|
| code strip (27 cells) | 14.215 mm | 0.5265 mm/cell, centered on its 5-min mark |
| code zone | 16.13 mm | strip inset 1.43 mm from its inner edge |
| gap | 0.60 mm | pattern end to graduation zone |
| graduation zone | 4.93 mm | long 5-min ticks ~0.66 x D (D = 7.4 mm), short 1-min ticks ~D/3 |
| VSEP (vertical separator) | ~0.3 mm line | separates the mobile part from the fixed part |
| pointer zone (fixed) | 4.56 mm | pointer runs from VSEP to the right frame border |
| **FOV radial total** | **25.7 mm** | mobile 21.2 + pointer 4.6 |

Tangentially the FOV covers ~2.4 sectors (18 mm at the sketch scale).
The 1-min marks sit at the fifths between consecutive 5-min marks
(exactly 1.48 mm apart).

- LEFT radial band: the code strips. They stack vertically, one per
  5-min graduation, each ALIGNED with its long (5-min) mark: same
  height -- the codes only put a number on that mark.
- RIGHT radial band: the graduated marks, anchored at VSEP and
  extending toward the codes: long (5-min, at each strip's height,
  ~0.66 x D -- always more than half the code pitch) and short
  (1-min, at the fifths between, ~D/3).
- VSEP: a drawn vertical separator line between the mobile part (codes
  + graduations) and the fixed part.
- Fixed part: a single thin pointer line, HORIZONTAL (parallel to the
  marks), at a fixed height near mid-FOV. It does NOT extend throughout
  the FOV: it runs from the right frame border all the way LEFT to
  VSEP and stops there; it never crosses the tic band or the code
  band. The full accuracy comes from
  interpolating the pointer height between the graduated lines; the
  code just identifies the 5-min line it crosses.

- Data cells carry a 9-bit Gray code, MSB first (the MSB data cell is
  the one nearest the marker, i.e. the strip's left/inner end), dark
  cell = 1.
  - HA axis: 288 codes, each worth 5 min of hour angle (0..287).
  - DEC axis: 360 codes, each worth 0.5 deg, code 0 = -90 deg (0..359).
- The marker is 12 cells of dark so it is always the widest dark run:
  the longest possible *merged* dark data run is 9 cells (all-ones),
  and the 1-cell gap keeps the marker from merging with dark data.
- The gap cell after the marker means consecutive dark cells can never
  touch the marker, so marker length -> cell pitch is exact:
  `pitch_px = marker_length_px / 12` (measured along X).
- Decode per frame (radial = X, tangential = Y): Otsu over the strip
  columns -> dark coverage per row over those columns -> the strip is
  the coverage run with >=30% of the columns dark and a height of at
  least 0.7 cells (thin marks and the pointer line are rejected), the
  run CLOSEST TO MID-FOV HEIGHT is chosen (that is where the pointer
  sits) -> radial profile averaged over the strip's rows -> Otsu,
  widest dark run along X (the marker), 11..13-cell guard, 9 fixed
  windows after the gap, each window mean vs the midpoint of the
  dark/white levels, Gray-decode with shifted XORs. No two-width
  classification, no digit tables, no start/stop matching. When two
  strips are in view the decoder reads the one nearest mid-height; if
  none is in view, `/pos` answers 503.

This was validated by exhaustive simulation of all 288 and 360 codes
(checkout `esp32cam_circle` tests below): 100% correct decode, clean and
with +/-40 and +/-80 grey noise per pixel, with adjacent strips in view
and with partial (cut) markers rejected; wrong-magnification views are
rejected rather than mis-decoded.

## ESP32-CAM sketch

`esp32cam_circle/esp32cam_circle.ino`, AI-Thinker ESP32-CAM, Arduino IDE
or arduino-cli with the esp32 core. Verified to compile with
arduino-cli 1.6.0 against esp32 core 4.0.0 (defaults: 34% flash, 19%
RAM):

```
arduino-cli core install esp32:esp32
arduino-cli compile --fqbn esp32:esp32:esp32cam esp32cam_circle          # HA camera
arduino-cli compile --fqbn esp32:esp32:esp32cam \
    --build-property "compiler.cpp.extra_flags=-DCIRCLE_AXIS=1" \
    esp32cam_circle                                                       # DEC camera
```

1. Set `WIFI_SSID` / `WIFI_PASS`.
2. Pick the axis by editing `CIRCLE_AXIS`, or leave the file as-is and
   use the `-DCIRCLE_AXIS=1` override above for the DEC camera.
3. Set the per-camera `STATIC_IP` (plus gateway/mask) before flashing
   each unit so the two cameras don't collide; empty strings fall back
   to DHCP.
4. Mount the camera so its long (X) axis runs ALONG the radius
   (perpendicular to the graduated lines, which are horizontal), with
   the code strips as horizontal bands in the LEFT of the frame, the
   graduated marks to their RIGHT, and the fixed pointer line at
   mid-height. The mobile circle part then moves VERTICALLY through
   the FOV as the telescope slews. For the geometry.svg FOV (25.7 mm
   radial x 18 mm tangential) the lens sits ~25-33 mm from the circle
   with the stock ~3.5 mm lens (OV3660 active area 2.867 x 2.150 mm;
   SVGA windows the full array). Measure the true px/mm empirically:
   put a ruler in the scene, grab `/jpg`, read mm per pixel.

Watching the serial console:

```
arduino-cli monitor -p /dev/ttyUSB2 -c baudrate=115200,dtr=off,rts=off
```

`dtr=off,rts=off` is important: the default DTR/RTS assert on attach
can reset the board mid-boot, truncating the ROM output (a plain
monitor looks like the sketch dies after `boot:0x13`).

Power and serial wiring (AI-Thinker): the on-board micro-USB port is
POWER-ONLY (5 V + GND, no data). Power the board from ONE source - a
solid external 5 V/2 A supply on the 5V pin or a charger on the
micro-USB port - and wire the USB-serial adapter for the console with
its VCC LEFT DISCONNECTED: only GND (mandatory common ground),
adapter TXD -> U0R (GPIO3) and RXD -> U0T (GPIO1). Never tie two 5 V
sources to the same rail; the board has no auto-reset circuit, so
DTR/RTS stay unwired. A weak supply (sagging below ~4.5 V at the 5V
pin while the camera streams and WiFi transmits) is the #1 cause of
WiFi retransmission stalls on these boards.

Verbose serial diagnostics (compile-time `VERBOSE_SERIAL=1`, default
on): every log line carries a `[ uptime ]` timestamp, so gaps between
lines show exactly where time goes:

- `[req] GET /pos from 192.168.x.x` / `[req] /pos done in N ms` - every
  request with its duration and client address. The Arduino WebServer
  is single-threaded: one slow request (e.g. a browser tab stuck on
  `/bmp`) queues every other client behind it.
- `[/jpg] ... send=N ms tcp_retrans=M` - the send phase stalls = TCP
  retransmissions; `tcp_retrans` counts segments lwip had to resend
  during THIS request (one lost segment costs a multi-second timeout
  because lwip's send buffer is only 5744 bytes).
- `[/fill] ... kB/s tcp_retrans=` - pure-radio throughput test with the
  camera out of the path (`time curl -o /dev/null
  http://<ip>/fill?n=300000`); separates a bad link from everything
  else.
- `[loop] STALL: N ms since previous iteration` - the WebServer was
  blocked N ms; correlate with the `[req]` line just above it.
- `[decode] get=.. decode=.. ok=.. code=..` - per-`/pos` sensor grab
  and decode times; `fb_get FAILED` flags a sensor/driver problem.
- `[/jpg] grab=.. conv=.. send=.. total=..` - `frame2jpg()` time alone
  is the `conv=` figure (measured 10.5 s once on hardware).
- `[wifi] STA DISCONNECTED reason=N` - link loss with reason code;
  the first thing to check when pings go missing.
- `[beat]` every 10 s - heap, PSRAM free, RSSI, WiFi status, counter
  totals; a missing beat means the loop is starved.
- `/debug` additionally reports `pos_count/pos_fail`,
  `last_get_ms/last_decode_ms`, `wifi_status/wifi_disc`,
  `loop_stalls/loop_max_gap_ms`, the `/jpg` phase breakdown, and the
  lwip error counters `tcp_xmit` (retransmitted segments since boot -
  growing fast = the WiFi link drops frames), `tcp_err`, `link_drop`,
  `ip_drop`, `mem_err`.

Diagnosing a slow/unresponsive device (the send-stall signature):
`conv=` small but `send=` large in `[/jpg]`, or growing `tcp_xmit`, or
idle ping loss > a few %, all point at the WiFi radio path, not the
sketch. Check in order: power supply (the camera's current spikes sag
weak 3.3 V rails and the WiFi PA underperforms - use a solid 5 V/2 A
source and a short good USB cable), distance/obstacles to the AP,
interference (2.4 GHz congestion, USB3 ports near the antenna), and
compare `/fill` throughput to `/jpg` send times. Lower the `/jpg`
payload with `/jpg?q=50` while debugging.

Endpoints:

- `GET /pos` -> `AXIS=HA|DEC`, `CODE=<decoded index>`,
  `DELTA=<pointer offset from the strip centre, in 5-min sectors, or
  'none'>`, `VALUE=<HA hours | DEC degrees>`,
  `VALUE_HM=<same value, human-readable HH:MM.xxxx (HA hours) /
  DD:MM.xxxx (DEC degrees)>`, `FINE=<1|0>`
  (HTTP 503 with `ERROR=<stage-specific reason>` on failure - see
  below). With `FINE=1` the VALUE is pointer-refined (see "Fine
  reading"); `DELTA=` reports the measured offset either way. Parse
  `VALUE=` (decimal); `VALUE_HM=` is for humans.
- `GET /raw` -> just the decoded index, for calibration.

The 503 `ERROR=` reason names the failed pipeline stage, with the
numbers that matter for fixing it:

- `frame grab failed after N ms` - sensor/driver level.
- `strip columns X..Y out of frame WxH` - `STRIP_COL_*` too wide for
  the frame.
- `nothing dark enough in strip columns (max_cov=a/b need=c thr=d) -
  exposure?` - no row of the scan region is dark enough to be a strip:
  underexposed, wrong region, or the view is empty. The pointer line
  and marks CANNOT trigger this (they live outside the strip columns).
- `no strip tall enough (max_run_h=a need>=b cell=c) - only thin lines
  (pointer/marks) in view?` - dark rows exist but none is a full code
  strip (0.7 cells tall): the pointer or a graduation line is the only
  thing crossing the strip columns.
- `no dark run in strip (thr=d) - all white?` - a strip was located but
  its radial profile has no dark run at the threshold.
- `widest dark run=Npx, marker should be 11..13x cell=Mpx -
  CAL_CELL_PX? region covers marks?` - calibration mismatch (the found
  run is not the 12-cell marker).
- `data cells run past strip end (bit i ends x, strip Wpx) -
  pitch/calibration?` - the 9 windows extend beyond the scanned strip:
  wrong cell pitch or the strip is cropped in the view.
- `code out of range N` - decoded index outside 0..287 (HA) / 0..359
  (DEC): corrupted pattern or the view spans a strip joint.
- `GET /debug` -> diagnostics: camera init result/error code, init
  tries, detected sensor (expect 0x3660 = OV3660, 0x2640 = OV2640),
  PSRAM size/free, free heap, grabbed frame size, WiFi IP/RSSI/status,
  decode counters and timings, loop-stall counters, and min/max/mean
  levels over the calibrated strip columns (exposure check: dark
  cells well under ~100, white well over ~180).
- `GET /jpg` -> the current grayscale frame converted with
  `frame2jpg()` (~15-60 kB, ~0.3 s; optional `/jpg?q=30..95` quality,
  default 85) - the fast way to aim and focus;
  the sensor stays in grayscale, so `/pos` is unaffected.
- `GET /bmp` -> the current frame as a full-resolution grayscale BMP
  (~301 kB at VGA, slower to transfer) - pixel-exact inspection.
- `GET /bench` -> timing: sensor frame wait vs decode time (decode is
  a two-pass scan of the strip-column region, so `decode_ms` is a few
  times larger than the old single-profile pass -- expect single-digit
  milliseconds at SVGA; verify with `/bench`). With
  `?fs=<qqvga|qvga|vga|svga|xga|hd|sxga|uxga>` measures at that size
  (restores the default afterwards; add `&keep=1` to stay there),
  with `?all=1` sweeps the whole ladder. `fps_max` is the continuous
  rate; the working default is SVGA (800x600, ~5.6 fps measured on the
  OV3660 - the biggest image meeting the 5 fps target).
- `GET /finecal` -> pointer-zone processing knobs (see "Fine
  reading"): `?thr=N` manual zone threshold (0 = auto Otsu), `?cov=F`
  min row coverage, `?thin=F` thin-run limit, `?default=1` restores;
  all NVS-persisted. For tuning the engraved-brass band against real
  images without reflashing.
- `GET /flip` -> sensor orientation: `?v=1` fixes an upside-down
  (vertically mirrored) `/jpg` - common on OV3660 modules; `?h=1`
  mirrors horizontally; both persisted (NVS) and re-applied on
  every (re)init. Prefer this over `CIRCLE_FINE_FLIP`/`CIRCLE_STRIP_FLIP`
  so the image matches the painted geometry.
- `GET /celpx` -> runtime `CAL_CELL_PX` adjustment without re-flashing:
  no arguments reports the current value, `?v=N` sets it (1..32, at the
  640-column reference; effective pitch = N x frame_width/640 px) and
  persists it in NVS (survives reboot and re-flash), `?v=0` restores
  the compile-time default. Iterate with `/raw` and the `/pos` error
  messages (e.g. `widest dark run=Npx, marker should be 11..13x
  cell=Mpx` -> set v so that v x width/640 = N/12).
- `GET /led` -> flash LED (GPIO4) control: `?on=1` on at full
  brightness, `?on=1&level=0..255` for PWM brightness, `?on=0` off;
  no arguments reports the state (`LED=on level=N` / `LED=off`).
  Manual control suspends the heartbeat blinker until turned off.
  The LED points at the circle: with fixed exposure it shifts the
  band levels - useful to test illumination, but turn it off for
  `/pos` readings.
- `GET /init` -> retry camera init without rebooting (the sketch never
  restarts on camera failure: WiFi and the diagnostics endpoints stay
  up so you can iterate over HTTP alone).

WiFi comes up before the camera is initialized: unless the AP itself
is down, `/debug` answers even with the camera fully failed. Camera
buffer: uses PSRAM (VGA) when `psramFound()`, PSRAM-less modules fall
back to QVGA + DRAM automatically and the decode scales the strip
geometry (VGA-calibrated `CAL_CELL_PX`/`STRIP_COL_*` apply to either).

Calibration knobs at the top of the sketch:

- `CAL_CELL_PX`: expected radial length of one data cell in pixels at
  640 columns (scaled by the actual frame width). Default 19 -- from
  the measured vertical (tangential) FOV of ~13.5 mm over 600 px:
  44.4 px/mm -> 18 mm radial over the 800 px width at SVGA ->
  23.4 px/cell -> 18.7 at 640 columns, rounded to 19. The
  marker-length guard is 11..13 x `CAL_CELL_PX`; measure the marker's
  length along X on a `/jpg` or `/bmp` and divide by 12. With the
  default strip region (below) 19 is also the ceiling: all 27 cells
  must fit in the strip region. Fine-tune at runtime without
  re-flashing via `GET /celpx?v=N` (NVS-persisted; `?v=0` restores
  this default).
- `STRIP_COL_START` / `STRIP_COL_END`: the columns the strips' radial
  extent covers (50..580 at 640 columns). The defaults cover the
  16.13 mm code zone when it fills the 18 mm radial FOV: aim so the
  strips' left edge sits at/near the FOV's left edge and the code band
  fills the region. The decoder's coverage scan runs over these
  columns only, so the graduated marks (in their own band to the
  right, >= 16.73 mm from the strip's left edge) and the pointer never
  enter the scan. `/debug`'s level stats cover the same columns (all
  rows) -- use them for the exposure check (dark cells well under
  ~100, white well over ~180) and, with `/jpg`, to check the region
  placement.
- `CIRCLE_STRIP_FLIP`: set to 1 if the data cells read opposite to
  the painted order along X (window 0 = MSB = the data cell nearest
  the marker, i.e. the strip's left/inner end, by default; check by
  stepping one code with `/raw` and seeing whether the value
  increments or wraps backwards).
- Camera orientation: X (the 800 px dimension at SVGA) is radial --
  perpendicular to the graduated lines, spanning the code band and the
  tic band; Y is tangential -- the direction the circle moves as the
  telescope slews. The fixed pointer line must sit at mid-height, and
  the decoder reports the strip nearest to it (`/pos` returns 503 when
  no strip is in view; the crossed strip under the pointer is the
  realistic reading case).
- Exposure/gain are fixed in `setup()`: AEC/AGC off, manual exposure
  via `s->set_aec_value(s, 300)` (OV2640 range 0..1200). With the
  studio lights the levels must sit far apart (dark well under ~100,
  white well over ~180); raise/lower the value until +/-40 of noise
  still decodes.

The sketch intentionally serves fresh captures on request (no streaming).
Averaging over the strip's columns gives roughly log2(cols) bits of
noise immunity per pixel.

### Fine reading (sub-5-min resolution)

The coarse code only says which 5-min (HA) / 0.5-deg (DEC) sector the
pointer is in. The full resolution comes from measuring WHERE the
fixed pointer line sits inside that sector: after the code decodes,
the sketch scans the POINTER ZONE (the columns from just right of the
VSEP line to the RIGHT FRAME BORDER -- `POINTER_COL_START 545` at the
640-column reference, scaled by width/640 like the rest; the pointer
runs from VSEP to the border, so it is the only ink there) with its
OWN threshold -- an Otsu over the zone's own pixels, NOT the
strip-column threshold, because the codes are printed (predictable
contrast) while the graduations and pointer are engraved on brass
(different background/contrast). If that still misbehaves on real
brass images, `GET /finecal` tunes it live (NVS-persisted, no
reflash):

- `?thr=N` - manual pointer-zone threshold (0 = auto Otsu, default)
- `?cov=F` - min dark coverage fraction of the zone's columns for a
  pointer row (default 0.70); lower it (e.g. 0.5) for a faint
  engraved pointer
- `?thin=F` - max run height in cells that still counts as the thin
  pointer (default 0.70 = the strip filter); raise it if the engraved
  line renders thicker
- `?default=1` - restore all three

It then finds the thin
dark run (thinner than 0.7 cell, so strips never qualify) nearest
mid-height -- the pointer is mounted there -- and converts its height
offset from the decoded strip's centre into sectors using the MEASURED
cell pitch (`marker/12 x 14.056` cells per 5-min step):

```
delta = (pointerY - stripCenterY) / (pitch * 14.056)   # in 5-min sectors
VALUE = (code + delta) * 5/60 h  (HA, wrapped to 0..24) | -90 + (code + delta)*0.5 deg (DEC)
```

The offset is trusted only within +/-0.55 sectors; outside that (or if
no thin run is found) `VALUE` stays the coarse strip value and
`FINE=0`. When `FINE=0`, `/pos` also answers with a `FINE_ERR=` line
naming the exact fine stage that failed, with the numbers to fix it:

- `pointer zone col X..Y out of frame WxH - full-anatomy framing
  (CAL~13) needed for fine` - the pointer zone lies outside the
  frame (close framing): coarse by design until you reframe/`/celpx`.
- `pointer zone cols X..Y: max_cov=a/b need=c thr=d - pointer too
  faint (exposure?) or not over the zone (/finecal cov=/thr=)` - no
  row of the zone is dark enough: raise exposure, check the pointer
  actually crosses the zone in `/jpg`, or retune with `/finecal`.
- `pointer zone: too few dark px (a/b thr=c) - pointer not over the
  zone or contrast too low (/finecal?thr=)` - the zone's own
  threshold found almost no ink (<0.2%): very low contrast engraved
  pointer - try a manual `/finecal?thr=`.
- `pointer zone: dark runs but none thin (thin_max=.. rejected_up_to=..
  thin_limit=..) - zone covers strips/marks or pointer merged into a
  run (/finecal thin=)` - something thicker than a pointer line is in
  the zone (framing shifted: strips or marks reaching past the rim),
  or the pointer smeared into a strip-height blob (focus/exposure).
- `pointer offset D sectors out of range (ptrY=.. stripY=..
  sectorPx=..)` - the pointer was measured but sits ~half a sector
  from the decoded strip's centre: wrong strip decoded, geometry
  scaled wrong (SECTOR_CELLS/CAL_CELL_PX), or a direction issue -
  check `/debug` `dir=` (auto-learned; `unknown` = no second strip
  decoded yet).

One 5-min sector is 7.4 mm; if the pointer is located to
~0.2 px at ~13 px/cell, the fine resolution is ~0.05 sector = ~15
arcsec of HA - about 20x the coarse step.

Requirements and knobs:

- The pointer zone must be inside the frame: full-anatomy 4:3 framing
  (`CAL_CELL_PX` ~13 via `/celpx?v=13`, `STRIP_COL_*` ~35..395). At
  the close framing (CAL 19) the zone falls outside the frame and
  reading silently degrades to coarse (`FINE=0`) - by design.
- Direction: learned AUTOMATICALLY from the second strip in view --
  the FOV spans ~2.66 sectors, so a neighbouring code is almost
  always visible; decoding it tells whether codes advance downward
  (+Y) or upward, and the fine correction follows (sticky in RAM,
  re-confirmed nearly every frame; costs ~1-2 ms of the ~180 ms
  frame). `/debug` shows the learned direction as
  `fine=<hits>/<misses> dir=+1|-1|unknown last_delta=..`. The
  `CIRCLE_FINE_FLIP` flag remains only as a FALLBACK for the rare
  framing where no second strip ever decodes (set 1 if codes increase
  UPWARD in the frame; default 0 = downward, as painted and as in the
  test targets). If `/jpg` looks flipped upside down, fix the sensor
  first with `/flip?v=1` (a vertical flip is what inverts the sweep
  direction / DELTA sign).
- Exposure matters more than for the coarse code: the pointer line is
  1-2 px tall, so it needs real contrast (`/debug` band stats, dark
  well under ~100).
- `/debug` reports `fine=<hits>/<misses> last_delta=<last offset>` and
  `fine_err=<last reason>` to verify it engages; `/bench` prints
  `fine=` when it measures one; the serial log prints the reason on
  every coarse fallback.
- Consumers only parsing `VALUE` (push_to.py, the INDI driver) get the
  fine value with no changes; `/raw` stays code-only.

## Host console

`push_to.py`, Python 3, standard library only.

Edit the site and system block at the top:

- `LATITUDE_DEG`, `LONGITUDE_EAST_DEG` (east positive)
- `ESP32_HA_URL`, `ESP32_DEC_URL` (IPs of the two cameras)
- `HA_TOLERANCE_MIN`, `DEC_TOLERANCE_ARCMIN`
- tone constants if you want a different pitch range

Run:

```
python3 push_to.py --ra 5.588 --dec -5.39      # real readers
python3 push_to.py --ra 5.588 --dec -5.39 --simulate   # push-to by hand with arrow keys
python3 push_to.py --ra 5.588 --dec -5.39 --simulate --auto   # auto-converge demo
python3 push_to.py --ra 5.588 --dec -5.39 --once       # single frame
python3 push_to.py --ra 5.588 --dec -5.39 --quiet      # tones only, no display (INDI helper)
```

### Simulation with arrow keys

`--simulate` fakes the circle readers and lets the operator slew the
simulated telescope with the arrow keys, which is the real operating
experience: move onto the target until the tone climbs and the double
beep fires.

- Right arrow: RA +5 min of time (real HA -5 min)
- Left arrow: RA -5 min of time (real HA +5 min)
- Up arrow: DEC +0.5 deg ; Down arrow: DEC -0.5 deg
- Holding a key auto-repeats; steps accumulate while buffered
- Ctrl-C quits (works in raw mode); terminals only (pipe-friendly
  degradation: keys are ignored, `--auto` gives the same screen)

The step sizes match one code cell on each circle, so the keyboard
simulator moves the same quantum the push-to tone propagates. The
simulated reading carries a small jitter (15% of a cell) so the display
behaves like a real readout.

The simulated telescope has sidereal tracking on, like the real mount
when driven: the pointing RA is held between keystrokes while the HA
circle drifts at the sidereal rate (~15 arcsec/s, one 5 min code cell
per ~5 minutes), so the real HA readout creeps forward the way it does
on the actual telescope with the clock drive running.

Behaviour:

- LST each frame from UTC and east longitude
  (GMST = 280.46061837 + 360.98564736629 x (JD - 2451545.0), plus
  longitude; verified against the 2024-03-20 00:00 UTC epoch,
  GMST = 11h 52m).
- Real RA = LST - real HA (mod 24h), the same convention the telescope
  circles use.
- One short tone per update period; frequency rises exponentially from
  400 Hz (10 deg away) to 2000 Hz (on target), 400 Hz while outside the
  converge range. Double beep on entering the tolerance box, done after
  60 s inside it.
- Terminal display: target RA/DEC, real HA/DEC, real RA, LST, angular
  error, current tone, status. Rewrites in place on terminals.
- `--quiet` skips the display entirely and keeps the tones: this is the
  mode launched by the INDI driver, so the beeps come out of the Pi's
  audio while the coordinates are shown by the INDI client instead.

## Testing without cameras

`devtools/fake_cams.py` serves the same HTTP interface as the real
ESP32-CAM readers on two local ports, so the whole host chain runs with
no hardware:

```
python3 devtools/fake_cams.py --ha 6.12 --dec 23.4      # fixed readings
python3 devtools/fake_cams.py --drift --ra 5.588 --dec-target -5.39
python3 devtools/fake_cams.py --fail                    # band unreadable
python3 devtools/fake_cams.py --jitter 0.005            # noisy readings
```

It answers `GET /pos` with `AXIS=/CODE=/VALUE=` lines exactly like the
sketch (wrong code 503 + `ERROR=` with `--fail`), plus `/raw`. `CODE=`
holds the same mapping the decoders use (HA: minutes / 5, DEC:
(deg + 90) / 0.5), so client and server stay consistent.

`--drift` mimics a driven scope: it holds a pointing RA (HA comes from
LST at `--longitude`) and converges onto `--ra` / `--dec-target`, so a
GOTO launched from KStars/Ekos against the INDI driver ends in the
double beep within a couple of minutes, hands-free.

To exercise `push_to.py`'s real HTTP path, point
`ESP32_HA_URL` / `ESP32_DEC_URL` in the edit block at
`http://127.0.0.1:8801/pos` and `http://127.0.0.1:8802/pos`. For the
INDI driver, set `HA_URL` / `DEC_URL` in `PUSH_TO_CONFIG` to the same
addresses.

### Bridge from a real INDI mount

`devtools/mount_cams.py` serves the same reader interface but takes its
sky position from a real mount, by snooping an INDI telescope driver
(e.g. EQMod) on an indiserver - move that mount by hand and the whole
push-to chain runs against genuine sky motion:

```
python3 devtools/mount_cams.py                 # snoops 127.0.0.1:7624
python3 devtools/mount_cams.py --host 192.168.x.y --device "EQMod Mount"
```

It reads `EQUATORIAL_EOD_COORD` (epoch of now), computes
HA = LST - RA at `--longitude` and serves `/pos` + `/raw` on the same
ports as fake_cams; clients are configured identically. With no mount
data for 10 s (`--stale`) it answers 503 like an unreadable band, and
it reconnects automatically if the indiserver or the mount connection
drops. It speaks the raw INDI XML protocol (stdlib only) and never
sends anything to the mount but its subscription.

## INDI telescope driver (Pi 5)

`indi_push_to/indi_push_to_circle.cpp` is a driver-only telescope
(no motor control). It reads the two ESP32-CAM circle readers over HTTP
every polling cycle, computes LST from the site location and UTC, and
reports RA/DEC like a normal telescope, so SkyChart, Stellarium, KStars
or Ekos simply show where the telescope is pointing in real time.

Selecting a target / GOTO in the client launches the push-to helper

```
push_to.py --ra <ra hours> --dec <dec degrees> --quiet
```

so the operator hand-slews while the tone rises and the double beep
marks the tolerance box. The helper exits itself; the driver's slew
state (SLEWING -> TRACKING when within 0.2 deg -> IDLE on helper exit)
follows along. The driver runs on any INDI build; it compiles against
both libindi 1.9.9 (Debian bookworm) and 2.x (trixie).

Build on the Pi 5:

```
sudo apt install build-essential cmake libindi-dev
cd indi_push_to
cmake -B build . && cmake --build build
sudo cmake --install build        # installs /usr/local/bin/indi_push_to_circle
sudo cp ../push_to.py /usr/local/bin/push_to.py && sudo chmod +x /usr/local/bin/push_to.py
```

Run it:

```
indiserver -v indi_push_to_circle &
```

then connect from SkyChart/Stellarium/KStars (INDI driver
`Push-To Circle Reader`). Driver properties:

- `PUSH_TO_CONFIG` (Options tab): `HA_URL` / `DEC_URL` (the two
  `http://<cam>/pos` endpoints) and `HELPER` (path of push_to.py).
- `TELESCOPE_LOCATION`: site latitude / longitude (east positive) /
  elevation, used for the LST computation. Saved to the driver config
  on change.
- Sync (Framing tab): stores an offset applied to the reported
  coordinates only, for small circle misalignments - the raw circle
  readings stay untouched.
- Goto: starts the helper; Abort/Disconnect kill it.

Nothing moves at any point; the driver is strictly a coordinate reader
plus the audio push-to guide.

## Test band image generator

`devtools/make_test_image.py` renders a synthetic field of view in the
style of the reference images, with the final geometry: the mobile
part moves vertically (tangential = Y, radial = X), the code strips
are horizontal bands (27 cells along X: 2-cell lead-in, 12-cell
marker, 1-cell gap, 9 Gray cells, 3-cell tail) stacked one per 5-min
line in a LEFT radial band, the graduated marks (long 5-min at each
strip's height, short 1-min at the fifths, anchored at the rim) sit in
a separate band to their RIGHT, and the fixed pointer is a single thin
horizontal line at mid-height that ends on its left where the
graduation tics start (at the rim, the marks' anchored right-hand
ends) and extends rightward across the pointer zone -- it never
crosses the tic band or the code band -- the fine reading is the
pointer height interpolated between graduated lines. Use it as a print/screen
reference for laying out the real circle bands, or as a decode test
target:

```
python3 devtools/make_test_image.py --codes 25 150          # HA codes
python3 devtools/make_test_image.py --codes 90 --axis dec
python3 devtools/make_test_image.py --codes 0 287 --noise 60  # robustness
python3 devtools/make_test_image.py --codes 25 --pointer-shift 12  # fine reading
```

The generator's self-check also verifies the fine reading: it measures
the pointer's offset from the strip centre in sectors and compares it
to the ground-truth pointer position (`--pointer-shift N` moves the
pointer N rows off mid-height to sweep the sector).

Output is an 8-bit grayscale BMP (same format as `GET /bmp`). Every
image is self-checked before it is written: a Python mirror of the
intended decode pipeline for this layout (locate the strip's row
window by dark coverage per row over the code-band columns with a
run-height filter that rejects the thin marks and the pointer, strip
chosen nearest mid-height -> radial profile along X -> Otsu -> widest
dark run -> 11..13-cell guard -> 9 windows -> Gray) must recover the
requested codes, including the two-strips-in-view case (the full-frame
decode returns the strip nearest mid-height, where the pointer is
drawn; with that strip cropped away the decoder must lock onto the
other one). Validated: all 288 HA + 360 DEC codes decode at +/-40
luma noise, plus 120 random two-strip frames (cell sizes 18..24,
noise 0/20/40, both decodes per frame = 240/240 checks).
`example_test_band.bmp` is a pre-generated example (codes 25 and
150; the full-frame decode returns 25, the strip under the pointer,
and 150 after that strip is cropped away).

## Printable code strips

`devtools/make_code_strips_svg.py` generates the code-band artwork as
A4 sheets, modelled on the i25 strip sheet: the codes are printed on
~20 long strips to glue around the circle instead of 288 individual
blocks. Two variants are committed:

- `devtools/ha_code_strips_0.5265mm.svg` - the geometry.svg cell
  (0.5265 mm; 27 cells = 14.21 mm), for the camera parallel to the
  graduations.
- `devtools/ha_code_strips_0.4000mm.svg` - the compact cell (0.40 mm;
  27 cells = 10.80 mm), for the rotated camera (Xcam perpendicular to
  the graduations), which allows a closer camera (~15-20 mm) and more
  pixels per 5-min pitch.

Both hold 20 strips (10 columns x 2 page rows) covering all 288 HA
codes (8 strips of 15 codes, 12 of 14). Regenerate or retune:

```
python3 devtools/make_code_strips_svg.py                     # std cell
python3 devtools/make_code_strips_svg.py --cell-mm 0.40      # compact
python3 devtools/make_code_strips_svg.py --axis dec --strips 30
```

Strip anatomy (radial direction): [1.5 mm inner margin][2-cell
lead-in + 12-cell marker + 1-cell gap + 9 Gray cells + 3-cell tail][0.5
mm outer margin]. Both margins are completely empty (no labels, no
ticks) except the first code row of each strip, which carries its code
number (rotated) in the inner margin - so the labeled end IS the
marker/inner end, facing the circle centre; the 6 mm tab above each
strip is an empty handling band, cut off before gluing. The only
cut guides are the vertical column lines. Lengthwise a strip
is exactly n x 7.4 mm with row centres at (k + 1/2) x 7.4 mm, so
butt-joined strips keep the exact standard pitch across the joints.

Printing and gluing:

1. Print at 100 % scale (no fit-to-page) and verify the 74 mm check
   bar on each sheet (10 code pitches) with a ruler.
2. Cut the strips apart along the vertical cut lines, and cut off the
   6 mm empty tab above each strip before gluing.
3. Butt-join the strips end to end around the circle, labeled
   (marker) end toward the centre. The 0.5 mm outer margin must stay
   clear of the existing graduation marks; align each strip's first
   and last code rows with their 5-min graduation lines - the exact
   (k + 1/2) x 7.4 mm row-centre pitch carries the alignment across
   the whole strip.
4. When a strip is too long for one piece, cut it mid-pattern between
   two code rows only - the row-centre pitch survives any joint.

Every generated sheet is self-checked: the dark-cell runs are compared
against the reference 27-cell pattern for all codes, all intra-strip
pitches are verified to exactly 7.4 mm, and a full raster decode (the
`make_test_image.py` pipeline at 19 px/cell) recovers every one of the
288 rows with zero failures.

## Printable calibration target

`devtools/make_test_target_svg.py` generates a print-and-shoot check
target in the real instrument geometry: `devtools/ha_test_target.svg`
(A4 portrait) holds 10 well-separated fields in a 2 x 5 grid, EACH
MEANT TO BE SHOT INDIVIDUALLY. Each field is a drawn rectangle
representing the FULL CAMERA FOV: default 26.21 x 19.66 mm -- the full
radial anatomy at a true 4:3 aspect, matching the 800x600 (SVGA) frame
(retune with `--fov-w/--fov-h` to your camera's actual view): place
the paper under the camera so the printed frame coincides with the
camera view.

Inside each frame the scene is simulated as the camera sees it:

- the fixed pointer line at the frame's MID-HEIGHT (the pointer is
  fixed, roughly at half FOV height), running from the rim (where the
  tics' anchored right-hand ends are) across the pointer zone only;
- code strips as horizontal bands at the exact 7.4 mm pitch, code zone
  starting at the frame's left edge (the aim position); the 4:3 FOV
  spans ~2.7 pitches, so 2-3 CODES ARE VISIBLE: the nearest strip at a
  per-field sweep phase (-3.33 .. +3.33 mm, odd quarter-1-min-step
  offsets, never coinciding with a mark) plus the neighbouring strips
  (codes +/-1) drawn and CLIPPED at the frame edge exactly as the real
  view would cut them;
- the 1-min/5-min marks in their band to the right, anchored at the
  rim.

The expected reading is the strip NEAREST the pointer: printed below
each frame (F1: CODE=0 ... F10: CODE=287, with the pointer offset and
which neighbour codes are also in view -- those must NOT be returned).
Captions and labels stay outside the frames. Print at 100 % scale
(verify the 74 mm bar = 10 pitches with a ruler).

Matching the frame to the camera distance: at the full-anatomy 4:3
frame the tangential FOV is ~19.7 mm (camera ~45 % farther from the
circle than at the 13.5 mm measurement) and the cell is ~12.9 px at
640 columns, i.e. `CAL_CELL_PX` ~13 (set live with `/celpx?v=13`) with
`STRIP_COL_*` covering ~35..395. At the current close position
(13.5 mm tangential, 18 mm radial) only the code zone fits in view --
regenerate with `--fov-w 18 --fov-h 13.5` for that case (the
rim/pointer then lie outside the frame by construction) and keep
`CAL_CELL_PX` 19.

```
python3 devtools/make_test_target_svg.py                    # default 10 fields
python3 devtools/make_test_target_svg.py --codes 5 100 200  # custom selection
python3 devtools/make_test_target_svg.py --fov-w 18 --fov-h 13.5
python3 devtools/make_test_target_svg.py --wrap 360         # DEC neighbour codes
```

## Next steps

- Fine reading: done (`DELTA=`/`FINE=` in `/pos`; see the "Fine
  reading" section). The correction direction is auto-learned from
  the second strip in view (`/debug` `dir=`); `CIRCLE_FINE_FLIP` is
  only a fallback - verify against a known slew and set it only if
  the FOV never shows two strips.
- Band artwork generator for the code band: done
  (`make_code_strips_svg.py`, see "Printable code strips"); the
  graduation-mark band is the existing instrument artwork.
- Optional: ESP32-CAM soft-AP fallback and NTP on the host side.
