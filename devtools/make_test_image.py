#!/usr/bin/env python3
"""Generate a synthetic code-band test image (graduated-circle style).

Measured on the real instrument (and confirmed): the mobile part moves
VERTICALLY through the field of view -- the tangential direction is the
camera's Y axis, the radial direction is X. The FOV has two parts:

- Mobile part (the circle), in two radial bands side by side:
  - LEFT: the code strips. Each strip is 27 cells laid out ALONG THE
    RADIUS (left to right: [2-cell lead-in][12-cell dark marker]
    [1-cell gap][9 Gray data cells, MSB nearest the marker][3-cell
    tail]), one cell tall. Strips stack vertically, one per 5-min
    graduation, each ALIGNED with its long (5-min) mark: same height,
    codes only put a number on that mark.
  - RIGHT: the graduated marks, anchored at the rim: long (5-min,
    70% of the band, at each strip's height) and short (1-min, 40%,
    at the fifths between).
- Fixed part: a single thin pointer line, HORIZONTAL (parallel to the
  marks), at a fixed height (mid-FOV here). A vertical separator line
  (VSEP) separates the mobile part from the fixed part; the pointer
  runs from VSEP to the right FOV border; it never crosses the code
  band. The fine reading is the pointer height interpolated between
  graduated lines.

The image is written as an 8-bit grayscale BMP (same format as the
camera's GET /bmp), and every generated image is self-checked by a
Python mirror of the intended ESP32 decode pipeline for this layout:
per-row dark coverage over the code-band columns (width-filtered so
the thin marks are rejected; the pointer never enters the code band),
strip chosen nearest mid-height (where the pointer sits), radial
profile along the strip's rows, then
Otsu -> widest dark run (12-cell marker) -> guard -> 9 windows -> Gray,
then the fine reading: the pointer line's height in the pointer zone
(thin dark run nearest mid-height, right of the rim) relative to the
strip's centre, in 5-min sectors, checked against the ground truth.
Two strips in one frame exercise the "adjacent strips in view" case:
the full-frame decode returns the strip nearest mid-height (the one
at the pointer's height); with that strip cropped away the decoder
must lock onto the other one.

Examples:
  python3 make_test_image.py                        # codes 25 and 150
  python3 make_test_image.py --codes 0 287 --cell 24
  python3 make_test_image.py --codes 90 --axis dec  # prints DEC value
  python3 make_test_image.py --noise 40             # robustness check
"""

import argparse
import random
import struct
import sys
import os

MARKER_CELLS = 12
GAP_CELLS = 1
LEAD_CELLS = 2
TAIL_CELLS = 3
N_BITS = 9
GROUP_CELLS = LEAD_CELLS + MARKER_CELLS + GAP_CELLS + N_BITS + TAIL_CELLS

# Geometry: tangential direction = vertical (rows), radial = columns.
# LEFT radial band = code strips, RIGHT radial band = graduated marks.
#
# Real-instrument dimensions (geometry.svg, standard scale: the 5-min
# spacing = 7.4 mm; the sketch is roughly to scale). All constants are
# derived from it, in cell pitches (CELL_MM):
#
#   5-min spacing (sector)         7.400 mm = 14.056 cells
#   1-min spacing                  1.480 mm =  2.811 cells (sector/5)
#   code strip (27 cells)         14.215 mm radial = 0.526467 mm/cell
#   code strip tangential height   2.046 mm =  3.887 cells (0.2766 sector)
#   inner margin (code-zone edge -> pattern) 1.429 mm = 2.715 cells
#   gap pattern end -> graduation zone       0.601 mm = 1.141 cells
#   graduation zone (radial)       4.929 mm =  9.362 cells
#   5-min mark: 98.4% of the graduation zone (spans it)
#   1-min mark: 58.7% of the 5-min mark, anchored at the rim
#   pointer zone beyond rim        4.555 mm =  8.652 cells
#
# Porting to DEC: change SECTOR_MM (the DEC circle's 0.5 deg code
# spacing, in mm) and the code count; CELL_MM can be re-chosen the same
# way -- the decoder only needs the 27-cell pattern and CAL_CELL_PX.
CELL_MM = 0.526467
SECTOR_MM = 7.4
STRIP_HEIGHT_MM = 2.046
INNER_MARGIN_MM = 1.429
GAP_TO_TICS_MM = 0.601
POINTER_ZONE_MM = 4.555
TIC_ZONE_MM = 4.929
TOP_MARGIN = 40
BOTTOM_MARGIN = 40
MARK_WIDTH = 3
POINTER_WIDTH = 3
VSEP_WIDTH = 3                    # vertical separator line width (px)
# Graduation tick lengths, calibrated against D (the 5-min spacing /
# code pitch): long (5-min) ticks > D/2, short (1-min) ticks ~D/3.
# All anchored at the VSEP line, extending toward the codes.
MARK_FRAC_LONG = 0.66             # 5-min ticks: 0.66 x D (measured 4.848/7.4)
MARK_FRAC_SHORT = 1.0 / 3.0       # 1-min ticks: ~D/3 (measured 2.844/7.4)

# Fine reading (mirrors esp32cam_circle.ino): the pointer line's height
# inside the pointer zone, relative to the decoded strip's centre, in
# 5-min sectors, refines the coarse code value. The pointer-zone
# columns are 640-reference constants, scaled by width/640 exactly like
# the sketch; if they fall outside the frame (close framing) the
# decoder returns no delta and the value stays coarse.
POINTER_COL_START = 545           # scan start (just right of VSEP at rim 529)
SECTOR_CELLS = 14.056             # 5-min spacing / cell = 7.4 / 0.5265
# Pointer-zone processing (mirrors the sketch / /finecal knobs): the
# zone gets its OWN Otsu threshold (engraved brass contrast differs
# from the printed codes), plus the coverage/thin-run knobs.
PZ_COV_FRAC = 0.70                # min dark coverage fraction per row
PZ_THIN_FRAC = 0.70               # max run height (x cell) for 'thin'
PZ_DARK_FRAC = 0.002              # sanity: zone must be >=0.2% dark
# Fine-correction direction FALLBACK (mirror of the sketch): normally
# learned from the second strip in view; used only when no second strip
# decoded (e.g. single-strip rendering).
CIRCLE_FINE_FLIP = 0              # 1 = codes increase upward in the frame


def gray_from_code(n):
    """Code index -> 9-bit Gray word (binary reflected Gray code)."""
    return (n ^ (n >> 1)) & ((1 << N_BITS) - 1)


def code_value(n, axis):
    """Code index -> displayed axis value, as angleFromCode() in the sketch."""
    if axis == "ha":
        h = n * 5 / 60.0  # 288 codes x 5 min-of-time
        return "%.4f h" % h
    d = -90.0 + n * 0.5  # 360 codes x 0.5 deg
    return "%.4f deg" % d


def render(codes, cell, cal_cell_px, noise=0, seed=1, pointer_shift=0):
    """Return (pix, w, h, strip_rows, band_cols).

    strip_rows[k] = (y0, y1) of code k's strip; band_cols = (x0, x1) of
    the code band (the strips' radial extent).
    """
    inner = round(INNER_MARGIN_MM / CELL_MM * cell)
    band_x0 = inner
    strip_h = max(1, round(STRIP_HEIGHT_MM / CELL_MM * cell))
    band_x1 = band_x0 + GROUP_CELLS * cell
    tics_x1 = band_x1 + round(GAP_TO_TICS_MM / CELL_MM * cell) \
        + round(TIC_ZONE_MM / CELL_MM * cell)
    w = tics_x1 + round(POINTER_ZONE_MM / CELL_MM * cell)
    sector = round(SECTOR_MM / CELL_MM * cell)
    h = TOP_MARGIN + len(codes) * sector + BOTTOM_MARGIN

    pix = [[255] * w for _ in range(h)]

    def hline(y0, x0, x1, width=MARK_WIDTH):
        for yy in range(max(0, y0), min(h, y0 + width)):
            row = pix[yy]
            for xx in range(max(0, x0), min(w, x1)):
                row[xx] = 0

    strip_rows = []
    for k, n in enumerate(codes):
        yc = TOP_MARGIN + k * sector + sector // 2   # strip center = long mark
        y0 = yc - strip_h // 2
        y1 = y0 + strip_h
        strip_rows.append((y0, y1))

        # Code strip: GROUP_CELLS cells side by side along the radius.
        g = gray_from_code(n)
        pattern = [0] * LEAD_CELLS + [1] * MARKER_CELLS + [0] * GAP_CELLS
        pattern += [(g >> (N_BITS - 1 - i)) & 1 for i in range(N_BITS)]
        pattern += [0] * TAIL_CELLS
        for i, dark in enumerate(pattern):
            if dark:
                hline(y0, band_x0 + i * cell, band_x0 + (i + 1) * cell,
                      strip_h)

        # Long (5-min) mark at the strip's height, short (1-min) marks
        # at the fifths below it (until the next strip's mark); lengths
        # calibrated against D (the sector), anchored at VSEP.
        hline(yc - MARK_WIDTH // 2, tics_x1 - int(MARK_FRAC_LONG * sector),
              tics_x1)
        for j in range(1, 5):
            ys = yc + j * sector // 5
            hline(ys - MARK_WIDTH // 2,
                  tics_x1 - int(MARK_FRAC_SHORT * sector), tics_x1)

    # VSEP: vertical separator line between the mobile part (codes +
    # graduations, left of it) and the fixed part (pointer only, right
    # of it, extending to the frame border).
    for xx in range(tics_x1, min(w, tics_x1 + VSEP_WIDTH)):
        for yy in range(h):
            pix[yy][xx] = 0

    # Fixed part: one thin pointer line at mid-height, from VSEP all
    # the way to the right frame border -- parallel to the marks, never
    # crossing the tic band or the code band.
    yp = h // 2 + pointer_shift
    hline(yp - POINTER_WIDTH // 2, tics_x1, w, POINTER_WIDTH)

    if noise:
        rng = random.Random(seed)
        for yy in range(h):
            row = pix[yy]
            for xx in range(w):
                v = row[xx] + rng.randint(-noise, noise)
                row[xx] = 0 if v < 0 else (255 if v > 255 else v)

    return pix, w, h, strip_rows, (band_x0, band_x1)


# ---- Python mirror of the intended ESP32 decode pipeline (self-check) ----

def otsu(hist, total):
    sum_all = float(sum(i * hist[i] for i in range(256)))
    sum_b = 0.0
    w_b = 0
    w_f = total
    max_var = -1.0
    best = 127
    for t in range(256):
        w_b += hist[t]
        if w_b == 0:
            continue
        w_f = total - w_b
        if w_f == 0:
            break
        sum_b += t * hist[t]
        m_b = sum_b / w_b
        m_f = (sum_all - sum_b) / w_f
        var = w_b * w_f * (m_b - m_f) ** 2
        if var > max_var:
            max_var = var
            best = t
    return best


def decode_strip_rows(pix, w, x0, x1, y0, y1, cal_cell_px, quiet=False):
    """1-D radial pipeline over rows y0..y1 (mirror of the sketch's
    decodeStripCode helper): average the strip's rows -> Otsu -> widest
    dark run (the 12-cell marker, 11..13-cell guard) -> 9 fixed windows
    after the gap -> Gray. Returns (code, pitch) or (None, None).
    quiet=True for the secondary-strip direction probe (clipped strips
    at the frame edge fail often there)."""
    sr = y1 - y0
    prof = []
    for x in range(x0, x1):
        acc = 0
        for y in range(y0, y1):
            acc += pix[y][x]
        prof.append(acc // sr)

    hist = [0] * 256
    for v in prof:
        hist[v] += 1
    thr = otsu(hist, len(prof))
    dark = [v for v in prof if v <= thr]
    white = [v for v in prof if v > thr]
    bit_thr = thr
    if dark and white:
        bit_thr = 0.5 * (sum(dark) / len(dark) + sum(white) / len(white))

    best_start, best_w, cur_start = -1, 0, -1
    for i in range(len(prof) + 1):
        is_dark = i < len(prof) and prof[i] <= thr
        if is_dark and cur_start < 0:
            cur_start = i
        elif not is_dark and cur_start >= 0:
            if i - cur_start > best_w:
                best_w, best_start = i - cur_start, cur_start
            cur_start = -1
    if best_start < 0 or best_w < 11 * cal_cell_px or best_w > 13 * cal_cell_px:
        return None, None
    pitch = best_w / MARKER_CELLS
    band_start = best_start + best_w + int(GAP_CELLS * pitch + 0.5)
    gray = 0
    for i in range(N_BITS):
        xa = band_start + int(i * pitch + 0.5)
        xb = band_start + int((i + 1) * pitch + 0.5)
        if xa < 0 or xb <= xa or xb > len(prof):
            return None, None
        avg = sum(prof[xa:xb]) / (xb - xa)
        if avg <= bit_thr:
            gray |= 1 << (N_BITS - 1 - i)
    return gray_to_binary(gray), pitch


def gray_to_binary(g):
    g ^= g >> 8      # 9-bit word: propagate MSB first, then halve shifts
    g ^= g >> 4
    g ^= g >> 2
    g ^= g >> 1
    return g & ((1 << N_BITS) - 1)


def decode(pix, w, h, band_cols, cal_cell_px, pointer_cols=None,
           pz_cov_frac=PZ_COV_FRAC, pz_thin_frac=PZ_THIN_FRAC,
           pz_thr_override=0, wrap=288):
    """Radial-strip decode: locate the strip's row windows (coverage per
    row over the code-band columns; best AND second-best run, both
    nearest mid-height), decode the primary via the 1-D pipeline, learn
    the fine-correction direction from the second strip's code (sticky
    autoDir in the sketch), then measure the pointer line's height in
    the pointer zone for the fine offset. Returns
    (code index or None, delta in sectors or None)."""
    x0, x1 = band_cols
    ncols = x1 - x0

    hist = [0] * 256
    for y in range(h):
        row = pix[y]
        for x in range(x0, x1):
            hist[row[x]] += 1
    thr = otsu(hist, ncols * h)

    # Strip rows: dark coverage per row within the code band. The
    # marker alone (code 0, no dark data cells) gives 12/27 = 0.44 of
    # the strip; the thin pointer line is rejected by the height filter.
    min_cov = 0.30 * ncols
    min_h = max(1, int(0.7 * cal_cell_px))
    rowcov = [0] * h
    for y in range(h):
        row = pix[y]
        c = 0
        for x in range(x0, x1):
            if row[x] <= thr:
                c += 1
        rowcov[y] = c

    # Track the best AND second-best qualifying runs: the second strip
    # in view (FOV spans ~2.66 sectors) reveals which way codes advance
    # along Y -- the fine-correction direction.
    ys = ye = ys2 = ye2 = -1
    best_dist = best_dist2 = -1
    rs = -1
    for y in range(h + 1):
        good = y < h and rowcov[y] >= min_cov
        if good and rs < 0:
            rs = y
        elif not good and rs >= 0:
            if y - rs >= min_h:
                dist = abs((rs + y) // 2 - h // 2)
                if best_dist < 0 or dist < best_dist:
                    best_dist2, ys2, ye2 = best_dist, ys, ye
                    best_dist, ys, ye = dist, rs, y
                elif best_dist2 < 0 or dist < best_dist2:
                    best_dist2, ys2, ye2 = dist, rs, y
            rs = -1
    if ys < 0:
        return None, None

    code, pitch = decode_strip_rows(pix, w, x0, x1, ys, ye, cal_cell_px)
    if code is None:
        return None, None

    # Direction auto-detection (mirror of the sketch's decodeFb block):
    # decode the second strip; if it is the neighbouring code, codes
    # advance along sign(dy) -> dir=+1 means codes increase downward.
    auto_dir = 0
    if ys2 >= 0:
        c2, _ = decode_strip_rows(pix, w, x0, x1, ys2, ye2,
                                  cal_cell_px, quiet=True)
        if c2 is not None:
            dy = 0.5 * (ys2 + ye2 - 1) - 0.5 * (ys + ye - 1)
            if c2 == (code + 1) % wrap:
                auto_dir = 1 if dy >= 0 else -1
            elif c2 == (code - 1 + wrap) % wrap:
                auto_dir = -1 if dy >= 0 else 1
    dirn = auto_dir if auto_dir else (-1 if CIRCLE_FINE_FLIP else 1)

    # Fine reading: thin dark runs (height < thin limit, i.e. the
    # pointer, not a strip) in the pointer-zone columns (from just
    # right of VSEP to the right frame border), nearest mid-height.
    # The zone gets its OWN threshold (Otsu over the zone's pixels or
    # a manual override) - its contrast (engraved brass) can differ
    # from the printed codes'.
    delta = None
    if pointer_cols is None:
        p0 = int(POINTER_COL_START * w / 640.0 + 0.5)
        p1 = w                    # pointer runs to the frame border
    else:
        p0, p1 = pointer_cols
    if 0 <= p0 and 0 < p1 - p0 and p1 <= w:
        pz_hist = [0] * 256
        for y in range(h):
            row = pix[y]
            for x in range(p0, p1):
                pz_hist[row[x]] += 1
        pz_total = (p1 - p0) * h
        pz_thr = pz_thr_override if pz_thr_override > 0 else \
            otsu(pz_hist, pz_total)
        pz_dark = sum(pz_hist[:pz_thr + 1])
        if pz_dark < PZ_DARK_FRAC * pz_total:    # no pointer ink
            return code, None
        min_cov_p = max(1, int(pz_cov_frac * (p1 - p0)))
        thin_max = max(1, int(pz_thin_frac * cal_cell_px))
        prs = -1
        best_run = None
        for y in range(h + 1):
            good = False
            if y < h:
                row = pix[y]
                cov = 0
                for x in range(p0, p1):
                    if row[x] <= pz_thr:
                        cov += 1
                good = cov >= min_cov_p
            if good and prs < 0:
                prs = y
            elif not good and prs >= 0:
                if y - prs < thin_max:   # thin run: pointer, not a strip
                    dist = abs((prs + y) // 2 - h // 2)
                    if best_run is None or dist < best_run[0]:
                        best_run = (dist, prs, y)
                prs = -1
        if best_run is not None:
            _, ry0, ry1 = best_run
            ptr_y = 0.5 * (ry0 + ry1 - 1)
            strip_y = 0.5 * (ys + ye - 1)
            sector_px = pitch * SECTOR_CELLS
            # dirn: +1 codes advance downward (+Y), -1 upward.
            delta = dirn * (ptr_y - strip_y) / sector_px
            if abs(delta) > 0.55:        # sanity, as in the sketch
                delta = None
    return code, delta


def write_bmp(path, pix, w, h):
    row_size = (w + 3) & ~3
    data_off = 54 + 1024
    file_size = data_off + row_size * h
    with open(path, "wb") as f:
        f.write(b"BM")
        f.write(struct.pack("<IHHI", file_size, 0, 0, data_off))
        f.write(struct.pack("<IiiHHIIiiII", 40, w, h, 1, 8, 0,
                            row_size * h, 0, 0, 256, 0))
        for i in range(256):
            f.write(bytes((i, i, i, 0)))
        pad = b"\0" * (row_size - w)
        for y in range(h - 1, -1, -1):     # bottom-up rows
            f.write(bytes(pix[y]))
            f.write(pad)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--codes", nargs="+", type=int, default=[25, 150],
                    help="code indexes to render (default: 25 150)")
    ap.add_argument("--axis", choices=("ha", "dec"), default="ha",
                    help="axis for the printed value mapping")
    ap.add_argument("--cell", type=int, default=24,
                    help="cell size in pixels (default 24)")
    ap.add_argument("--cal-cell-px", type=int, default=24,
                    help="CAL_CELL_PX assumed by the decoder self-check")
    ap.add_argument("--noise", type=int, default=0,
                    help="add +/-N luma noise (robustness check)")
    ap.add_argument("--pointer-shift", type=int, default=0,
                    help="shift the pointer line N rows off mid-height "
                         "(fine-reading check)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="test_band.bmp")
    args = ap.parse_args()

    for n in args.codes:
        if not 0 <= n < (288 if args.axis == "ha" else 360):
            ap.error("code %d out of range for axis %s" % (n, args.axis))

    pix, w, h, strip_rows, band_cols = render(
        args.codes, args.cell, args.cal_cell_px, args.noise, args.seed,
        args.pointer_shift)

    # The fixed pointer sits at mid-height; the decoder reads the strip
    # nearest to it. Mirror the decoder's integer math exactly (run
    # centers (y0+y1)//2 vs h//2, first run wins ties) so this oracle
    # can never disagree with the decoder on a near-tie.
    mid = h // 2
    near = min(range(len(strip_rows)),
               key=lambda k: (abs((strip_rows[k][0] + strip_rows[k][1]) // 2 - mid), k))

    wrap = 288 if args.axis == "ha" else 360

    # Expected fine-correction direction from the rendered layout:
    # codes[k] sit top-to-bottom; if the neighbour below the near strip
    # has code+1 the codes advance downward (dir +1), code-1 -> dir -1;
    # no adjacent-code neighbour -> the sketch/mirror falls back to
    # CIRCLE_FINE_FLIP (0 -> dir +1).
    exp_dir = -1 if CIRCLE_FINE_FLIP else 1
    if near + 1 < len(args.codes):
        below = args.codes[near + 1]
        if below == (args.codes[near] + 1) % wrap:
            exp_dir = 1
        elif below == (args.codes[near] - 1) % wrap:
            exp_dir = -1
    elif near >= 1:
        above = args.codes[near - 1]
        if above == (args.codes[near] + 1) % wrap:
            exp_dir = -1
        elif above == (args.codes[near] - 1) % wrap:
            exp_dir = 1

    # Self-check 1: full frame decodes to the strip nearest mid-height.
    got, delta = decode(pix, w, h, band_cols, args.cal_cell_px, wrap=wrap)
    ok1 = got == args.codes[near]

    # Self-check 3: the fine offset matches the ground-truth pointer
    # position (drawn centre row = h//2 + shift) relative to the near
    # strip's centre, in sectors. Pitch is measured from the marker so
    # allow a small tolerance (measured pitch vs rendered round-off).
    ptr_y = float(h // 2 + args.pointer_shift)
    y0n, y1n = strip_rows[near]
    strip_y = 0.5 * (y0n + y1n - 1)
    exp_delta = exp_dir * (ptr_y - strip_y) / (args.cell * SECTOR_CELLS)
    ok3 = delta is not None and abs(delta - exp_delta) <= 0.06
    # Self-check 2: with the nearest strip cropped away, the decoder
    # must lock onto the other one (adjacent strips in view).
    ok2 = True
    got2 = None
    if len(args.codes) > 1:
        other = 1 - near if len(args.codes) == 2 else (0 if near else 1)
        if (strip_rows[near][0] + strip_rows[near][1]) // 2 > \
                (strip_rows[other][0] + strip_rows[other][1]) // 2:
            cut = strip_rows[near][0]       # nearest strip at the bottom
            sub = pix[:cut]
            h2 = cut
        else:
            cut = strip_rows[near][1]       # nearest strip at the top
            sub = pix[cut:]
            h2 = h - cut
        got2, _ = decode(sub, w, h2, band_cols, args.cal_cell_px, wrap=wrap)
        ok2 = got2 == args.codes[other]

    status = "ok" if (ok1 and ok2 and ok3) else "FAILED"
    print("image %dx%d, self-check: %s" % (w, h, status))
    print("  full frame decode -> %s (strip %d, want %d) %s"
          % (got, near, args.codes[near], "ok" if ok1 else "FAIL"))
    print("  fine delta        -> %s (want %.4f sectors) %s"
          % ("none" if delta is None else "%.4f" % delta,
             exp_delta, "ok" if ok3 else "FAIL"))
    if len(args.codes) > 1:
        print("  cropped decode    -> %s (strip %d, want %d) %s"
              % (got2, other, args.codes[other], "ok" if ok2 else "FAIL"))
    for n in args.codes:
        print("  code %3d = %s (%s axis)" % (n, code_value(n, args.axis),
                                              args.axis.upper()))
    if status != "ok":
        sys.exit(1)
    write_bmp(args.out, pix, w, h)
    print("wrote %s (%d bytes)" % (args.out, os.path.getsize(args.out)))


if __name__ == "__main__":
    main()
