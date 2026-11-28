#!/usr/bin/env python3
"""Generate a printable calibration target (SVG, A4 portrait).

A print-and-shoot test scene in the REAL instrument geometry (same mm
constants as make_test_image.py / the strip sheets): 10 well-separated
fields on the page, EACH MEANT TO BE SHOT INDIVIDUALLY (not a
continuous strip to slide). Every field is one complete radial anatomy
column: a code strip (27 cells, its own code) centred on its long
5-min mark, the 1-min short marks at the fifths (all anchored at the
rim, in their band to the right of the codes), and a thin pointer line
in the pointer zone at a field-specific height. Pointer heights are
offset odd multiples of a quarter 1-min step (0.37 mm) off the mark
heights, so every pointer stays a separate line: it ends on its
left-hand side where the graduation tics start (on their right-hand
side, at the rim) and never merges with or crosses a tic.

Fields are spaced farther apart than the camera's tangential FOV, so
aiming at one field puts no neighbour in frame and the expected reading
is simply that field's code.

Usage: print at 100 %, shoot field Fi centred in the frame, and check
/raw (or /pos) against the caption below the field / the table on
stdout. The full radial anatomy is 26.2 mm wide; at an 18 mm radial FOV
only the code zone fits in view - the tic/pointer bands then lie
outside the FOV (expected).

  python3 make_test_target_svg.py                    # default 10 fields
  python3 make_test_target_svg.py --codes 5 100 200  # custom selection
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_code_strips_svg import gray_from_code, pattern_runs  # noqa: E402

# Real-instrument geometry (mm), identical to make_test_image.py
CELL_MM = 0.526467
SECTOR_MM = 7.4
STRIP_HEIGHT_MM = 2.046
INNER_MARGIN_MM = 1.429
GAP_TO_TICS_MM = 0.601
TIC_ZONE_MM = 4.929
POINTER_ZONE_MM = 4.555
MARK_FRAC_SHORT = 2.844 / 4.929
MARK_FRAC_LONG = 4.848 / 4.929
MARK_W_MM = 0.3           # graduation mark thickness
POINTER_W_MM = 0.2        # pointer line thickness (decoder must reject it)

GROUP_CELLS = 27
PAGE_W, PAGE_H = 210.0, 297.0

CODE_ZONE_MM = INNER_MARGIN_MM + GROUP_CELLS * CELL_MM + 0.486  # 16.13
RIM_MM = CODE_ZONE_MM + GAP_TO_TICS_MM + TIC_ZONE_MM            # from strip left
TOTAL_W_MM = RIM_MM + POINTER_ZONE_MM                           # 26.21

# 10 varied codes: marker-only, sparse, dense, alternating, extremes
DEFAULT_CODES = [0, 43, 85, 127, 150, 170, 200, 213, 255, 287]

# Pointer offset from the field's strip centre, one per field: odd
# multiples of a quarter 1-min step (0.37 mm) - never on a graduation
# mark (multiples of 1.48 mm) and never exactly between two strips.
POINTER_OFFSETS = [-3.33, -2.59, -1.85, -1.11, -0.37,
                   0.37, 1.11, 1.85, 2.59, 3.33]

# Field grid: 2 columns x 5 rows. Vertical pitch 25 mm and column gap
# keep neighbouring fields well outside a ~13.5 mm tangential FOV.
COL_X0 = [40.0, 105.0]    # strip left edge (zone start) per column
ROW_YC = [45.0, 70.0, 95.0, 120.0, 145.0]   # field centres (strip/long mark)


def build(args):
    codes = args.codes
    n = len(codes)
    b = []                       # svg body
    expected = []
    max_off = 0.0

    # title
    b.append('<text x="%g" y="22" font-size="3.5" font-family="Helvetica, '
             'Arial, sans-serif" text-anchor="middle" fill="black">'
             'ESP32-CAM calibration target: %d fields, cell %.4f mm, '
             'pitch %.1f mm - print at 100 %%, shoot one field at a time'
             '</text>' % (PAGE_W / 2, n, CELL_MM, SECTOR_MM))

    for i, code in enumerate(codes):
        x0 = COL_X0[i % 2]
        yc = ROW_YC[(i // 2) % 5]
        rim_x = x0 + RIM_MM
        d = POINTER_OFFSETS[i % len(POINTER_OFFSETS)] + (i // 10) * 0.74
        max_off = max(max_off, abs(d))
        hp = yc + d

        # code strip (only ink inside the strip: the pattern itself)
        for (cs, cn) in pattern_runs(code):
            b.append('<rect x="%g" y="%g" width="%g" height="%g" '
                     'fill="black"/>' % (
                         x0 + INNER_MARGIN_MM + cs * CELL_MM,
                         yc - STRIP_HEIGHT_MM / 2.0,
                         cn * CELL_MM, STRIP_HEIGHT_MM))

        # graduation marks: long (5-min) at the strip centre, short
        # (1-min) at the fifths; anchored at the rim, extending toward
        # the codes
        b.append('<rect x="%g" y="%g" width="%g" height="%g" fill="black"/>'
                 % (rim_x - MARK_FRAC_LONG * TIC_ZONE_MM,
                    yc - MARK_W_MM / 2.0,
                    MARK_FRAC_LONG * TIC_ZONE_MM, MARK_W_MM))
        for s in (-2, -1, 1, 2):
            ys = yc + s * SECTOR_MM / 5.0
            b.append('<rect x="%g" y="%g" width="%g" height="%g" '
                     'fill="black"/>' % (
                         rim_x - MARK_FRAC_SHORT * TIC_ZONE_MM,
                         ys - MARK_W_MM / 2.0,
                         MARK_FRAC_SHORT * TIC_ZONE_MM, MARK_W_MM))

        # pointer line: in the pointer zone only; it ends on its left
        # where the tics start (at the rim) and never crosses a tic
        b.append('<rect x="%g" y="%g" width="%g" height="%g" fill="black"/>'
                 % (rim_x, hp - POINTER_W_MM / 2.0,
                    POINTER_ZONE_MM, POINTER_W_MM))
        b.append('<text x="%g" y="%g" font-size="1.2" font-family="Helvetica,'
                 ' Arial, sans-serif" text-anchor="start" fill="#999999">'
                 'F%d</text>' % (rim_x + POINTER_ZONE_MM + 0.3,
                                 hp + 0.4, i + 1))

        # field caption below the field = the expected reading
        cap_y = yc + max(3.11, abs(d) + 0.4) + 4.0
        b.append('<text x="%g" y="%g" font-size="2.5" font-family="Helvetica,'
                 ' Arial, sans-serif" fill="black">'
                 'F%d: CODE=%d  VALUE=%.5f  (pointer %+.2f mm)</text>'
                 % (x0, cap_y, i + 1, code, code * 5.0 / 60.0, d))

        expected.append((i + 1, hp, code, d))

        # registration crosshair left of the field (outside the code
        # band - for aiming only, never decoded)
        cx, cy = x0 - 5.0, yc
        b.append('<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="#999999" '
                 'stroke-width="0.25"/>' % (cx - 1.25, cy, cx + 1.25, cy))
        b.append('<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="#999999" '
                 'stroke-width="0.25"/>' % (cx, cy - 1.25, cx, cy + 1.25))

    # scale check bar: 10 pitches = 74 mm
    bar_y = ROW_YC[-1] + max_off + 14
    b.append('<rect x="%g" y="%g" width="%g" height="0.6" fill="black"/>'
             % (COL_X0[0], bar_y, 10 * SECTOR_MM))
    for k in range(11):
        b.append('<rect x="%g" y="%g" width="0.3" height="2" fill="black"/>'
                 % (COL_X0[0] + k * SECTOR_MM, bar_y - 0.7))
    b.append('<text x="%g" y="%g" font-size="2.5" font-family="Helvetica, '
             'Arial, sans-serif" fill="black">%.0f mm = 10 pitches - '
             'verify print scale (100 %%).</text>' % (
                 COL_X0[0], bar_y + 6, 10 * SECTOR_MM))

    # footer note
    b.append('<text x="%g" y="%g" font-size="2.2" font-family="Helvetica, '
             'Arial, sans-serif" fill="#555555">shoot each field '
             'individually, centred in the frame (crosshair); the decoder '
             'returns that field\'s code; pointer lines and marks are '
             '0.2/0.3 mm thin and must never be decoded.</text>'
             % (COL_X0[0], bar_y + 12))
    return b, expected


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--codes', nargs='+', type=int, default=DEFAULT_CODES,
                    help='one code per field (default: 10 varied codes)')
    ap.add_argument('--out', default=None)
    args = ap.parse_args()
    if not (2 <= len(args.codes) <= 24):
        raise SystemExit('need 2..24 codes')
    if any(c < 0 or c > 511 for c in args.codes):
        raise SystemExit('codes must be 0..511 (9-bit)')

    body, expected = build(args)
    out = args.out or os.path.join(
        os.path.dirname(os.path.abspath(__file__)), 'ha_test_target.svg')
    svg = '\n'.join([
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" width="%.0fmm" '
        'height="%.0fmm" viewBox="0 0 %g %g">' % (PAGE_W, PAGE_H,
                                                 PAGE_W, PAGE_H),
        '<rect x="0" y="0" width="%g" height="%g" fill="white"/>' % (
            PAGE_W, PAGE_H),
    ] + body + ['</svg>', ''])
    with open(out, 'w') as f:
        f.write(svg)
    print('wrote %s (%d bytes)' % (out, os.path.getsize(out)))
    print('expected readings (shoot field Fi centred -> its code):')
    for (fi, hp, code, d) in expected:
        print('  F%-2d pointer at %+6.2f mm from strip centre  '
              'CODE=%3d  VALUE=%.5f' % (fi, d, code, code * 5.0 / 60.0))


if __name__ == '__main__':
    main()
