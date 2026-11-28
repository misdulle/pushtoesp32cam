#!/usr/bin/env python3
"""Generate a printable calibration target (SVG, A4 portrait).

A print-and-slide test scene in the REAL instrument geometry (same mm
constants as make_test_image.py / the strip sheets): 10 code strips at
the exact 7.4 mm pitch (each a different code), the 1-min/5-min
graduation marks in their band to the right (anchored at the rim), and
a thin pointer line at 10 different heights (P1..P10) in the pointer
zone - each pointer line sits at another phase relative to the strip
centres (five sub-sector phases), offset a quarter of a 1-min step off
the graduation marks so every pointer stays a separate line: it ends
on its left-hand side where the graduation tics start (on their
right-hand side, at the rim) and never merges with or crosses a tic.

Usage: slide the sheet under the camera (tangential = sheet vertical),
watch /raw (or /pos), and check the decode against the expected table
printed below each sheet and on stdout. The full radial anatomy is
26.2 mm wide; at an 18 mm radial FOV only the code zone fits in view -
the tic/pointer bands then lie outside the FOV (expected).

  python3 make_test_target_svg.py                    # default 10 codes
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

BAND_Y0 = 40.0            # top of the strip band
X0 = (PAGE_W - TOTAL_W_MM) / 2.0   # strip left edge (zone start)
RIM_X = X0 + RIM_MM


def sector_center(k, y0=BAND_Y0, sector=SECTOR_MM):
    return y0 + (k + 0.5) * sector


def build(args):
    codes = args.codes
    n = len(codes)
    band_h = n * SECTOR_MM
    b = []                       # svg body

    # title
    b.append('<text x="%g" y="25" font-size="3.5" font-family="Helvetica, '
             'Arial, sans-serif" text-anchor="middle" fill="black">'
             'ESP32-CAM calibration target: %d codes, cell %.4f mm, '
             'pitch %.1f mm - print at 100 %%, slide vertically'
             '</text>' % (PAGE_W / 2, n, CELL_MM, SECTOR_MM))

    # code strips (only ink inside the strips: the pattern itself)
    for k, code in enumerate(codes):
        yc = sector_center(k)
        for (cs, cn) in pattern_runs(code):
            b.append('<rect x="%g" y="%g" width="%g" height="%g" '
                     'fill="black"/>' % (
                         X0 + INNER_MARGIN_MM + cs * CELL_MM,
                         yc - STRIP_HEIGHT_MM / 2.0,
                         cn * CELL_MM, STRIP_HEIGHT_MM))

    # graduation marks: long (5-min) at each strip centre, short (1-min)
    # at the fifths; anchored at the rim, extending toward the codes
    for k in range(n):
        yc = sector_center(k)
        b.append('<rect x="%g" y="%g" width="%g" height="%g" fill="black"/>'
                 % (RIM_X - MARK_FRAC_LONG * TIC_ZONE_MM,
                    yc - MARK_W_MM / 2.0,
                    MARK_FRAC_LONG * TIC_ZONE_MM, MARK_W_MM))
        for d in (-2, -1, 1, 2):
            ys = yc + d * SECTOR_MM / 5.0
            b.append('<rect x="%g" y="%g" width="%g" height="%g" '
                     'fill="black"/>' % (
                         RIM_X - MARK_FRAC_SHORT * TIC_ZONE_MM,
                         ys - MARK_W_MM / 2.0,
                         MARK_FRAC_SHORT * TIC_ZONE_MM, MARK_W_MM))

    # pointer lines P1..P10: five sub-sector phases from strip i's
    # centre, each offset a quarter 1-min step (0.37 mm) off the mark
    # heights (multiples of SECTOR_MM/5) so no pointer ever coincides
    # with a tic -- the pointer ends at the rim, clear of the marks.
    expected = []
    for i, code in enumerate(codes):
        d = (i % 5) * SECTOR_MM / 5.0 + SECTOR_MM / 20.0
        hp = sector_center(i) + d
        b.append('<rect x="%g" y="%g" width="%g" height="%g" fill="black"/>'
                 % (RIM_X, hp - POINTER_W_MM / 2.0,
                    POINTER_ZONE_MM, POINTER_W_MM))
        b.append('<text x="%g" y="%g" font-size="1.2" font-family="Helvetica,'
                 ' Arial, sans-serif" text-anchor="start" fill="#999999">'
                 'P%d</text>' % (RIM_X + POINTER_ZONE_MM + 0.3,
                                 hp + 0.4, i + 1))
        # expected decode = strip whose centre is nearest the pointer
        # (the quarter-step offset also keeps every pointer clear of
        # the exact mid-point tie between two adjacent strips)
        j = min(range(n), key=lambda k: (abs(sector_center(k) - hp), k))
        expected.append((i + 1, hp, j, codes[j]))

    # slide direction arrow (left of the band, outside the strips)
    ax = X0 - 8
    b.append('<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="black" '
             'stroke-width="0.4"/>' % (ax, BAND_Y0 + 5, ax,
                                       BAND_Y0 + band_h - 5))
    b.append('<polygon points="%g,%g %g,%g %g,%g" fill="black"/>' % (
        ax - 1.2, BAND_Y0 + band_h - 8, ax + 1.2, BAND_Y0 + band_h - 8,
        ax, BAND_Y0 + band_h - 4))
    b.append('<text x="%g" y="%g" font-size="2.2" font-family="Helvetica, '
             'Arial, sans-serif" text-anchor="middle" fill="black" '
             'transform="rotate(-90 %g %g)">slide</text>' % (
                 ax - 2.5, BAND_Y0 + band_h / 2, ax - 2.5,
                 BAND_Y0 + band_h / 2))

    # scale check bar: 10 pitches = 74 mm
    bar_y = BAND_Y0 + band_h + 12
    b.append('<rect x="%g" y="%g" width="%g" height="0.6" fill="black"/>'
             % (X0, bar_y, 10 * SECTOR_MM))
    for i in range(11):
        b.append('<rect x="%g" y="%g" width="0.3" height="2" fill="black"/>'
                 % (X0 + i * SECTOR_MM, bar_y - 0.7))
    b.append('<text x="%g" y="%g" font-size="2.5" font-family="Helvetica, '
             'Arial, sans-serif" fill="black">%.0f mm = 10 pitches - '
             'verify print scale (100 %%).</text>' % (
                 X0, bar_y + 6, 10 * SECTOR_MM))

    # expected-decode table: P -> (nearest strip, expected code)
    ty = bar_y + 16
    b.append('<text x="%g" y="%g" font-size="2.5" font-family="Helvetica, '
             'Arial, sans-serif" fill="black">Expected /raw reading when '
             'pointer Pi sits at the camera mid-height:</text>' % (X0, ty))
    for col in range(2):
        for row in range(5):
            idx = col * 5 + row
            if idx >= len(expected):
                break
            p, _, j, code = expected[idx]
            b.append('<text x="%g" y="%g" font-size="2.5" '
                     'font-family="Helvetica, Arial, sans-serif" '
                     'fill="black">P%d -&gt; strip S%d, CODE=%d '
                     '(VALUE=%.5f)</text>' % (
                         X0 + col * 70, ty + 5 + row * 5, p, j + 1, code,
                         code * 5.0 / 60.0))
    b.append('<text x="%g" y="%g" font-size="2.2" font-family="Helvetica, '
             'Arial, sans-serif" fill="#555555">decoder returns the strip '
             'nearest mid-height; pointer lines and marks are 0.2/0.3 mm '
             'thin and must never be decoded.</text>' % (X0, ty + 38))
    return b, expected


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--codes', nargs='+', type=int, default=DEFAULT_CODES,
                    help='one code per strip (default: 10 varied codes)')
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
    print('expected readings (pointer -> nearest strip / code):')
    for (p, hp, j, code) in expected:
        print('  P%-2d at y=%6.2f mm -> strip S%02d  CODE=%3d  VALUE=%.5f'
              % (p, hp, j + 1, code, code * 5.0 / 60.0))


if __name__ == '__main__':
    main()
