#!/usr/bin/env python3
"""Generate a printable calibration target (SVG, A4 portrait).

A print-and-shoot test scene in the REAL instrument geometry (same mm
constants as make_test_image.py / the strip sheets): 10 well-separated
fields on the page, EACH MEANT TO BE SHOT INDIVIDUALLY. Every field is
a drawn rectangle representing the full camera FOV (default
26.21 x 13.5 mm, see --fov-w/--fov-h): position the paper under the
camera so the printed frame coincides with the camera view.

Inside each field the scene is simulated exactly as the camera sees
it:

- a drawn VERTICAL SEPARATOR (VSEP) between the mobile part (codes +
  graduations) and the fixed part (pointer only);
- the fixed pointer line at the frame's MID-HEIGHT (the pointer is
  fixed, roughly at half FOV height - a given), running from the right
  frame border all the way LEFT to VSEP;
- code strips as horizontal bands at the exact 7.4 mm pitch, cells
  along X, the code zone starting at the frame's left edge (the aim
  position: strip left edge at/near the FOV left edge);
- the 1-min/5-min graduation marks in their band left of VSEP,
  anchored at VSEP and extending toward the codes: long (5-min)
  ticks ~0.66 x D (always > D/2) at each strip's height, short
  (1-min) ticks ~D/3 at the fifths between;
- the 4:3 frame spans ~2.7 pitches, so POTENTIALLY 2-3 CODES ARE
  VISIBLE: each field places the nearest strip at a different sweep
  phase (odd multiples of a quarter 1-min step, 0.37 mm, off the mark
  heights) around the pointer, with the neighbouring strips (codes
  +/-1) drawn where they enter the frame - everything is clipped to
  the FOV frame, so partial strips at the frame edge look exactly like
  the real view.

The expected /raw (or /pos) reading for each field is the strip
NEAREST the pointer (mid-height) - its code; a neighbouring code may
also be in view and must NOT be returned. Captions and labels stay
outside the frames so they never interfere with the simulated scene.

  python3 make_test_target_svg.py                    # default 10 fields
  python3 make_test_target_svg.py --codes 5 100 200  # custom selection
  python3 make_test_target_svg.py --fov-w 18 --fov-h 13.5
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
# Graduation tick lengths as fractions of D (the 5-min spacing /
# code pitch): long (5-min) ticks > D/2, short (1-min) ticks ~D/3,
# all anchored at the VSEP line, extending toward the codes.
MARK_FRAC_LONG_D = 0.66
MARK_FRAC_SHORT_D = 1.0 / 3.0
VSEP_W_MM = 0.3           # VSEP: vertical separator line thickness
MARK_W_MM = 0.3           # graduation mark thickness
POINTER_W_MM = 0.2        # pointer line thickness (decoder must reject it)

GROUP_CELLS = 27
PAGE_W, PAGE_H = 210.0, 297.0

CODE_ZONE_MM = INNER_MARGIN_MM + GROUP_CELLS * CELL_MM + 0.486  # 16.13
RIM_MM = CODE_ZONE_MM + GAP_TO_TICS_MM + TIC_ZONE_MM            # from strip left
TOTAL_W_MM = RIM_MM + POINTER_ZONE_MM                           # 26.21

DEFAULT_FOV_W = TOTAL_W_MM    # radial FOV: full anatomy incl. pointer zone
DEFAULT_FOV_H = TOTAL_W_MM * 3.0 / 4.0   # 19.66 mm: 4:3 like the 800x600 frame

# 10 varied codes: marker-only, sparse, dense, alternating, extremes
DEFAULT_CODES = [0, 43, 85, 127, 150, 170, 200, 213, 255, 287]

# Sweep phase of the nearest strip around the pointer (= frame
# mid-height), one per field: odd multiples of a quarter 1-min step
# (0.37 mm) - never on a graduation mark (multiples of 1.48 mm) and
# never exactly between two strips. |phase| >= 1.85 puts two full
# strips inside the 13.5 mm FOV; smaller phases give one full strip
# with the neighbours cut by the frame edge.
POINTER_OFFSETS = [-3.33, -2.59, -1.85, -1.11, -0.37,
                   0.37, 1.11, 1.85, 2.59, 3.33]

# Field grid: 2 columns x 5 rows; frames and captions well separated.
# Row pitch 31 mm leaves room for the 2-line captions between rows;
# wide column spacing (page is 210 mm, frames 26.2 mm) leaves room for
# the 2-line captions to hold coarse VALUE + fine FINE values.
COL_X0 = [40.0, 135.0]    # FOV frame left edge per column
ROW_TY = [40.0, 71.0, 102.0, 133.0, 164.0]   # FOV frame top edge per row


def clip(x, y, w, h, fx0, fy0, fx1, fy1):
    """Clip an axis-aligned rect to the FOV frame; None if empty."""
    x0, y0 = max(x, fx0), max(y, fy0)
    x1, y1 = min(x + w, fx1), min(y + h, fy1)
    if x1 <= x0 or y1 <= y0:
        return None
    return (x0, y0, x1 - x0, y1 - y0)


def expected_value(code, wrap, delta_sectors=0.0):
    """Expected /pos VALUE: coarse (delta 0 = whole strips) or fine
    (delta = pointer offset from the strip centre, in sectors).
    HA (wrap 288): hours, wrapped to 0..24; DEC (wrap 360): degrees."""
    if wrap == 360:
        return -90.0 + (code + delta_sectors) * 0.5
    v = (code + delta_sectors) * 5.0 / 60.0
    if v < 0:
        v += 24.0
    return v


def fmt_hm(v):
    """Hours (HA) or degrees (DEC) -> 'HH:MM.xxxx' (human-readable).
    Note: /pos itself still answers decimal VALUE=; this formatting is
    for the printed labels only."""
    sign = '-' if v < 0 else ''
    a = -v if v < 0 else v
    units = int(a)
    mins = (a - units) * 60.0
    if mins >= 59.99995:          # rounding must not give MM=60
        units += 1
        mins = 0.0
    return '%s%02d:%07.4f' % (sign, units, mins)   # MM.xxxx = 7 chars


def rect(b, x, y, w, h, fx0, fy0, fx1, fy1, fill='black'):
    c = clip(x, y, w, h, fx0, fy0, fx1, fy1)
    if c:
        b.append('<rect x="%g" y="%g" width="%g" height="%g" fill="%s"/>'
                 % (c + (fill,)))


def build(args):
    codes = args.codes
    n = len(codes)
    fw, fh = args.fov_w, args.fov_h
    b = []                       # svg body
    expected = []
    max_off = 0.0

    # title: 2 lines so it stays well inside the page width
    b.append('<text x="%g" y="22" font-size="3.5" font-family="Helvetica, '
             'Arial, sans-serif" text-anchor="middle" fill="black">'
             'ESP32-CAM calibration target: %d fields, cell %.4f mm, '
             'pitch %.1f mm, FOV %.1f x %.1f mm'
             '</text>' % (PAGE_W / 2, n, CELL_MM, SECTOR_MM, fw, fh))
    b.append('<text x="%g" y="26.5" font-size="3.0" font-family="Helvetica, '
             'Arial, sans-serif" text-anchor="middle" fill="#555555">'
             'print at 100 %%, align each frame with the camera view, '
             'shoot one field at a time</text>' % (PAGE_W / 2,))

    for i, code in enumerate(codes):
        fx0 = COL_X0[i % 2]
        fy0 = ROW_TY[(i // 2) % 5]
        fx1, fy1 = fx0 + fw, fy0 + fh
        cy = fy0 + fh / 2.0      # pointer height: fixed at frame mid-height
        d = POINTER_OFFSETS[i % len(POINTER_OFFSETS)] + (i // 10) * 0.74
        max_off = max(max_off, abs(d))

        # FOV frame (positioning aid; drawn OUTSIDE-fill so it never
        # adds ink inside the scene)
        b.append('<rect x="%g" y="%g" width="%g" height="%g" fill="none" '
                 'stroke="black" stroke-width="0.25"/>' % (fx0, fy0, fw, fh))
        # field id above the frame, outside
        b.append('<text x="%g" y="%g" font-size="2.5" font-family="Helvetica,'
                 ' Arial, sans-serif" fill="black">F%d</text>'
                 % (fx0, fy0 - 1.2, i + 1))

        neighbours = []
        for k in (-1, 0, 1):
            yc = cy + d + k * SECTOR_MM      # strip centre = its long mark
            code_k = (code + k) % args.wrap
            if k != 0:
                neighbours.append((code_k, yc))

            # code strip: GROUP_CELLS cells side by side along X, the
            # code zone starting at the frame's left edge
            zx0 = fx0 + INNER_MARGIN_MM
            for (cs, cn) in pattern_runs(code_k):
                rect(b, zx0 + cs * CELL_MM, yc - STRIP_HEIGHT_MM / 2.0,
                     cn * CELL_MM, STRIP_HEIGHT_MM, fx0, fy0, fx1, fy1)

            # graduation marks: long (5-min) at the strip centre, short
            # (1-min) at the fifths; anchored at VSEP, extending toward
            # the codes; lengths calibrated against D (the sector)
            rim_x = fx0 + RIM_MM
            rect(b, rim_x - MARK_FRAC_LONG_D * SECTOR_MM,
                 yc - MARK_W_MM / 2.0,
                 MARK_FRAC_LONG_D * SECTOR_MM, MARK_W_MM,
                 fx0, fy0, fx1, fy1)
            for s in (-2, -1, 1, 2):
                ys = yc + s * SECTOR_MM / 5.0
                rect(b, rim_x - MARK_FRAC_SHORT_D * SECTOR_MM,
                     ys - MARK_W_MM / 2.0,
                     MARK_FRAC_SHORT_D * SECTOR_MM, MARK_W_MM,
                     fx0, fy0, fx1, fy1)

        # code numbers just LEFT of the FOV frame (outside the scene,
        # so they never enter the camera view), one per strip visible
        # in the frame, vertically aligned with the strip's centre
        for k in (-1, 0, 1):
            ycl = cy + d + k * SECTOR_MM
            if (ycl - STRIP_HEIGHT_MM / 2.0 < fy1 and
                    ycl + STRIP_HEIGHT_MM / 2.0 > fy0):
                b.append('<text x="%g" y="%g" font-size="2.0" '
                         'font-family="Helvetica, Arial, sans-serif" '
                         'text-anchor="end" fill="#555555">%d</text>'
                         % (fx0 - 1.0, ycl + 0.7, (code + k) % args.wrap))

        # VSEP: vertical separator between the mobile part (codes +
        # graduations) and the fixed part (pointer only, to the right)
        rim_x = fx0 + RIM_MM
        rect(b, rim_x, fy0, VSEP_W_MM, fh, fx0, fy0, fx1, fy1)

        # fixed pointer line at the frame's mid-height: from VSEP all
        # the way to the right frame border
        rect(b, rim_x, cy - POINTER_W_MM / 2.0, fx1 - rim_x,
             POINTER_W_MM, fx0, fy0, fx1, fy1)

        # expected reading = the strip nearest the pointer (the k=0
        # strip); mention the neighbour code(s) also in view
        nbrs = sorted(set(str(c) for (c, yc) in neighbours
                          if yc - STRIP_HEIGHT_MM / 2.0 < fy1
                          and yc + STRIP_HEIGHT_MM / 2.0 > fy0))
        nbr_txt = ('; codes %s in view' % '/'.join(nbrs)) if nbrs else ''
        # caption: 2 lines so adjacent-column captions never overlap;
        # line 1 = coarse VALUE (whole strip) + FINE (code + pointer,
        # what /pos should return with FINE=1), line 2 = the details.
        # Fine delta sign: the strip for `code` sits at cy + d (d > 0 =
        # BELOW the pointer, y grows downward) and codes advance
        # downward (+1 per sector, the k=+1 neighbour), so the pointer
        # offset from that strip's centre is -d/SECTOR_MM -- matching
        # the decoder's delta = dir * (ptrY - stripY) / sectorPx.
        cap_y = fy1 + 5.0
        fine = expected_value(code, args.wrap, -d / SECTOR_MM)
        b.append('<text x="%g" y="%g" font-size="2.3" font-family="Helvetica,'
                 ' Arial, sans-serif" fill="black">'
                 'F%d: expect CODE=%d  VALUE=%s  FINE=%s'
                 '</text>' % (fx0, cap_y, i + 1, code,
                              fmt_hm(expected_value(code, args.wrap)),
                              fmt_hm(fine)))
        b.append('<text x="%g" y="%g" font-size="2.3" font-family="Helvetica,'
                 ' Arial, sans-serif" fill="#555555">'
                 '(pointer %+.2f mm%s)'
                 '</text>' % (fx0, cap_y + 3.5, d, nbr_txt))
        expected.append((i + 1, d, code, nbrs))

    # scale check bar: 10 pitches = 74 mm
    bar_y = ROW_TY[-1] + fh + 14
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
             'Arial, sans-serif" fill="#555555">align the printed frame '
             'with the camera view (code zone at the frame\'s left edge, '
             'pointer at mid-height); the decoder must return the code of '
             'the strip nearest mid-height, never a neighbouring strip, '
             'pointer or marks.</text>' % (COL_X0[0], bar_y + 12))
    return b, expected


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--codes', nargs='+', type=int, default=DEFAULT_CODES,
                    help='one code per field (default: 10 varied codes)')
    ap.add_argument('--fov-w', type=float, default=DEFAULT_FOV_W,
                    help='radial FOV width in mm (default: full anatomy '
                    '%.2f)' % DEFAULT_FOV_W)
    ap.add_argument('--fov-h', type=float, default=DEFAULT_FOV_H,
                    help='tangential FOV height in mm (default: %.2f = '
                    '4:3 of --fov-w, matching the 800x600 frame)'
                    % DEFAULT_FOV_H)
    ap.add_argument('--wrap', type=int, default=288,
                    help='codes per turn for neighbour codes (288 HA, '
                    '360 DEC)')
    ap.add_argument('--out', default=None)
    args = ap.parse_args()
    if not (2 <= len(args.codes) <= 24):
        raise SystemExit('need 2..24 codes')
    if any(c < 0 or c >= args.wrap for c in args.codes):
        raise SystemExit('codes must be 0..wrap-1')
    if not (10.0 <= args.fov_w <= 60.0 and 8.0 <= args.fov_h <= 40.0):
        raise SystemExit('FOV out of printable range')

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
    print('expected readings (FOV %.1f x %.1f mm, pointer at mid-height):'
          % (args.fov_w, args.fov_h))
    for (fi, d, code, nbrs) in expected:
        print('  F%-2d pointer %+.2f mm from nearest strip centre -> '
              'CODE=%3d  VALUE=%s  FINE=%s%s'
              % (fi, d, code, fmt_hm(expected_value(code, args.wrap)),
                 fmt_hm(expected_value(code, args.wrap, -d / SECTOR_MM)),
                 ('  (also in view: %s)' % '/'.join(nbrs)) if nbrs else ''))


if __name__ == '__main__':
    main()
