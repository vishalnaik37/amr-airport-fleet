#!/usr/bin/env python3
"""Prepare a SLAM map of the airport for fleet navigation.

  ros2 run amr_navigation prepare_map.py --map maps/airport_raw.yaml --out maps/airport.yaml --spawn 57 57.5 1.5708

1. Align: SLAM puts the map frame where the mapping robot started, facing the way it faced. --spawn X Y YAW is that
   robot's Isaac Sim spawn pose (robots.yaml): the map is rotated by YAW and shifted by (X, Y), so map coordinates
   become Isaac Sim world coordinates (what robots.yaml and AMCL use). A multiple of 90 degrees rotates exactly.
2. Pad: SLAM only keeps cells its LiDAR hit. On open apron (nothing at LiDAR height within 40 m) that leaves robots
   standing outside the map, and Nav2 cannot plan from there. The map is grown to cover every spawn point and bay in
   robots.yaml (plus --margin metres) and any --bounds rectangle; new cells are "unknown" (Nav2 plans through
   unknown, live obstacles still come from the LiDAR) or, with --fill free, free.
3. Clean (--clean): SLAM leaves streaks and specks of unknown in open apron where its rays at long range miss cells,
   and the odd lone wall cell. Unknown gaps up to 2 cells wide in free space and unknown pockets of up to
   --clean-pocket m^2 bounded only by free cells become free; wall cells with only free cells around them become
   free. Unknown next to walls and wall cells next to unknown are kept: those may be real objects seen once.
4. Erase (--erase XMIN YMIN XMAX YMAX, repeatable): wall cells inside the world rectangle become free, before --clean.
   For walls SLAM saw that are not there for the robots, e.g. the airport forecourt slab's rim before the scene lowered
   it under the LiDAR plane (README: "Slab edges").
5. Free the lanes (--free-lanes NAV_GRAPH): unknown cells within --lane-width / 2 of any lane of the Open-RMF nav
   graph become free, before --clean. On open apron (Connect_East, the forecourt ends) the LiDAR hits nothing, so
   SLAM leaves the painted lanes unknown, and Nav2's NavFn planner can fail there; the lanes are where the robots
   drive and are clear in the scene. Wall cells are never changed, and live obstacles still come from the LiDAR.
"""
import argparse
import math
import os
import re

import yaml

UNKNOWN, FREE = 205, 254


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    m = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s', data)
    if not m or int(m.group(3)) != 255:
        raise SystemExit(f'{path}: expected an 8-bit binary PGM (P5) as written by map_saver')
    w, h = int(m.group(1)), int(m.group(2))
    return w, h, data[m.end():m.end() + w * h]


def rotate(w, h, px, res, ox, oy, yaw):
    """Rotate a map (PGM bytes, rows top = max y) by yaw about the map frame origin; nearest-cell resampling."""
    import numpy as np

    src = np.frombuffer(px, dtype=np.uint8).reshape(h, w)
    c, s = math.cos(yaw), math.sin(yaw)
    # snap to exact values (yaw given as e.g. 1.5708) so that quarter turns map cell centres onto cell centres
    c, s = (round(c) if abs(c - round(c)) < 1e-4 else c), (round(s) if abs(s - round(s)) < 1e-4 else s)
    corners = [(ox + dx, oy + dy) for dx in (0.0, w * res) for dy in (0.0, h * res)]
    rot = [(c * x - s * y, s * x + c * y) for x, y in corners]
    x0, y0 = min(p[0] for p in rot), min(p[1] for p in rot)
    nw = int(round((max(p[0] for p in rot) - x0) / res))
    nh = int(round((max(p[1] for p in rot) - y0) / res))
    cols, rows = np.meshgrid(np.arange(nw), np.arange(nh))
    X, Y = x0 + (cols + 0.5) * res, y0 + (nh - rows - 0.5) * res          # output cell centres (rotated frame)
    x, y = c * X + s * Y, -s * X + c * Y                                   # back into the SLAM frame
    sc = np.floor((x - ox) / res + 1e-6).astype(int)
    sr = h - 1 - np.floor((y - oy) / res + 1e-6).astype(int)
    inside = (sc >= 0) & (sc < w) & (sr >= 0) & (sr < h)
    out = np.full((nh, nw), UNKNOWN, dtype=np.uint8)
    out[inside] = src[sr[inside], sc[inside]]
    return nw, nh, out.tobytes(), x0, y0


def clean(rows, nw, nh, res, pocket_m2):
    """Fill SLAM's unknown streaks and pockets in free space and drop lone wall cells; returns rows and counts."""
    import numpy as np
    from scipy import ndimage

    g = np.frombuffer(b''.join(rows), dtype=np.uint8).reshape(nh, nw).copy()
    occ, free = g < 50, g > 250
    unk = ~occ & ~free
    k = np.ones((3, 3), bool)
    gaps = unk & ndimage.binary_closing(free, structure=k)              # unknown gaps <= 2 cells wide
    rest = unk & ~gaps
    lab, n = ndimage.label(rest)
    pockets = np.zeros_like(rest)
    if n:
        idx = np.arange(1, n + 1)
        size = ndimage.sum(rest, lab, idx)
        near_wall = ndimage.maximum(ndimage.binary_dilation(occ, structure=k), lab, idx)
        edge = np.zeros_like(rest)
        edge[0, :] = edge[-1, :] = edge[:, 0] = edge[:, -1] = True
        on_edge = ndimage.maximum(edge, lab, idx)
        keep = (size * res * res <= pocket_m2) & (near_wall == 0) & (on_edge == 0)
        pockets = np.isin(lab, idx[keep])
    lab, n = ndimage.label(occ, structure=k)
    single = np.isin(lab, np.nonzero(ndimage.sum(occ, lab, np.arange(1, n + 1)) == 1)[0] + 1) if n else occ & False
    ring = np.array([[1, 1, 1], [1, 0, 1], [1, 1, 1]])
    lone = single & (ndimage.convolve((g > 250).astype(np.uint8), ring, mode='constant') == 8)
    g[gaps | pockets | lone] = FREE
    return [g[r].tobytes() for r in range(nh)], int(gaps.sum()), int(pockets.sum()), int(lone.sum())


def erase(rows, nw, nh, res, org_x, org_y, rects):
    """Make the wall cells whose centres lie in any (xmin, ymin, xmax, ymax) world rectangle free."""
    import numpy as np
    g = np.frombuffer(b''.join(rows), dtype=np.uint8).reshape(nh, nw).copy()
    cols, rws = np.meshgrid(np.arange(nw), np.arange(nh))
    X, Y = org_x + (cols + 0.5) * res, org_y + (nh - rws - 0.5) * res
    inside = np.zeros_like(g, dtype=bool)
    for x0, y0, x1, y1 in rects:
        inside |= (X >= min(x0, x1)) & (X <= max(x0, x1)) & (Y >= min(y0, y1)) & (Y <= max(y0, y1))
    hit = inside & (g < 50)
    g[hit] = FREE
    return [g[r].tobytes() for r in range(nh)], int(hit.sum())


def free_lanes(rows, nw, nh, res, org_x, org_y, graph_file, width):
    """Make unknown cells within width / 2 of any nav graph lane free; returns rows and the count."""
    import numpy as np
    from PIL import Image, ImageDraw
    with open(graph_file, 'r', encoding='utf-8') as f:
        level = next(iter(yaml.safe_load(f)['levels'].values()))
    verts = level['vertices']
    img = Image.new('L', (nw, nh), 0)
    d = ImageDraw.Draw(img)
    px = lambda v: ((v[0] - org_x) / res, nh - (v[1] - org_y) / res)
    w = max(1, int(round(width / res)))
    for a, b, *_ in level['lanes']:
        d.line([px(verts[a]), px(verts[b])], fill=255, width=w)
        for v in (verts[a], verts[b]):                     # round the joints
            x, y = px(v)
            d.ellipse([x - w / 2, y - w / 2, x + w / 2, y + w / 2], fill=255)
    g = np.frombuffer(b''.join(rows), dtype=np.uint8).reshape(nh, nw).copy()
    hit = (np.asarray(img) > 0) & (g >= 50) & (g <= 250)
    g[hit] = FREE
    return [g[r].tobytes() for r in range(nh)], int(hit.sum())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True, help='map YAML from map_saver_cli')
    ap.add_argument('--out', required=True, help='output map YAML (its .pgm is written next to it)')
    ap.add_argument('--spawn', nargs='+', type=float, metavar='X Y [YAW]', default=None,
                    help='Isaac Sim spawn pose of the robot that made the map: X Y and, if it did not face +x, YAW in '
                         'radians (omit --spawn if the map is already aligned)')
    ap.add_argument('--robots', default=None, help='robots.yaml whose spawn points and bays the map must cover')
    ap.add_argument('--margin', type=float, default=20.0, help='metres of map kept around every spawn point and bay')
    ap.add_argument('--bounds', nargs=4, type=float, metavar=('XMIN', 'YMIN', 'XMAX', 'YMAX'), default=None,
                    help='world rectangle the map must cover as well')
    ap.add_argument('--fill', choices=['unknown', 'free'], default='unknown', help='value of the added cells')
    ap.add_argument('--resolution', type=float, default=None,
                    help='downsample to this cell size (an integer multiple of the input), e.g. 0.1: a whole-airport '
                         'map at 0.05 m is ~11 M cells per costmap; a cell becomes occupied if any sub-cell is')
    ap.add_argument('--clean', action='store_true',
                    help='fill unknown streaks and pockets in free space and drop lone wall cells (step 3 above)')
    ap.add_argument('--clean-pocket', type=float, default=1.0, metavar='M2',
                    help='largest unknown pocket bounded by free cells that --clean fills (m^2)')
    ap.add_argument('--erase', nargs=4, type=float, action='append', default=[],
                    metavar=('XMIN', 'YMIN', 'XMAX', 'YMAX'),
                    help='world rectangle whose wall cells become free (step 4 above); repeat for more')
    ap.add_argument('--free-lanes', default=None, metavar='NAV_GRAPH',
                    help='Open-RMF nav graph whose lanes are made free where the map is unknown (step 5 above)')
    ap.add_argument('--lane-width', type=float, default=3.0, help='width of the freed band along each lane (m)')
    a = ap.parse_args()
    if a.spawn is not None and len(a.spawn) not in (2, 3):
        ap.error('--spawn takes X Y or X Y YAW')

    with open(a.map, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    if len(meta['origin']) > 2 and abs(meta['origin'][2]) > 1e-9:
        raise SystemExit('maps with a rotated origin are not supported')
    img = meta['image'] if os.path.isabs(meta['image']) else os.path.join(os.path.dirname(os.path.abspath(a.map)), meta['image'])
    w, h, px = read_pgm(img)
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    if a.spawn and len(a.spawn) == 3 and abs(math.remainder(a.spawn[2], 2 * math.pi)) > 1e-6:
        w, h, px, ox, oy = rotate(w, h, px, res, ox, oy, a.spawn[2])
    if a.spawn:
        ox, oy = ox + a.spawn[0], oy + a.spawn[1]

    # world rectangle to cover
    xmin, ymin, xmax, ymax = ox, oy, ox + w * res, oy + h * res
    points = []
    if a.robots:
        with open(a.robots, 'r', encoding='utf-8') as f:
            for r in yaml.safe_load(f)['robots']:
                for s in (r.get('spawn', {}), r.get('bay')):     # where it starts and where it parks
                    if s:
                        points.append((float(s.get('x', 0.0)), float(s.get('y', 0.0))))
    if a.spawn:
        points.append(tuple(a.spawn[:2]))
    for x, y in points:
        xmin, ymin = min(xmin, x - a.margin), min(ymin, y - a.margin)
        xmax, ymax = max(xmax, x + a.margin), max(ymax, y + a.margin)
    if a.bounds:
        xmin, ymin = min(xmin, a.bounds[0]), min(ymin, a.bounds[1])
        xmax, ymax = max(xmax, a.bounds[2]), max(ymax, a.bounds[3])

    # whole-cell padding on each side, keeping the original cells on the same grid
    left, bottom = math.ceil((ox - xmin) / res - 1e-9), math.ceil((oy - ymin) / res - 1e-9)
    right = math.ceil((xmax - (ox + w * res)) / res - 1e-9)
    top = math.ceil((ymax - (oy + h * res)) / res - 1e-9)
    left, bottom, right, top = (max(0, v) for v in (left, bottom, right, top))
    nw, nh = w + left + right, h + top + bottom
    fill = bytes([FREE if a.fill == 'free' else UNKNOWN])
    rows = [fill * nw] * top
    rows += [fill * left + px[r * w:(r + 1) * w] + fill * right for r in range(h)]   # PGM rows run top (max y) down
    rows += [fill * nw] * bottom
    org_x, org_y = ox - left * res, oy - bottom * res

    if a.resolution and a.resolution > res + 1e-9:
        k = round(a.resolution / res)
        if abs(k * res - a.resolution) > 1e-6:
            raise SystemExit(f'--resolution {a.resolution} must be an integer multiple of the map resolution {res}')
        # pad to whole blocks at the top/right (unknown/fill), keeping the bottom-left origin fixed
        extra_w, extra_h = (-nw) % k, (-nh) % k
        rows = [r + fill * extra_w for r in rows]
        rows = [fill * (nw + extra_w)] * extra_h + rows
        nw, nh = nw + extra_w, nh + extra_h
        out_rows = []
        for br in range(0, nh, k):
            block = rows[br:br + k]
            line = bytearray()
            for bc in range(0, nw, k):
                cells = b''.join(r[bc:bc + k] for r in block)
                line.append(0 if min(cells) < 50 else (FREE if max(cells) > 250 else UNKNOWN))
            out_rows.append(bytes(line))
        rows, nw, nh, res = out_rows, nw // k, nh // k, k * res
        meta['resolution'] = res

    erased = ''
    if a.erase:
        rows, n = erase(rows, nw, nh, res, org_x, org_y, a.erase)
        erased = f'; erased {n} wall cells in {len(a.erase)} rectangles'

    if a.free_lanes:
        rows, n = free_lanes(rows, nw, nh, res, org_x, org_y, a.free_lanes, a.lane_width)
        erased += f'; {n} unknown cells along the lanes made free ({n * res * res:.0f} m^2)'

    cleaned = ''
    if a.clean:
        rows, gaps, pockets, lone = clean(rows, nw, nh, res, a.clean_pocket)
        cleaned = (f'; cleaned: {gaps} gap and {pockets} pocket cells of unknown made free '
                   f'({(gaps + pockets) * res * res:.0f} m^2), {lone} lone wall cells removed')

    out_yaml = os.path.abspath(a.out)
    out_pgm = os.path.splitext(out_yaml)[0] + '.pgm'
    with open(out_pgm, 'wb') as f:
        f.write(b'P5\n# prepared by amr_navigation prepare_map.py\n%d %d\n255\n' % (nw, nh))
        f.write(b''.join(rows))
    meta['image'] = os.path.basename(out_pgm)
    meta['origin'] = [round(org_x, 4), round(org_y, 4), 0.0]
    with open(out_yaml, 'w', encoding='utf-8') as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    print(f'{out_yaml}: {nw} x {nh} cells at {res} m = {nw * res:.1f} x {nh * res:.1f} m, '
          f'world x {meta["origin"][0]:.2f}..{meta["origin"][0] + nw * res:.2f}, '
          f'y {meta["origin"][1]:.2f}..{meta["origin"][1] + nh * res:.2f} (added cells: {a.fill}){erased}{cleaned}')


if __name__ == '__main__':
    main()
