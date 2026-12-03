#!/usr/bin/env python3
"""Prepare a SLAM map of the airport for fleet navigation.

  ros2 run amr_navigation prepare_map.py --map maps/airport_raw.yaml --out maps/airport.yaml --spawn 70.95 4.79

1. Align: SLAM puts the map frame where the mapping robot started. --spawn adds that robot's Isaac Sim spawn
   position to the origin, so map coordinates become Isaac Sim world coordinates (what robots.yaml and AMCL use).
2. Pad: SLAM only keeps cells its LiDAR hit. On open apron (nothing at LiDAR height within 40 m) that leaves robots
   standing outside the map, and Nav2 cannot plan from there. The map is grown to cover every spawn point in
   robots.yaml (plus --margin metres) and any --bounds rectangle; new cells are "unknown" (Nav2 plans through
   unknown, live obstacles still come from the LiDAR) or, with --fill free, free.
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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True, help='map YAML from map_saver_cli')
    ap.add_argument('--out', required=True, help='output map YAML (its .pgm is written next to it)')
    ap.add_argument('--spawn', nargs=2, type=float, metavar=('X', 'Y'), default=None,
                    help='Isaac Sim spawn position of the robot that made the map (omit if already aligned)')
    ap.add_argument('--robots', default=None, help='robots.yaml whose spawn points the map must cover')
    ap.add_argument('--margin', type=float, default=20.0, help='metres of map kept around every spawn point')
    ap.add_argument('--bounds', nargs=4, type=float, metavar=('XMIN', 'YMIN', 'XMAX', 'YMAX'), default=None,
                    help='world rectangle the map must cover as well')
    ap.add_argument('--fill', choices=['unknown', 'free'], default='unknown', help='value of the added cells')
    ap.add_argument('--resolution', type=float, default=None,
                    help='downsample to this cell size (an integer multiple of the input), e.g. 0.1: a whole-airport '
                         'map at 0.05 m is ~11 M cells per costmap; a cell becomes occupied if any sub-cell is')
    a = ap.parse_args()

    with open(a.map, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    if len(meta['origin']) > 2 and abs(meta['origin'][2]) > 1e-9:
        raise SystemExit('maps with a rotated origin are not supported')
    img = meta['image'] if os.path.isabs(meta['image']) else os.path.join(os.path.dirname(os.path.abspath(a.map)), meta['image'])
    w, h, px = read_pgm(img)
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    if a.spawn:
        ox, oy = ox + a.spawn[0], oy + a.spawn[1]

    # world rectangle to cover
    xmin, ymin, xmax, ymax = ox, oy, ox + w * res, oy + h * res
    points = []
    if a.robots:
        with open(a.robots, 'r', encoding='utf-8') as f:
            for r in yaml.safe_load(f)['robots']:
                s = r.get('spawn', {})
                points.append((float(s.get('x', 0.0)), float(s.get('y', 0.0))))
    if a.spawn:
        points.append(tuple(a.spawn))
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
          f'y {meta["origin"][1]:.2f}..{meta["origin"][1] + nh * res:.2f} (added cells: {a.fill})')


if __name__ == '__main__':
    main()
