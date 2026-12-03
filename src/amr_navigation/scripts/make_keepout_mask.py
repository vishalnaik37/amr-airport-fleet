#!/usr/bin/env python3
"""Draw config/keepout_zones.yaml into a Nav2 keep-out filter mask that lines up with the airport map.

  ros2 run amr_navigation make_keepout_mask.py --map maps/airport.yaml --zones config/keepout_zones.yaml \
    --out maps/keepout_mask.yaml

The mask has the map's size, resolution and origin; cells inside a zone (grown by the zones file's `margin`) are
occupied (black) and Nav2's KeepoutFilter treats them as lethal. navigation.launch.py loads the mask when the file
exists.
"""
import argparse
import os
import re

import yaml

FREE, KEEPOUT = 254, 0


def read_pgm_size(path):
    with open(path, 'rb') as f:
        head = f.read(256)
    m = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s', head)
    if not m:
        raise SystemExit(f'{path}: expected a binary PGM (P5)')
    return int(m.group(1)), int(m.group(2))


def zone_polygon(z, margin):
    if 'points' in z:
        pts = [(float(x), float(y)) for x, y in z['points']]
        if margin:   # grow around the centroid; exact for rectangles, approximate for other shapes
            cx, cy = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
            pts = [(x + margin * ((x > cx) - (x < cx)), y + margin * ((y > cy) - (y < cy))) for x, y in pts]
        return pts
    x0, y0, x1, y1 = (float(z[k]) for k in ('xmin', 'ymin', 'xmax', 'ymax'))
    return [(x0 - margin, y0 - margin), (x1 + margin, y0 - margin), (x1 + margin, y1 + margin), (x0 - margin, y1 + margin)]


def inside(x, y, poly):
    hit, j = False, len(poly) - 1
    for i, (xi, yi) in enumerate(poly):
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            hit = not hit
        j = i
    return hit


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True, help='aligned airport map YAML (the one Nav2 uses)')
    ap.add_argument('--zones', required=True, help='keepout_zones.yaml')
    ap.add_argument('--out', required=True, help='output mask YAML (its .pgm is written next to it)')
    a = ap.parse_args()

    with open(a.map, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    img = meta['image'] if os.path.isabs(meta['image']) else os.path.join(os.path.dirname(os.path.abspath(a.map)), meta['image'])
    w, h = read_pgm_size(img)
    res, (ox, oy) = float(meta['resolution']), (float(meta['origin'][0]), float(meta['origin'][1]))
    with open(a.zones, 'r', encoding='utf-8') as f:
        zcfg = yaml.safe_load(f)
    margin = float(zcfg.get('margin', 0.0))

    grid = bytearray([FREE]) * (w * h)
    for z in zcfg.get('zones', []):
        poly = zone_polygon(z, margin)
        xs, ys = [p[0] for p in poly], [p[1] for p in poly]
        c0, c1 = max(0, int((min(xs) - ox) / res)), min(w - 1, int((max(xs) - ox) / res))
        r0, r1 = max(0, int((min(ys) - oy) / res)), min(h - 1, int((max(ys) - oy) / res))
        if c0 > c1 or r0 > r1:
            print(f"warning: zone {z.get('name', '?')} lies outside the map "
                  f"(map x {ox:.1f}..{ox + w * res:.1f}, y {oy:.1f}..{oy + h * res:.1f}); grow the map with "
                  f"prepare_map.py --bounds so it covers the stands")
            continue
        cells = 0
        for r in range(r0, r1 + 1):              # r counts up from the bottom (map y)
            y = oy + (r + 0.5) * res
            row = (h - 1 - r) * w                # PGM rows run from the top
            for c in range(c0, c1 + 1):
                if inside(ox + (c + 0.5) * res, y, poly):
                    grid[row + c] = KEEPOUT
                    cells += 1
        print(f"zone {z.get('name', '?')}: {cells} cells ({cells * res * res:.0f} m2)")

    out_yaml = os.path.abspath(a.out)
    out_pgm = os.path.splitext(out_yaml)[0] + '.pgm'
    with open(out_pgm, 'wb') as f:
        f.write(b'P5\n# keep-out mask from amr_navigation make_keepout_mask.py\n%d %d\n255\n' % (w, h))
        f.write(bytes(grid))
    with open(out_yaml, 'w', encoding='utf-8') as f:
        yaml.safe_dump({'image': os.path.basename(out_pgm), 'mode': 'trinary', 'resolution': res,
                        'origin': [ox, oy, 0.0], 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196},
                       f, sort_keys=False)
    print(f'{out_yaml}: {w} x {h} mask aligned with {os.path.basename(a.map)}')


if __name__ == '__main__':
    main()
