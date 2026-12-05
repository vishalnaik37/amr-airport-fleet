#!/usr/bin/env python3
"""Check a SLAM map against the scene-built map of the airport (both in Isaac Sim world coordinates).

  python3 tools/compare_maps.py --map src/amr_navigation/maps/airport.yaml \
      --truth src/amr_navigation/maps/airport_v5.yaml --overlay docs/results/slam/airport_vs_scene.png

--truth is made by tools/make_map_from_scene.py straight from the USD geometry, so it is the layout the robots really
drive in. For the SLAM map (after prepare_map.py) it reports:
  precision  how far each SLAM wall cell is from the nearest scene wall (median, % within 0.1/0.2/0.3/0.5 m): walls
             SLAM drew where the airport has none, or drawn in the wrong place
  recall     of the scene walls next to space the robot saw (a SLAM free cell within 0.3 m), the share SLAM drew,
             within 0.3 m. Objects that do not reach down to the LiDAR plane (z 0.163 m) are in the scene map
             (z 0.17..1.2 m) but invisible to the LiDAR, so recall is a lower bound
  offset     the shift (dx, dy, dyaw) that best lines the SLAM walls up with the scene walls: the map's alignment error
and draws an overlay: scene walls black, SLAM walls red, space SLAM saw as free white, the rest grey.
"""
import argparse
import math
import os
import re

import numpy as np
import yaml
from scipy import ndimage


def load(path):
    """(grid uint8 rows top = max y, resolution, origin x, origin y)."""
    with open(path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    img = meta['image'] if os.path.isabs(meta['image']) else os.path.join(os.path.dirname(os.path.abspath(path)),
                                                                          meta['image'])
    with open(img, 'rb') as f:
        data = f.read()
    m = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s', data)
    w, h = int(m.group(1)), int(m.group(2))
    grid = np.frombuffer(data[m.end():m.end() + w * h], dtype=np.uint8).reshape(h, w)
    if meta.get('negate', 0):
        grid = 255 - grid
    return grid, float(meta['resolution']), float(meta['origin'][0]), float(meta['origin'][1]), meta


def cells(mask, res, ox, oy):
    """World x, y of the centres of the True cells."""
    r, c = np.nonzero(mask)
    return ox + (c + 0.5) * res, oy + (mask.shape[0] - r - 0.5) * res


class DistanceField:
    """Distance (m) from any world point to the nearest True cell of a grid; `far` outside the grid."""

    def __init__(self, mask, res, ox, oy, far=10.0):
        self.d = ndimage.distance_transform_edt(~mask) * res
        self.res, self.ox, self.oy, self.far = res, ox, oy, far

    def __call__(self, x, y):
        h, w = self.d.shape
        c = np.floor((x - self.ox) / self.res).astype(int)
        r = h - 1 - np.floor((y - self.oy) / self.res).astype(int)
        ok = (c >= 0) & (c < w) & (r >= 0) & (r < h)
        out = np.full(x.shape, self.far)
        out[ok] = self.d[r[ok], c[ok]]
        return out


def best_offset(x, y, field, span, step, yaw_span, yaw_step, clip=1.0):
    """(dx, dy, dyaw, cost) minimising the mean clipped distance of the points, rotated about their centroid."""
    cx, cy = x.mean(), y.mean()
    best = (0.0, 0.0, 0.0, np.minimum(field(x, y), clip).mean())
    for dyaw in np.arange(-yaw_span, yaw_span + 1e-9, yaw_step):
        c, s = math.cos(dyaw), math.sin(dyaw)
        rx, ry = cx + c * (x - cx) - s * (y - cy), cy + s * (x - cx) + c * (y - cy)
        for st, sp, coarse in ((step * 4, span, True), (step, step * 4, False)):   # coarse grid, then refine
            bx, by = (0.0, 0.0) if coarse else (best[0], best[1])
            for dx in np.arange(bx - sp, bx + sp + 1e-9, st):
                for dy in np.arange(by - sp, by + sp + 1e-9, st):
                    cost = np.minimum(field(rx + dx, ry + dy), clip).mean()
                    if cost < best[3]:
                        best = (dx, dy, dyaw, cost)
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True, help='SLAM map YAML, aligned to the world (prepare_map.py output)')
    ap.add_argument('--truth', required=True, help='scene-built map YAML (make_map_from_scene.py)')
    ap.add_argument('--overlay', default=None, help='PNG to draw the two maps into')
    ap.add_argument('--near', type=float, default=0.3, help='a wall counts as matched within this distance (m)')
    a = ap.parse_args()

    sg, sres, sox, soy, _ = load(a.map)
    tg, tres, tox, toy, tmeta = load(a.truth)
    occ_t = tg < (1.0 - float(tmeta.get('occupied_thresh', 0.65))) * 255
    s_occ, s_free = sg < 50, sg > 250
    sx, sy = cells(s_occ, sres, sox, soy)
    fx, fy = cells(s_free, sres, sox, soy)
    print(f'SLAM map: {s_occ.sum()} wall cells, {s_free.sum() * sres * sres:.0f} m^2 seen free, '
          f'x {sx.min():.1f}..{sx.max():.1f}, y {sy.min():.1f}..{sy.max():.1f}')

    truth = DistanceField(occ_t, tres, tox, toy)
    d = truth(sx, sy)
    print(f'precision: SLAM walls to the nearest scene wall: median {np.median(d):.2f} m; '
          + ', '.join(f'{(d <= t).mean() * 100:.1f} % within {t} m' for t in (0.1, 0.2, 0.3, 0.5)))

    slam_walls = DistanceField(s_occ, sres, sox, soy)
    slam_seen = DistanceField(s_free, sres, sox, soy)
    tx, ty = cells(occ_t, tres, tox, toy)
    visible = slam_seen(tx, ty) <= a.near
    hit = slam_walls(tx[visible], ty[visible]) <= a.near
    print(f'recall: {hit.mean() * 100:.1f} % of the {visible.sum()} scene wall cells next to seen space are in the SLAM '
          f'map (within {a.near} m)')

    rng = np.random.default_rng(0)
    pick = rng.choice(len(sx), size=min(len(sx), 20000), replace=False)
    dx, dy, dyaw, cost = best_offset(sx[pick], sy[pick], truth, span=1.0, step=0.05,
                                     yaw_span=math.radians(1.0), yaw_step=math.radians(0.25))
    print(f'offset: best fit shifts the SLAM map by dx {dx:+.2f} m, dy {dy:+.2f} m, dyaw {math.degrees(dyaw):+.2f} deg '
          f'(mean clipped distance {np.minimum(d[pick], 1.0).mean():.3f} -> {cost:.3f} m)')

    if a.overlay:
        from PIL import Image
        res = tres
        x0, x1 = min(sx.min(), fx.min()) - 5, max(sx.max(), fx.max()) + 5
        y0, y1 = min(sy.min(), fy.min()) - 5, max(sy.max(), fy.max()) + 5
        w, h = int((x1 - x0) / res), int((y1 - y0) / res)
        img = np.full((h, w, 3), 205, dtype=np.uint8)

        def paint(x, y, colour):
            c = ((x - x0) / res).astype(int)
            r = h - 1 - ((y - y0) / res).astype(int)
            ok = (c >= 0) & (c < w) & (r >= 0) & (r < h)
            img[r[ok], c[ok]] = colour

        paint(fx, fy, (255, 255, 255))
        paint(tx, ty, (0, 0, 0))
        paint(sx, sy, (220, 30, 30))
        os.makedirs(os.path.dirname(os.path.abspath(a.overlay)), exist_ok=True)
        Image.fromarray(img).save(a.overlay)
        print(f'overlay: {a.overlay} ({w} x {h} px at {res} m; scene walls black, SLAM walls red, seen free white)')


if __name__ == '__main__':
    main()
