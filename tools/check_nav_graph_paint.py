#!/usr/bin/env python3
"""Check the Open-RMF nav graph against the lanes painted in the Isaac Sim scene (task T23).

    ~/isaacsim/python.sh tools/check_nav_graph_paint.py              # needs Isaac Sim's USD (pxr); writes a report

The scene paints its lanes under /World/AMR_Lanes as boxes: a wide one for each lane's surface, thin ones for edge
lines and dashes, and chevrons (pairs of short bars) that point the way traffic goes. The check:

  1. on paint    every nav-graph lane, sampled every 0.25 m, lies on a painted surface (reports unpainted stretches)
  2. direction   every one-way graph lane on a painted lane with chevrons runs the way they point
  3. coverage    how much of each painted lane's length a graph lane runs along (within 0.6 m of its centre line)
  4. stands      the scene's stand names against the graph's (stand x)

Writes docs/results/t23_paint_check/report.md and report.json; exit status 1 if a graph lane runs against the paint.
"""
import json
import math
import os
import sys
from pathlib import Path

try:
    from pxr import Gf, Usd, UsdGeom
except ImportError:
    libs = [os.path.join(r, d) for r in [os.path.expanduser('~/isaacsim/extscache')] if os.path.isdir(r)
            for d in sorted(os.listdir(r)) if d.startswith('omni.usd.libs')]
    if not libs or os.environ.get('_PAINT_USD_RETRY'):
        sys.exit('needs pxr (USD): run with ~/isaacsim/python.sh')
    env = dict(os.environ, _PAINT_USD_RETRY='1',
               PYTHONPATH=libs[-1] + os.pathsep + os.environ.get('PYTHONPATH', ''),
               LD_LIBRARY_PATH=os.path.join(libs[-1], 'bin') + os.pathsep + os.environ.get('LD_LIBRARY_PATH', ''))
    os.execve(sys.executable, [sys.executable] + sys.argv, env)

import yaml

WS = Path(__file__).resolve().parents[1]
SCENE = WS / 'scene' / 'airport_scene_v5.usd'
GRAPH = WS / 'src' / 'amr_rmf_maps' / 'nav_graphs' / '0.yaml'
LAYOUT = WS / 'src' / 'amr_rmf_maps' / 'config' / 'airside_layout.yaml'
OUT = WS / 'docs' / 'results' / 't23_paint_check'
TOL = 0.05          # m a sample may lie outside a painted surface and still count as on it


def boxes(stage):
    """Every box under /World/AMR_Lanes: (group, name, xmin, xmax, ymin, ymax, axis of its long side in the plane)."""
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    out = []
    for group in stage.GetPrimAtPath('/World/AMR_Lanes').GetChildren():
        for p in group.GetChildren():
            if p.GetTypeName() != 'Cube':
                continue
            r = cache.ComputeWorldBound(p).ComputeAlignedRange()
            m = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            ax, ay = m.TransformDir(Gf.Vec3d(1, 0, 0)), m.TransformDir(Gf.Vec3d(0, 1, 0))
            long_axis = ax if ax.GetLength() >= ay.GetLength() else ay
            out.append({'group': group.GetName(), 'name': p.GetName(), 'x0': r.GetMin()[0], 'x1': r.GetMax()[0],
                        'y0': r.GetMin()[1], 'y1': r.GetMax()[1], 'long': (long_axis[0], long_axis[1])})
    return out


def surfaces_and_chevrons(bx):
    """Lane surfaces (boxes at least 1 m across both ways) and chevrons (pairs of tilted bars, with the way they
    point: the bars meet at the tip)."""
    surf = [b for b in bx if min(b['x1'] - b['x0'], b['y1'] - b['y0']) >= 1.0]
    bars = [b for b in bx if 0.3 < max(b['x1'] - b['x0'], b['y1'] - b['y0']) < 1.2
            and min(b['x1'] - b['x0'], b['y1'] - b['y0']) > 0.3]   # tilted bars: square-ish bounding boxes
    chevrons, used = [], set()
    for i, a in enumerate(bars):
        if i in used:
            continue
        for j in range(i + 1, len(bars)):
            b = bars[j]
            if j in used or a['group'] != b['group']:
                continue
            ca, cb = ((a['x0'] + a['x1']) / 2, (a['y0'] + a['y1']) / 2), ((b['x0'] + b['x1']) / 2, (b['y0'] + b['y1']) / 2)
            if math.dist(ca, cb) > 0.7:
                continue
            used |= {i, j}
            cx, cy = (ca[0] + cb[0]) / 2, (ca[1] + cb[1]) / 2
            vertical = abs(ca[0] - cb[0]) > abs(ca[1] - cb[1])      # the bars sit side by side: a chevron along y
            # a bar's long axis runs from its outer end to the tip; the tip is where the two axes lean together
            (ux, uy), side = a['long'], (ca[0] - cx, ca[1] - cy)
            if vertical:
                lean = uy if ux * side[0] < 0 else -uy           # going inward in x, which way in y?
                direction = (0.0, 1.0 if lean > 0 else -1.0)
            else:
                lean = ux if uy * side[1] < 0 else -ux
                direction = (1.0 if lean > 0 else -1.0, 0.0)
            chevrons.append({'group': a['group'], 'x': cx, 'y': cy, 'dir': direction})
            break
    return surf, chevrons


def inside(s, x, y, tol=TOL):
    return s['x0'] - tol <= x <= s['x1'] + tol and s['y0'] - tol <= y <= s['y1'] + tol


def main():
    stage = Usd.Stage.Open(str(SCENE), Usd.Stage.LoadAll)
    bx = boxes(stage)
    surf, chev = surfaces_and_chevrons(bx)
    g = yaml.safe_load(GRAPH.read_text())['levels']['L1']
    V, lanes = g['vertices'], g['lanes']
    pairs = {(a, b) for a, b, _ in lanes}

    # 1. on paint
    off = []
    for a, b, p in lanes:
        (ax, ay), (bxx, byy) = V[a][:2], V[b][:2]
        L = math.hypot(bxx - ax, byy - ay)
        n = max(1, int(L / 0.25))
        miss = [(ax + (bxx - ax) * k / n, ay + (byy - ay) * k / n) for k in range(n + 1)]
        miss = [q for q in miss if not any(inside(s, *q) for s in surf)]
        if miss and (b, a) not in pairs or (miss and a < b):          # a two-way pair once
            off.append({'lane': [a, b], 'from': [ax, ay], 'to': [bxx, byy], 'length_m': round(L, 2),
                        'unpainted_m': round(len(miss) * L / (n + 1), 2), 'two_way': (b, a) in pairs,
                        'first': [round(miss[0][0], 2), round(miss[0][1], 2)]})

    # 2. direction against the chevrons on the same surface
    wrong, checked = [], 0
    for a, b, p in lanes:
        if (b, a) in pairs:
            continue
        (ax, ay), (bxx, byy) = V[a][:2], V[b][:2]
        L = math.hypot(bxx - ax, byy - ay)
        if L < 1.0:
            continue
        ux, uy = (bxx - ax) / L, (byy - ay) / L
        near = [c for c in chev if any(inside(s, c['x'], c['y'], 0) and inside(s, ax, ay, 0.3) and inside(s, bxx, byy, 0.3)
                                       for s in surf)]
        near = [c for c in near if abs((c['x'] - ax) * -uy + (c['y'] - ay) * ux) < 1.4          # beside the lane
                and -1.0 <= (c['x'] - ax) * ux + (c['y'] - ay) * uy <= L + 1.0]
        if not near:
            continue
        checked += 1
        agree = sum(1 for c in near if c['dir'][0] * ux + c['dir'][1] * uy > 0.7)
        against = sum(1 for c in near if c['dir'][0] * ux + c['dir'][1] * uy < -0.7)
        if against > agree:
            wrong.append({'lane': [a, b], 'from': [ax, ay], 'to': [bxx, byy], 'chevrons_against': against,
                          'chevrons_with': agree})

    # 3. coverage of each painted lane surface by graph lanes running along it
    cover = []
    for s in surf:
        w, h = s['x1'] - s['x0'], s['y1'] - s['y0']
        along_x = w >= h
        Ls = max(w, h)
        n = max(1, int(Ls / 0.5))
        cx, cy = (s['x0'] + s['x1']) / 2, (s['y0'] + s['y1']) / 2
        hit = 0
        for k in range(n + 1):
            px = s['x0'] + w * k / n if along_x else cx
            py = cy if along_x else s['y0'] + h * k / n
            for a, b, _ in lanes:
                (ax, ay), (bxx, byy) = V[a][:2], V[b][:2]
                L2 = (bxx - ax) ** 2 + (byy - ay) ** 2 or 1
                f = max(0, min(1, ((px - ax) * (bxx - ax) + (py - ay) * (byy - ay)) / L2))
                if math.hypot(px - ax - f * (bxx - ax), py - ay - f * (byy - ay)) < 0.6:
                    hit += 1
                    break
        cover.append({'group': s['group'], 'box': s['name'], 'x': [round(s['x0'], 2), round(s['x1'], 2)],
                      'y': [round(s['y0'], 2), round(s['y1'], 2)], 'length_m': round(Ls, 1),
                      'covered': round(hit / (n + 1), 3)})

    # 4. stands: scene names by x against the graph's
    layout = yaml.safe_load(LAYOUT.read_text())
    scene_stands = {}
    for s in surf:
        if s['group'].startswith('Stand_'):
            scene_stands.setdefault(s['group'], []).append((s['x0'] + s['x1']) / 2)
    stands = []
    for st in layout['stands']:
        sc = min(scene_stands.items(), key=lambda kv: abs(sum(kv[1]) / len(kv[1]) - st['x']))
        stands.append({'graph': st['name'], 'x': st['x'], 'scene': sc[0].replace('Stand_', ''), 'same': sc[0] == f"Stand_{st['name']}"})

    OUT.mkdir(parents=True, exist_ok=True)
    rep = {'scene': str(SCENE.relative_to(WS)), 'graph': str(GRAPH.relative_to(WS)), 'lanes': len(lanes),
           'painted_surfaces': len(surf), 'chevrons': len(chev), 'off_paint': off, 'direction_checked': checked,
           'against_paint': wrong, 'coverage': cover, 'stands': stands}
    (OUT / 'report.json').write_text(json.dumps(rep, indent=1))
    lines = [f'# T23 check: nav graph against the painted lanes', '',
             f'{len(lanes)} graph lanes, {len(surf)} painted surfaces, {len(chev)} chevrons in {rep["scene"]}.', '',
             f'## Direction: {checked} one-way lanes have chevrons beside them; {len(wrong)} run against them', '']
    lines += [f'- lane {w["lane"]} {w["from"]} -> {w["to"]}: {w["chevrons_against"]} chevrons against, {w["chevrons_with"]} with'
              for w in wrong] or ['All agree with the painted direction.']
    groups = {}
    for o in off:
        key = ('depot / west lot / north lot (no paint)' if (o['from'][0] > 66.5 and 36 < o['from'][1] < 46)
               or o['from'][0] < -75.5 and o['from'][1] > 55 or (54 < o['from'][0] < 62 and o['from'][1] > 55.5)
               else 'other')
        groups.setdefault(key, []).append(o)
    lines += ['', f'## Off paint: {len(off)} graph lanes have stretches outside the painted surfaces', '']
    for key, items in groups.items():
        lines.append(f'**{key}**: {len(items)} lanes, {sum(i["unpainted_m"] for i in items):.0f} m unpainted')
        if key == 'other':
            lines += [f'- lane {i["lane"]} {i["from"]} -> {i["to"]}: {i["unpainted_m"]} of {i["length_m"]} m unpainted, '
                      f'first at {i["first"]}' for i in items]
    lines += ['', '## Coverage of the painted lanes by graph lanes', '', '| Painted | x | y | Length | Covered |', '|---|---|---|---|---|']
    lines += [f'| {c["group"]} | {c["x"][0]}..{c["x"][1]} | {c["y"][0]}..{c["y"][1]} | {c["length_m"]} m | {c["covered"] * 100:.0f} % |'
              for c in sorted(cover, key=lambda c: c['covered'])]
    lines += ['', '## Stand names', '', '| Graph stand | x | Scene paint | Same |', '|---|---|---|---|']
    lines += [f'| {s["graph"]} | {s["x"]} | {s["scene"]} | {"yes" if s["same"] else "no"} |' for s in stands]
    (OUT / 'report.md').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    return 1 if wrong else 0


if __name__ == '__main__':
    sys.exit(main())
