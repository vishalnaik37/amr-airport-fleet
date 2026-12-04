#!/usr/bin/env python3
"""Generate the Open-RMF nav graph for the airport from config/airside_layout.yaml and the fleet's robots.yaml.

  ros2 run amr_rmf_maps generate_nav_graph.py                          # -> src/amr_rmf_maps/nav_graphs/0.yaml
  ros2 run amr_rmf_maps generate_nav_graph.py --out /tmp/0.yaml --robots /path/to/robots.yaml

Graph (world coordinates, map frame):
  * Lane 1 one-way east and Lane 2 one-way west, joined at both ends into a loop, plus cross-overs Lane 2 -> Lane 1.
  * Per stand: down lane Lane 1 -> crossing on Lane 2 -> <stand>_load; <stand>_load -> <stand>_exit -> Lane 2.
  * Terminal docks makeup_N / reclaim_N on two-way spurs from Lane 1.
  * One parking bay per robot (park_<id>, also its charger) at the robot's spawn pose, in parking lots: two-way
    aisles beside the bays and a two-way spine to the lanes (layout `parking`: `rows` lots south of the lanes,
    `columns` lots north of them).
Named waypoints are what tasks use: makeup_1..3, reclaim_1..3, A1_load, B2_load, C3_load, ..., park_1..park_N.
"""
import argparse
import os
from collections import OrderedDict

import yaml


class Graph:
    def __init__(self, merge=0.05):
        self.vertices, self.lanes, self._index, self.merge = [], [], {}, merge

    def v(self, x, y, name='', **flags):
        key = (round(x / self.merge), round(y / self.merge))
        if key in self._index:
            i = self._index[key]
            if name:
                old = self.vertices[i][2].get('name')
                if old and old != name:
                    raise SystemExit(f'waypoints {old} and {name} both sit at ({x}, {y})')
                self.vertices[i][2]['name'] = name
            self.vertices[i][2].update(flags)
            return i
        self._index[key] = len(self.vertices)
        self.vertices.append([round(float(x), 3), round(float(y), 3), {'name': name, **flags}])
        return self._index[key]

    def lane(self, a, b, two_way=False):
        for i, j in ((a, b), (b, a)) if two_way else ((a, b),):
            if i != j and [i, j] not in [l[:2] for l in self.lanes]:
                self.lanes.append([i, j, {'is_bidirectional': False, 'speed_limit': 0.0}])

    def chain(self, ids, two_way=False):
        for a, b in zip(ids, ids[1:]):
            self.lane(a, b, two_way)


def assign_lots(parking, robots):
    """[(lot, its robots)] from the layout's parking lots and robots.yaml; every robot must be in exactly one lot."""
    if isinstance(parking, dict):                     # older layout: one lot of rows
        parking = [dict(parking, name='parking', kind='rows', ids=[min(r['id'] for r in robots),
                                                                    max(r['id'] for r in robots)])]
    lots = [(lot, [r for r in robots if lot['ids'][0] <= int(r['id']) <= lot['ids'][1]]) for lot in parking]
    for r in robots:
        n = sum(r in members for _, members in lots)
        if n != 1:
            raise SystemExit(f"{r['name']} (id {r['id']}) is in {n} parking lots; check the lots' ids ranges")
    return [(lot, members) for lot, members in lots if members]


def bay(g, r):
    return g.v(float(r['spawn']['x']), float(r['spawn']['y']), f"park_{r['id']}", is_parking_spot=True,
               is_charger=True, is_holding_point=True)


def rows_lot(g, lot, robots, l1, l2):
    """Rows of bays (same y) south of the lanes; aisles between pairs of rows; spine x up to Lane 1."""
    spine = float(lot['spine_x'])
    rows = OrderedDict()
    for r in sorted(robots, key=lambda r: (round(float(r['spawn']['y']), 2), float(r['spawn']['x']))):
        rows.setdefault(round(float(r['spawn']['y']), 2), []).append(r)
    row_ys = list(rows)
    aisle_off = float(lot.get('aisle_offset', 1.5))
    heads = []
    for k in range(0, len(row_ys), 2):
        pair = row_ys[k:k + 2]
        ay = (pair[0] + pair[1]) / 2 if len(pair) == 2 else pair[0] + aisle_off
        aisle = {}
        for ry in pair:
            for r in rows[ry]:
                x = float(r['spawn']['x'])
                if x - spine < 1.5:
                    raise SystemExit(f"bay of {r['name']} at x={x} is too close to lot {lot['name']}'s spine "
                                     f"x={spine} (rows lots keep their bays east of the spine)")
                aisle.setdefault(x, g.v(x, ay))
                g.lane(bay(g, r), aisle[x], two_way=True)
        heads.append((ay, g.v(spine, ay)))
        g.chain([heads[-1][1]] + [aisle[x] for x in sorted(aisle)], two_way=True)
    heads.sort()
    g.chain([h for _, h in heads] + [l1[spine]], two_way=True)


def columns_lot(g, lot, robots, l1, l2, y1, y2):
    """Columns of bays (same x) north of the lanes; an aisle on each column's outer side, a cross aisle south of
    the first row, and a two-way spine down across Lane 2 to Lane 1."""
    spine = float(lot['spine_x'])
    off = float(lot.get('aisle_offset', 2.0))
    cols = OrderedDict()
    for r in sorted(robots, key=lambda r: (round(float(r['spawn']['x']), 2), float(r['spawn']['y']))):
        cols.setdefault(round(float(r['spawn']['x']), 2), []).append(r)
    mid = sum(cols) / len(cols)
    cross_y = min(float(r['spawn']['y']) for r in robots) - float(lot.get('cross_offset', 2.5))
    if cross_y - 1.5 < max(y1, y2):
        raise SystemExit(f"lot {lot['name']}: its cross aisle (y {cross_y}) must be north of the lanes")
    bottoms = {spine: g.v(spine, cross_y)}
    for cx, members in cols.items():
        if len(cols) > 1 and abs(cx - mid) < 1e-6:
            raise SystemExit(f"lot {lot['name']}: column x={cx} has no outer side for its aisle (use 2 columns)")
        ax = cx - off if len(cols) > 1 and cx < mid else cx + off
        aisle = [g.v(ax, float(r['spawn']['y'])) for r in members]
        for r, a in zip(members, aisle):
            g.lane(bay(g, r), a, two_way=True)
        bottoms[ax] = g.v(ax, cross_y)
        g.chain([bottoms[ax]] + aisle, two_way=True)    # aisle points sorted south -> north
    g.chain([bottoms[x] for x in sorted(bottoms)], two_way=True)
    g.chain([bottoms[spine], l2[spine], l1[spine]], two_way=True)


def build(layout, robots):
    g = Graph()
    y1, y2 = float(layout['lane1_y']), float(layout['lane2_y'])
    wx, ex = float(layout['west_x']), float(layout['east_x'])
    off, load_y = float(layout['stand_lane_offset']), float(layout['stand_load_y'])
    stands = layout['stands']
    docks = layout['docks']
    lots = assign_lots(layout['parking'], robots)
    spines = [float(lot['spine_x']) for lot, _ in lots]
    cross = [float(x) for x in layout.get('crossovers_x', [])]

    # junction x positions on each lane
    down_x = [float(s['x']) - off for s in stands]
    up_x = [float(s['x']) + off for s in stands]
    dock_x = [float(x) for x in docks.get('makeup', []) + docks.get('reclaim', [])]
    l1_x = sorted(set([wx, ex] + spines + down_x + dock_x + cross))
    l2_x = sorted(set([wx, ex] + spines + down_x + up_x + cross), reverse=True)
    for xs in (l1_x, l2_x):
        for a, b in zip(sorted(xs), sorted(xs)[1:]):
            if b - a < 1.5:
                raise SystemExit(f'junctions at x={a} and x={b} are closer than 1.5 m; move a stand, dock or link')

    l1 = {x: g.v(x, y1) for x in l1_x}
    l2 = {x: g.v(x, y2) for x in l2_x}
    g.chain([l1[x] for x in l1_x])                     # Lane 1: east
    g.chain([l2[x] for x in l2_x])                     # Lane 2: west
    g.lane(l2[wx], l1[wx])                             # west loop connector
    g.lane(l1[ex], l2[ex])                             # east loop connector
    for x in cross + spines:
        g.lane(l2[x], l1[x])                           # cross-overs Lane 2 -> Lane 1

    for s, dx, ux in zip(stands, down_x, up_x):
        n = s['name']
        load = g.v(dx, load_y, f'{n}_load', is_holding_point=True)
        exit_ = g.v(ux, load_y, f'{n}_exit')
        g.chain([l1[dx], l2[dx], load])                # down lane, crossing Lane 2
        g.chain([load, exit_, l2[ux]])                 # leave the stand onto Lane 2

    dy = float(docks['y'])
    for kind in ('makeup', 'reclaim'):
        for i, x in enumerate(docks.get(kind, []), start=1):
            d = g.v(float(x), dy, f'{kind}_{i}', is_holding_point=True)
            g.lane(l1[float(x)], d, two_way=True)

    for lot, members in lots:
        if lot.get('kind', 'rows') == 'rows':
            rows_lot(g, lot, members, l1, l2)
        else:
            columns_lot(g, lot, members, l1, l2, y1, y2)

    return g


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    src_root = os.path.normpath(os.path.join(here, '..'))             # src/amr_rmf_maps when run from source
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('amr_rmf_maps')
        nav_share = get_package_share_directory('amr_navigation')
    except Exception:  # noqa: BLE001  (running outside a sourced workspace)
        share, nav_share = src_root, os.path.join(src_root, '..', 'amr_navigation')
    ws_src = os.path.join(os.environ.get('PWD', '.'), 'src', 'amr_rmf_maps')
    default_out = os.path.join(ws_src if os.path.isdir(ws_src) else src_root, 'nav_graphs', '0.yaml')

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--layout', default=os.path.join(share, 'config', 'airside_layout.yaml'))
    ap.add_argument('--robots', default=os.path.join(nav_share, 'config', 'robots.yaml'))
    ap.add_argument('--out', default=default_out)
    a = ap.parse_args()

    with open(a.layout, 'r', encoding='utf-8') as f:
        layout = yaml.safe_load(f)
    with open(a.robots, 'r', encoding='utf-8') as f:
        robots = yaml.safe_load(f)['robots']
    g = build(layout, robots)
    graph = {'building_name': layout.get('building_name', 'airport'),
             'doors': {}, 'lifts': {},           # an apron has none; listing them keeps RMF from warning
             'levels': {layout.get('level', 'L1'): {'lanes': g.lanes, 'vertices': g.vertices}}}
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, 'w', encoding='utf-8') as f:
        f.write('# Open-RMF nav graph, generated by amr_rmf_maps generate_nav_graph.py; do not edit by hand.\n'
                f'# layout: {os.path.basename(a.layout)}, robots: {len(robots)} bays from {os.path.basename(a.robots)}\n')
        yaml.safe_dump(graph, f, sort_keys=False, default_flow_style=None)
    named = [v[2]['name'] for v in g.vertices if v[2]['name']]
    print(f'{a.out}: {len(g.vertices)} waypoints ({len(named)} named), {len(g.lanes)} lanes; '
          f'chargers: {sum(1 for v in g.vertices if v[2].get("is_charger"))}')


if __name__ == '__main__':
    main()
