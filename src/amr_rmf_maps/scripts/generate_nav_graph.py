#!/usr/bin/env python3
"""Generate the Open-RMF nav graph for the airport from config/airside_layout.yaml and the fleet's robots.yaml.

  ros2 run amr_rmf_maps generate_nav_graph.py                          # -> src/amr_rmf_maps/nav_graphs/0.yaml
  ros2 run amr_rmf_maps generate_nav_graph.py --out /tmp/0.yaml --robots /path/to/robots.yaml

Graph (world coordinates, map frame):
  * Lane 1 and Lane 2, one-way in opposite directions (layout `lane1_heading`: Lane 1 runs east by default, or
    west), joined at both ends into a loop, plus cross-overs Lane 2 -> Lane 1.
  * Per stand: down lane Lane 1 -> crossing on Lane 2 -> <stand>_load; <stand>_load -> <stand>_exit -> Lane 2.
  * Optional south ring (layout `south`, needs lane1_heading west): from Lane 1's east end down the east connector
    to the forecourt, Forecourt outer lane west, the west connector north up to Lane 1's west end; Forecourt inner
    lane (next to the terminal) east, ending on the east connector; cross-overs Forecourt outer -> inner. With
    `east_two_way` the east connector also runs north, from the forecourt back up to Lane 1.
  * Docks makeup_N / reclaim_N (where bags are loaded and dropped) in groups (layout `docks`), each on a two-way
    spur, a dock hanging off the spur point nearest to it. A spur starts on Lane 1, or (`on_lane: south_inner`) on
    the Forecourt inner lane, where a cross-over from the outer lane joins it too.
  * One parking bay per robot (park_<id>, also its charger) at the robot's `bay` (robots.yaml; its spawn pose when it
    has none), in parking lots: two-way aisles beside the bays and a two-way spine to the lanes (layout `parking`:
    `rows` lots south of the lanes, `columns` lots north of them).
  * Warns about every robot whose spawn pose is more than --max-merge metres from the graph: the fleet adapter
    cannot place it on the graph when it joins.
Named waypoints are what tasks use: makeup_N, reclaim_N, A1_load, B2_load, C3_load, ..., park_1..park_N.
"""
import argparse
import os
import sys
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

    def lane(self, a, b, two_way=False, speed=0.0, mutex=None):
        for i, j in ((a, b), (b, a)) if two_way else ((a, b),):
            if i != j and [i, j] not in [l[:2] for l in self.lanes]:
                props = {'is_bidirectional': False, 'speed_limit': float(speed)}
                if mutex:
                    props['mutex'] = mutex
                self.lanes.append([i, j, props])

    def chain(self, ids, two_way=False, speed=0.0, mutex=None):
        for a, b in zip(ids, ids[1:]):
            self.lane(a, b, two_way, speed, mutex)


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


def bay_xy(r):
    """Where the robot parks and charges: its `bay` in robots.yaml, else its spawn pose."""
    b = r.get('bay') or r['spawn']
    return float(b['x']), float(b['y'])


def bay(g, r):
    return g.v(*bay_xy(r), f"park_{r['id']}", is_parking_spot=True, is_charger=True, is_holding_point=True)


def rows_lot(g, lot, robots, l1, l2):
    """Rows of bays (same y) south of the lanes; aisles between pairs of rows; spine x up to Lane 1."""
    spine = float(lot['spine_x'])
    rows = OrderedDict()
    for r in sorted(robots, key=lambda r: (round(bay_xy(r)[1], 2), bay_xy(r)[0])):
        rows.setdefault(round(bay_xy(r)[1], 2), []).append(r)
    row_ys = list(rows)
    aisle_off = float(lot.get('aisle_offset', 1.5))
    heads = []
    for k in range(0, len(row_ys), 2):
        pair = row_ys[k:k + 2]
        ay = (pair[0] + pair[1]) / 2 if len(pair) == 2 else pair[0] + aisle_off
        aisle = {}
        for ry in pair:
            for r in rows[ry]:
                x = bay_xy(r)[0]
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
    for r in sorted(robots, key=lambda r: (round(bay_xy(r)[0], 2), bay_xy(r)[1])):
        cols.setdefault(round(bay_xy(r)[0], 2), []).append(r)
    mid = sum(cols) / len(cols)
    cross_y = min(bay_xy(r)[1] for r in robots) - float(lot.get('cross_offset', 2.5))
    if cross_y - 1.5 < max(y1, y2):
        raise SystemExit(f"lot {lot['name']}: its cross aisle (y {cross_y}) must be north of the lanes")
    bottoms = {spine: g.v(spine, cross_y)}
    for cx, members in cols.items():
        if len(cols) > 1 and abs(cx - mid) < 1e-6:
            raise SystemExit(f"lot {lot['name']}: column x={cx} has no outer side for its aisle (use 2 columns)")
        ax = cx - off if len(cols) > 1 and cx < mid else cx + off
        aisle = [g.v(ax, bay_xy(r)[1]) for r in members]
        for r, a in zip(members, aisle):
            g.lane(bay(g, r), a, two_way=True)
        bottoms[ax] = g.v(ax, cross_y)
        g.chain([bottoms[ax]] + aisle, two_way=True)    # aisle points sorted south -> north
    g.chain([bottoms[x] for x in sorted(bottoms)], two_way=True)
    g.chain([bottoms[spine], l2[spine], l1[spine]], two_way=True)


def dock_groups(docks, y1):
    """[(on, spur points, [(name, (x, y)), ...], mutex group or None)] from the layout's `docks`: a list of groups, each with a `spur` (points,
    the first on Lane 1) and its `makeup` / `reclaim` docks ([x, y] each, numbered across the groups). The older form
    {y, makeup: [x, ...], reclaim: [x, ...]} gives one dock at (x, y) per x, straight off Lane 1."""
    if isinstance(docks, dict):
        dy = float(docks['y'])
        return [('lane1', [(float(x), y1)], [(f'{kind}_{i}', (float(x), dy))], None)
                for kind in ('makeup', 'reclaim') for i, x in enumerate(docks.get(kind, []), start=1)]
    groups, count = [], {'makeup': 0, 'reclaim': 0}
    for grp in docks:
        spur = [(float(x), float(y)) for x, y in grp['spur']]
        if grp.get('on_lane'):
            if grp['on_lane'] != 'south_inner':
                raise SystemExit(f"dock group {grp.get('name', '?')}: on_lane must be south_inner")
            groups.append(('south_inner', spur, []))
        elif abs(spur[0][1] - y1) > 1e-6:
            raise SystemExit(f"dock group {grp.get('name', '?')}: its spur must start on Lane 1 (y {y1}), "
                             f"not at {spur[0]}")
        named = []
        for kind in ('makeup', 'reclaim'):
            for x, y in grp.get(kind, []):
                count[kind] += 1
                named.append((f'{kind}_{count[kind]}', (float(x), float(y))))
        if grp.get('on_lane'):
            groups[-1] = ('south_inner', spur, named)
        else:
            groups.append(('lane1', spur, named))
        if grp.get('one_robot'):         # Open-RMF mutex group: one robot at a time on the spur and its docks
            groups[-1] = groups[-1] + ((f"dock_{grp.get('name', len(groups))}", bool(grp.get('hold_junction'))),)
    return [grp if len(grp) == 4 else grp + (None,) for grp in groups]


def build(layout, robots):
    g = Graph()
    y1, y2 = float(layout['lane1_y']), float(layout['lane2_y'])
    wx, ex = float(layout['west_x']), float(layout['east_x'])
    off, load_y = float(layout['stand_lane_offset']), float(layout['stand_load_y'])
    stand_speed = float(layout.get('stand_speed_limit') or 0.0)   # m/s on the stand lanes (0 = none)
    stands = layout['stands']
    groups = dock_groups(layout['docks'], y1)
    lots = assign_lots(layout['parking'], robots)
    spines = [float(lot['spine_x']) for lot, _ in lots]
    cross = [float(x) for x in layout.get('crossovers_x', [])]

    # junction x positions on each lane
    down_x = [float(s['x']) - off for s in stands]
    up_x = [float(s['x']) + off for s in stands]
    dock_x = [spur[0][0] for on, spur, _, _m in groups if on == 'lane1']
    l1_x = sorted(set([wx, ex] + spines + down_x + dock_x + cross))
    l2_x = sorted(set([wx, ex] + spines + down_x + up_x + cross), reverse=True)
    for xs in (l1_x, l2_x):
        for a, b in zip(sorted(xs), sorted(xs)[1:]):
            if b - a < 1.5:
                raise SystemExit(f'junctions at x={a} and x={b} are closer than 1.5 m; move a stand, dock or link')

    heading = layout.get('lane1_heading', 'east')
    if heading not in ('east', 'west'):
        raise SystemExit(f"lane1_heading must be east or west, not {heading!r}")
    west = heading == 'west'
    l1 = {x: g.v(x, y1) for x in l1_x}
    l2 = {x: g.v(x, y2) for x in l2_x}
    g.chain([l1[x] for x in sorted(l1_x, reverse=west)])       # Lane 1, in its direction of travel
    g.chain([l2[x] for x in sorted(l2_x, reverse=not west)])   # Lane 2, the opposite way
    l1_end, l2_end = (wx, ex) if west else (ex, wx)            # where each lane runs out
    g.lane(l1[l1_end], l2[l1_end])                     # loop connector Lane 1 -> Lane 2
    g.lane(l2[l2_end], l1[l2_end])                     # loop connector Lane 2 -> Lane 1
    for x in cross + spines:
        g.lane(l2[x], l1[x])                           # cross-overs Lane 2 -> Lane 1

    for s, dx, ux in zip(stands, down_x, up_x):
        n = s['name']
        load = g.v(dx, load_y, f'{n}_load', is_holding_point=True)
        exit_ = g.v(ux, load_y, f'{n}_exit')
        g.lane(l1[dx], l2[dx])                         # down lane, crossing Lane 2
        g.lane(l2[dx], load, speed=stand_speed)        # into the stand (ground crew: speed limit)
        g.chain([load, exit_, l2[ux]], speed=stand_speed)   # leave the stand onto Lane 2

    south = layout.get('south')
    south_spurs = [(spur, named) for on, spur, named, _ in groups if on == 'south_inner']
    if south_spurs and not south:
        raise SystemExit('docks on_lane: south_inner need the layout\'s `south` ring')
    if south:
        if not west:
            raise SystemExit('the south ring is laid out for lane1_heading: west')
        yi, yo = float(south['inner_y']), float(south['outer_y'])
        s_cross = [float(x) for x in south.get('crossovers_x', [])]
        for spur, _ in south_spurs:
            if abs(spur[0][1] - yi) > 1e-6:
                raise SystemExit(f'a south_inner dock spur must start on the Forecourt inner lane (y {yi}), '
                                 f'not at {spur[0]}')
        s_cross = sorted(set(s_cross + [spur[0][0] for spur, _ in south_spurs]))
        li_x = sorted(set([wx, ex] + s_cross))
        lo_x = sorted(set([wx, ex] + s_cross))
        for xs in (li_x, lo_x):
            for a, b in zip(xs, xs[1:]):
                if b - a < 1.5:
                    raise SystemExit(f'forecourt junctions at x={a} and x={b} are closer than 1.5 m')
        li = {x: g.v(x, yi) for x in li_x}
        lo = {x: g.v(x, yo) for x in lo_x}
        g.chain([li[x] for x in li_x])                     # Forecourt inner lane, east
        g.chain([lo[x] for x in reversed(lo_x)])           # Forecourt outer lane, west
        g.chain([l1[ex], li[ex], lo[ex]], two_way=bool(south.get('east_two_way', False)))   # east connector, south
                                                           # (and north with east_two_way: back up to Lane 1)
        g.chain([lo[wx], li[wx], l1[wx]])                  # west connector, north (then Lane 1 -> Lane 2)
        for x in s_cross:
            g.lane(lo[x], li[x])                           # cross-overs outer -> inner
    junctions = []
    for on, spur, named, group in groups:
        mutex, hold_junction = group or (None, False)
        extra = {'mutex': mutex} if mutex else {}     # every spur point after the junction, and the docks
        pts = [(l1 if on == 'lane1' else li)[spur[0][0]]] + [g.v(x, y, **extra) for x, y in spur[1:]]
        g.chain(pts, two_way=True, mutex=mutex)
        if mutex and hold_junction:
            junctions.append((pts[0], mutex))
        for name, (x, y) in named:
            near = min(range(len(spur)), key=lambda k: (spur[k][0] - x) ** 2 + (spur[k][1] - y) ** 2)
            g.lane(pts[near], g.v(x, y, name, is_holding_point=True, **extra), two_way=True, mutex=mutex)

    for lot, members in lots:
        if lot.get('kind', 'rows') == 'rows':
            rows_lot(g, lot, members, l1, l2)
        else:
            columns_lot(g, lot, members, l1, l2, y1, y2)

    # With hold_junction, a mutex group also holds its spur's junction and every lane into it: a robot waiting for the dock then stops
    # one waypoint before the junction, off the way out, instead of on the junction, which the robot leaving the
    # spur must cross before it can release the group (T16: the two robots deadlocked there). The price: traffic
    # through the junction waits while the dock is in use.
    for j, mutex in junctions:
        g.vertices[j][2]['mutex'] = mutex
        for lane in g.lanes:
            if lane[1] == j:
                lane[2]['mutex'] = mutex
    return g


def off_graph(g, robots, limit):
    """[(robot, distance)] for robots whose spawn pose is more than `limit` metres from every lane of the graph."""
    def dist(p, a, b):
        (px, py), (ax, ay), (bx, by) = p, a, b
        L = (bx - ax) ** 2 + (by - ay) ** 2
        t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / L))
        return ((px - ax - t * (bx - ax)) ** 2 + (py - ay - t * (by - ay)) ** 2) ** 0.5
    segs = [(g.vertices[i][:2], g.vertices[j][:2]) for i, j, _ in g.lanes]
    out = []
    for r in robots:
        p = (float(r['spawn']['x']), float(r['spawn']['y']))
        d = min(dist(p, a, b) for a, b in segs)
        if d > limit:
            out.append((r, d))
    return out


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
    ap.add_argument('--max-merge', type=float, default=1.0,
                    help="fleet adapter's max_merge_lane_distance (m): spawn poses further than this from the graph "
                         "are reported")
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
    for r, d in off_graph(g, robots, a.max_merge):
        print(f"warning: {r['name']} spawns {d:.2f} m from the nav graph (more than {a.max_merge} m): the fleet "
              "adapter will not be able to place it on the graph", file=sys.stderr)


if __name__ == '__main__':
    main()
