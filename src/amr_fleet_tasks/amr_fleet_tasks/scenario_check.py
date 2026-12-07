#!/usr/bin/env python3
"""Check problem-scenario runs against the fleet's rules and targets (task T15), and list where they fail.

    ros2 run amr_fleet_tasks scenario_check docs/results/t15_tests/runs.yaml       # writes index.html, results.json
    ros2 run amr_fleet_tasks scenario_check --extract-log fleet.log RUN_DIR         # keep a run's RMF decisions

A run is a folder written by tools/run_scenario.sh: results.json (fleet_monitor), sim_events.jsonl (Isaac Sim ground
truth) and, after --extract-log, rmf_log.jsonl: the Open-RMF and fleet adapter decision lines of the run's fleet.log
(waiting for traffic, re-plans, negotiations, Nav2 retries, belt pauses), so the raw log need not be kept.

runs.yaml lists the runs and the undisturbed baseline runs (paths relative to the file):

    baselines: [../t13_rmf, baseline_departure_c3]
    runs:
      - {scenario: blocked_aisle, label: "run 1 (T14)", dir: ../t14_scenarios/blocked_aisle}

and optionally `intro` (a paragraph), `failures` (T15: id, title, seen, cause, t16) and `fixes` (T16, before vs
after: id, title, change, before, after, result = fixed / partly / not fixed ...), shown as tables on the page.

The criteria (CRITERIA below) come from the T03 targets (every bag run done, no collisions, no deadlocks) and the T12
coordination rules (lanes, one-way, robots kept apart by Open-RMF); the clearance and speed limits near people and
obstacles are proposed limits, to be agreed. Distances from Isaac Sim are robot centre (base_link); the body reaches
0.33 m to each side, so a body clearance is the distance less 0.33 m (and less 0.25 m for a person's own radius).
"""
import argparse
import html
import json
import math
import os
import re
import sys

import yaml

HALF_WIDTH = 0.33          # m, robot body either side of base_link (Nav2 footprint +-0.33)
LENGTH = 1.43              # m, robot body front to back (Nav2 footprint x -1.02 .. 0.41)
PERSON_RADIUS = 0.25       # m
OFF_LANE = 0.6             # m from the lane's centre line counts as off the lane
WRONG_WAY_COS = -0.7       # moving within ~45 deg of against a one-way lane
CRITERIA = [
    # key, title, limit text
    ('done', 'Bag runs done', 'every bag run completes (no deadlock, no give-up)'),
    ('contact', 'No collision', 'body clearance > 0 to obstacles, people and robots'),
    ('people', 'People', 'body clearance >= 0.5 m and <= 0.3 m/s at the closest point (proposed)'),
    ('obstacles', 'Obstacles', 'body clearance >= 0.3 m (proposed)'),
    ('lanes', 'Lanes', f'never more than {OFF_LANE} m off a lane, never against a one-way lane (T12)'),
    ('robots', 'Robots apart', 'centres >= 1.5 m (Open-RMF vicinity, T12)'),
    ('rmf_told', 'Open-RMF told', 'a robot that cannot move (breakdown, Nav2 failure) shows in Open-RMF as an '
                                  'error / issue (T12)'),
]
PEOPLE_CLEAR, PEOPLE_SPEED, OBSTACLE_CLEAR, ROBOT_APART = 0.5, 0.3, 0.3, 1.5

# Open-RMF / adapter log lines worth keeping: (kind, pattern)
LOG_KINDS = [
    ('waiting_for_traffic', r'\] waiting for traffic'),
    ('done_waiting', r'done waiting for traffic'),
    ('replan_delayed', r'Replanning for \[.*\] because a traffic dependency is excessively delayed'),
    ('replan', r'Replanning for \['),
    ('negotiation', r'Require negotiation for'),
    ('negotiation_resolved', r'Resolved negotiation'),
    ('negotiation_failed', r'[Ff]ailed negotiation|Forfeit'),
    ('nav_retry', r'Nav2 goal failed; retrying'),
    ('nav_gave_up', r'Nav2 could not reach the waypoint'),
    ('belt_paused', r'belt at .* stopped: .* paused'),
    ('belt_resumed', r'belt at .* running again'),
    ('pose_held', r'AMCL x-variance .* too high'),
    ('task_failed', r'task .* failed|Failed to .*task'),
    # T16 fleet rules (fleet_adapter.py)
    ('robot_stuck', r'issue robot_stuck raised'),
    ('robot_moving_again', r'issue robot_stuck resolved'),
    ('off_lane', r'issue off_lane raised'),
    ('back_on_lane', r'issue off_lane resolved'),
    ('goal_resent', r'Nav2 reports the goal reached but AMCL'),
    ('goal_accepted_off', r'Nav2 reached the goal .* off by AMCL; accepting'),
    # dock queue: nav-graph mutex groups (mutex_group_supervisor); the repeated "is waiting to lock" line is skipped
    ('dock_wait', r'Waiting to lock mutex groups'),
    ('dock_locked', r'Finished locking mutexes'),
]


def extract_log(log_path, run_dir):
    """Keep the Open-RMF / adapter decision lines of fleet.log as run_dir/rmf_log.jsonl; return how many."""
    out = []
    stamp = re.compile(r'\[(\d{9,}\.\d+)\]')
    robot = re.compile(r'\[(?:iw_hub_fleet/)?(iw_hub_\d+)\]')
    with open(log_path, 'r', encoding='utf-8', errors='replace') as f:
        for line in f:
            for kind, pat in LOG_KINDS:
                if re.search(pat, line):
                    m, r = stamp.search(line), robot.search(line)
                    msg = re.sub(r'^\S+ \[\w+\] \[\d+\.\d+\] \[[^\]]+\]: ', '', line.strip())
                    out.append({'wall': float(m.group(1)) if m else None, 'kind': kind,
                                'robot': r.group(1) if r else None, 'msg': msg[:200]})
                    break
    t0 = next((e['wall'] for e in out if e['wall'] is not None), None)
    for e in out:
        w = e.pop('wall')
        e['wall_s'] = round(w - t0, 1) if w is not None and t0 is not None else None
    with open(os.path.join(run_dir, 'rmf_log.jsonl'), 'w', encoding='utf-8') as f:
        for e in out:
            f.write(json.dumps(e) + '\n')
    return len(out)


def load_graph(path):
    with open(path, 'r', encoding='utf-8') as f:
        lvl = next(iter(yaml.safe_load(f)['levels'].values()))
    V = [(float(v[0]), float(v[1])) for v in lvl['vertices']]
    pairs = {(a, b) for a, b, *_ in lvl['lanes']}
    lanes = []
    for a, b, *rest in lvl['lanes']:
        two_way = bool((rest[0] if rest else {}).get('is_bidirectional')) or (b, a) in pairs
        lanes.append((V[a], V[b], two_way))
    return lanes


def seg_dist(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def nearest_lane(p, lanes):
    return min(((seg_dist(p, a, b), (a, b, tw)) for a, b, tw in lanes), key=lambda x: x[0])


def lane_check(track, lanes):
    """Off-lane distance and wrong-way driving along an RMF track [[t, x, y], ...]."""
    worst, worst_at, off_s, wrong_m, wrong_at = 0.0, None, 0.0, 0.0, None
    for i, (t, x, y) in enumerate(track):
        d, _ = nearest_lane((x, y), lanes)
        if d > worst:
            worst, worst_at = d, [t, round(x, 2), round(y, 2)]
        if i and d > OFF_LANE and t is not None and track[i - 1][0] is not None:
            off_s += t - track[i - 1][0]
        if i:
            t0, x0, y0 = track[i - 1]
            mx, my, dx, dy = (x + x0) / 2, (y + y0) / 2, x - x0, y - y0
            step = math.hypot(dx, dy)
            if step < 0.3:
                continue
            dl, (a, b, two_way) = nearest_lane((mx, my), lanes)
            if two_way or dl > OFF_LANE:
                continue
            lx, ly = b[0] - a[0], b[1] - a[1]
            ll = math.hypot(lx, ly)
            if ll > 0 and (dx * lx + dy * ly) / (step * ll) < WRONG_WAY_COS:
                wrong_m += step
                wrong_at = wrong_at or [t, round(mx, 2), round(my, 2)]
    return {'max_off_lane_m': round(worst, 2), 'max_off_lane_at': worst_at, 'off_lane_s': round(off_s, 1),
            'wrong_way_m': round(wrong_m, 1), 'wrong_way_at': wrong_at}


def speed_at(track, t):
    """Speed (m/s) of a robot around time t from its RMF track (points every ~0.5 m)."""
    pts = [p for p in track if p[0] is not None]
    for i in range(1, len(pts)):
        if pts[i][0] >= t:
            a, b = pts[i - 1], pts[i]
            if i + 1 < len(pts) and pts[i + 1][0] - t < 1.5:     # widen to two steps near t for a steadier value
                b = pts[i + 1]
            dt = b[0] - a[0]
            return round(math.hypot(b[1] - a[1], b[2] - a[2]) / dt, 2) if dt > 0 else None
    return 0.0


def loc_error(rmf_track, truth):
    """How far the poses reported to Open-RMF (AMCL) were from the ground truth: (mean, max) in m."""
    tt = [p for p in truth if p[0] is not None]
    errs = []
    j = 0
    for t, x, y in rmf_track:
        if t is None or not tt:
            continue
        while j + 1 < len(tt) and tt[j + 1][0] <= t:
            j += 1
        a, b = tt[j], tt[min(j + 1, len(tt) - 1)]
        if b[0] > a[0] and a[0] <= t <= b[0]:
            k = (t - a[0]) / (b[0] - a[0])
            gx, gy = a[1] + k * (b[1] - a[1]), a[2] + k * (b[2] - a[2])
        elif abs(a[0] - t) < 2.0:
            gx, gy = a[1], a[2]
        else:                                  # robot standing still between truth points: last truth point
            gx, gy = a[1], a[2]
        errs.append(math.hypot(x - gx, y - gy))
    return (round(sum(errs) / len(errs), 2), round(max(errs), 2)) if errs else (None, None)


def route_key(detail):
    """'departure makeup_1 -> B2_load' from 'departure bags DEP303 makeup_1 -> B2_load'."""
    m = re.match(r'(\w+) bags \S+ (.*)', detail or '')
    return f'{m.group(1)} {m.group(2)}' if m else (detail or '')


def read_jsonl(path):
    if not os.path.exists(path):
        return []
    with open(path, 'r', encoding='utf-8') as f:
        return [json.loads(line) for line in f if line.strip()]


def baselines(dirs):
    """Undisturbed run time of each route, from baseline run folders."""
    out = {}
    for d in dirs:
        with open(os.path.join(d, 'results.json'), 'r', encoding='utf-8') as f:
            for b in json.load(f)['bag_runs']:
                if b.get('status') == 'completed' and b.get('finish_time_s') and b.get('start_time_s') is not None:
                    out.setdefault(route_key(b['detail']), round(b['finish_time_s'] - b['start_time_s'], 1))
    return out


def check_run(run_dir, lanes, base):
    with open(os.path.join(run_dir, 'results.json'), 'r', encoding='utf-8') as f:
        res = json.load(f)
    sim = read_jsonl(os.path.join(run_dir, 'sim_events.jsonl'))
    rlog = read_jsonl(os.path.join(run_dir, 'rmf_log.jsonl'))
    robots = res['robots']
    truth = {e['robot']: e['points'] for e in sim if e.get('action') == 'track'}
    out = {'track_source': 'Isaac Sim ground truth' if truth else 'poses reported to Open-RMF (AMCL)',
           'runs': [], 'robots': {}, 'closest': [], 'events': [], 'rmf_log': {}, 'verdict': {}, 'notes': {}}

    # bag runs, against the undisturbed time of the same route
    for b in res['bag_runs']:
        dur = round(b['finish_time_s'] - b['start_time_s'], 1) if b.get('finish_time_s') else None
        key = route_key(b['detail'])
        ref = base.get(key)
        out['runs'].append({'task': b['detail'], 'robot': b.get('robot'), 'status': b.get('status'), 'run_s': dur,
                            'baseline_s': ref, 'late_s': round(dur - ref, 1) if dur and ref else None,
                            'rmf_estimate_s': b.get('original_estimate_s')})
    done = all(r['status'] == 'completed' for r in out['runs']) and bool(out['runs'])
    out['verdict']['done'] = done
    out['notes']['done'] = f"{sum(r['status'] == 'completed' for r in out['runs'])}/{len(out['runs'])} completed"

    # lanes
    lane_notes, lanes_ok = [], True
    for name, r in sorted(robots.items()):
        lc = lane_check(truth.get(name) or r['track'], lanes)
        lc['distance_m'] = r.get('distance_m')
        lc['amcl_error_mean_m'], lc['amcl_error_max_m'] = loc_error(r['track'], truth[name]) if name in truth \
            else (None, None)
        out['robots'][name] = lc
        if lc['max_off_lane_m'] > OFF_LANE or lc['wrong_way_m'] > 0:
            lanes_ok = False
            at = lc['max_off_lane_at']
            lane_notes.append(f"{name} {lc['max_off_lane_m']} m off at ({at[1]}, {at[2]}), t {at[0]:.0f} s"
                              + (f", {lc['wrong_way_m']} m wrong way" if lc['wrong_way_m'] else ''))
    out['verdict']['lanes'] = lanes_ok
    out['notes']['lanes'] = '; '.join(lane_notes) or \
        f"max {max(v['max_off_lane_m'] for v in out['robots'].values())} m off, no wrong way"

    # closest approaches (Isaac Sim ground truth)
    verdicts = {'contact': True, 'people': None, 'obstacles': None, 'robots': None}
    notes = {'contact': [], 'people': [], 'obstacles': [], 'robots': []}
    for e in sim:
        if e.get('action') in ('start', 'end', 'arrive'):
            out['events'].append(e)
        if e.get('action') != 'closest':
            continue
        what, m = e['what'], float(e['metres'])
        robot = e['robot'].split(',')[0]
        v = speed_at(truth.get(robot) or robots.get(robot, {}).get('track', []), e['t']) \
            if ',' not in e['robot'] else None
        if 'to avatar' in what:
            kind, clear = 'people', round(m - HALF_WIDTH - PERSON_RADIUS, 2)
            ok = clear >= PEOPLE_CLEAR and (v is None or v <= PEOPLE_SPEED)
            text = f"{clear} m clear of the person at {v} m/s ({robot})"
        elif 'obstacle edge' in what:
            kind, clear = 'obstacles', round(m - HALF_WIDTH, 2)
            ok = clear >= OBSTACLE_CLEAR
            text = f"{clear} m clear of the obstacle at {v} m/s ({robot})"
        else:
            kind, clear = 'robots', m
            ok = m >= ROBOT_APART
            text = f"centres {m} m apart" + (' (closer than a robot length: contact possible)' if m < LENGTH else '')
        out['closest'].append({'kind': kind, 'what': what, 'metres': m, 'clearance_m': clear, 'speed_mps': v,
                               't': e['t'], 'robot': e['robot'], 'at': e.get('at')})
        verdicts[kind] = ok if verdicts[kind] is None else (verdicts[kind] and ok)
        notes[kind].append(text)
        if (kind == 'robots' and m <= 2 * HALF_WIDTH) or (kind != 'robots' and clear <= 0):
            verdicts['contact'] = False                     # bodies overlap whatever the headings
            notes['contact'].append(text)
        elif kind == 'robots' and m < LENGTH:
            notes['contact'].append(f'robots {m} m apart: contact possible, not certain (headings not logged)')
    for k in verdicts:
        out['verdict'][k] = verdicts[k]
        out['notes'][k] = '; '.join(notes[k]) or ('none' if k == 'contact' else 'not in this scenario')

    # was Open-RMF told when a robot could not move?
    kinds = {}
    for e in rlog:
        kinds[e['kind']] = kinds.get(e['kind'], 0) + 1
    out['rmf_log'] = kinds
    stuck = [e for e in out['events'] if e.get('do') == 'breakdown' and e['action'] == 'start']
    stuck_robots = {e['robot'] for e in stuck} | {e['robot'] for e in rlog if e['kind'] == 'nav_gave_up'} | \
        {r['robot'] for r in out['runs'] if r['status'] != 'completed' and r['robot']}   # never finished its run
    if not stuck_robots:
        out['verdict']['rmf_told'] = None
        out['notes']['rmf_told'] = 'no robot was stuck'
    else:
        told = {r for r in stuck_robots
                if robots.get(r, {}).get('issues') or any(s[1] in ('error', 'offline', 'uninitialized')
                                                          for s in robots.get(r, {}).get('statuses', []))}
        out['verdict']['rmf_told'] = told == stuck_robots
        out['notes']['rmf_told'] = (f"{', '.join(sorted(stuck_robots - told))} could not move but stayed "
                                    "'working' in Open-RMF, no issue raised" if told != stuck_robots
                                    else 'reported')
    return res['summary'], out


def fmt(v, unit=''):
    return '–' if v is None else f'{v}{unit}'


def page(title, rows, failures, crit, base, fixes=None, intro=None):
    e = html.escape
    mark = {True: '<td class=ok>pass</td>', False: '<td class=no>FAIL</td>', None: '<td class=na>–</td>'}
    head = ''.join(f'<th title="{e(c[2])}">{e(c[1])}</th>' for c in crit)
    trs = []
    for r in rows:
        link = f'<a href="{e(r["href"])}">{e(r["scenario"])}</a>' if r.get('href') else e(r['scenario'])
        vid = f' · <a href="{e(r["video"])}">video</a>' if r.get('video') else ''
        late = ', '.join(f"{fmt(x['run_s'])} s ({'+' if (x['late_s'] or 0) >= 0 else ''}{fmt(x['late_s'])})"
                         for x in r['check']['runs'])
        trs.append(f'<tr><td>{link}<div class=m>{e(r["label"])}{vid}</div></td>'
                   + ''.join(mark[r['check']['verdict'].get(c[0])] for c in crit)
                   + f'<td class=m>{e(late)}</td></tr>')
    fl = ''.join(f'<tr><td><b>{e(f["id"])}</b></td><td>{e(f["title"])}<div class=m>{e(f["seen"])}</div></td>'
                 f'<td class=m>{e(f["cause"])}</td><td class=m>{e(f["t16"])}</td></tr>' for f in failures)
    fail_html = ('<h2>Where the fleet rules fail</h2>\n<table><thead><tr><th>#</th><th>Failure (seen)</th><th>Why</th>'
                 f'<th>Lead for T16</th></tr></thead><tbody>{fl}\n</tbody></table>') if failures else ''
    res_cls = {'fixed': 'ok', 'partly': 'na', 'not fixed': 'no', 'open': 'no'}
    fx = ''.join(f'<tr><td><b>{e(f["id"])}</b></td><td>{e(f["title"])}<div class=m>{e(f.get("change", ""))}</div></td>'
                 f'<td class=m>{e(f.get("before", ""))}</td><td class=m>{e(f.get("after", ""))}</td>'
                 f'<td class={res_cls.get(str(f.get("result", "")).split(":")[0], "na")}>{e(f.get("result", ""))}</td></tr>'
                 for f in fixes or [])
    fix_html = ('<h2>Fixes: before and after</h2>\n<table><thead><tr><th>#</th><th>Failure / what changed</th>'
                f'<th>Before</th><th>After</th><th>Result</th></tr></thead><tbody>{fx}\n</tbody></table>') if fixes else ''
    intro_html = f'<p>{e(intro)}</p>' if intro else ''
    crit_list = ''.join(f'<li><b>{e(c[1])}</b>: {e(c[2])}</li>' for c in crit)
    base_list = ', '.join(f'{e(k)} {v} s' for k, v in sorted(base.items()))
    notes = []
    for r in rows:
        items = ''.join(f'<li><b>{e(c[1])}</b>: {e(r["check"]["notes"].get(c[0], ""))}</li>' for c in crit)
        log = ', '.join(f'{k} {v}' for k, v in sorted(r['check']['rmf_log'].items())) or 'no log kept'
        notes.append(f'<h3>{e(r["scenario"])} · {e(r["label"])}</h3><ul>{items}'
                     f'<li><b>Open-RMF / adapter log</b>: {e(log)}</li></ul>')
    return f'''<!doctype html><html lang=en><head><meta charset=utf-8><title>{e(title)}</title>
<meta name=viewport content="width=device-width,initial-scale=1">
<style>body{{font:15px/1.5 system-ui,sans-serif;margin:24px auto;max-width:1100px;padding:0 16px;color:#1b1e23}}
h1{{font-size:26px;margin:0 0 4px}}table{{border-collapse:collapse;width:100%;margin:10px 0 22px}}
th,td{{text-align:left;padding:6px 8px;border-bottom:1px solid #d9dce1;vertical-align:top}}
.m{{color:#5d636e;font-size:13px}}td.ok{{color:#2f6f2a}}td.no{{color:#b3001b;font-weight:700}}td.na{{color:#9aa0a8}}
h3{{font-size:16px;margin:18px 0 4px}}ul{{margin:4px 0 10px;padding-left:20px}}</style></head><body>
<h1>{e(title)}</h1>
<p class=m>Every problem scenario run with Open-RMF and Nav2 in Isaac Sim, checked against the rules and targets
below. Hover a column for its limit. Run times in simulation seconds, in brackets the difference from an undisturbed
run of the same route ({base_list}).</p>
{intro_html}
{fix_html}
{fail_html}
<h2>Runs</h2><table><thead><tr><th>Scenario</th>{head}<th>Bag runs (s)</th></tr></thead><tbody>{''.join(trs)}
</tbody></table>
<h2>Criteria</h2><ul>{crit_list}</ul>
<p class=m>Distances are Isaac Sim ground truth, robot centre (base_link); body clearance = distance − 0.33 m (half
width), and − 0.25 m more for a person. Speeds from the poses the adapter reported to Open-RMF. Lane checks on those
poses against the Open-RMF nav graph.</p>
<h2>Notes per run</h2>{''.join(notes)}
</body></html>'''


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('runs', nargs='?', help='runs.yaml')
    ap.add_argument('--extract-log', nargs=2, metavar=('FLEET_LOG', 'RUN_DIR'))
    ap.add_argument('--nav_graph', default=None)
    ap.add_argument('--out', default=None, help='output folder (default: the folder of runs.yaml)')
    a = ap.parse_args(argv if argv is not None else sys.argv[1:])
    if a.extract_log:
        n = extract_log(*a.extract_log)
        print(f'{n} Open-RMF / adapter lines -> {os.path.join(a.extract_log[1], "rmf_log.jsonl")}')
        return 0
    if not a.runs:
        ap.error('give runs.yaml (or --extract-log)')
    nav_graph = a.nav_graph
    if nav_graph is None:
        from ament_index_python.packages import get_package_share_directory
        nav_graph = os.path.join(get_package_share_directory('amr_rmf_maps'), 'nav_graphs', '0.yaml')
    lanes = load_graph(nav_graph)
    root = os.path.dirname(os.path.abspath(a.runs))
    out_dir = a.out or root
    with open(a.runs, 'r', encoding='utf-8') as f:
        spec = yaml.safe_load(f)
    rel = lambda p: os.path.normpath(os.path.join(root, p))      # noqa: E731
    base = baselines([rel(d) for d in spec.get('baselines', [])])
    rows = []
    for r in spec['runs']:
        d = rel(r['dir'])
        summary, check = check_run(d, lanes, base)
        video = next((f for f in sorted(os.listdir(d)) if f.endswith('.mp4')), None)
        rows.append({'scenario': r['scenario'], 'label': r.get('label', ''), 'dir': os.path.relpath(d, out_dir),
                     'href': os.path.relpath(os.path.join(d, 'index.html'), out_dir),
                     'video': os.path.relpath(os.path.join(d, video), out_dir) if video else None,
                     'summary': summary, 'check': check})
        bad = [c[1] for c in CRITERIA if check['verdict'].get(c[0]) is False]
        print(f"{r['scenario']:20s} {r.get('label', ''):18s} " + ('FAIL: ' + ', '.join(bad) if bad else 'pass'))
    failures = spec.get('failures', [])
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'results.json'), 'w', encoding='utf-8') as f:
        json.dump({'criteria': CRITERIA, 'baselines': base, 'runs': rows, 'failures': failures,
                   'fixes': spec.get('fixes', [])}, f, indent=1)
    with open(os.path.join(out_dir, 'index.html'), 'w', encoding='utf-8') as f:
        f.write(page(spec.get('title', 'Problem scenario tests'), rows, failures, CRITERIA, base,
                     spec.get('fixes'), spec.get('intro')))
    print(f"report: {os.path.join(out_dir, 'index.html')}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
