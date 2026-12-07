#!/usr/bin/env python3
"""Export the airport and the recorded runs for the dashboard (runs before `npm run dev` / `npm run build`).

    python3 scripts/export_data.py            # from src/amr-fleet-dashboard

Writes into public/ (generated, not in git):
  data/airport.json   the Open-RMF nav graph (amr_rmf_maps/nav_graphs/0.yaml): vertices, lanes, stands, docks,
                      bays; world metres = Isaac Sim / map frame
  data/map.png        the SLAM map's walls and obstacles (amr_navigation/maps/airport_v5), drawn under the graph
  runs/index.json     every recorded run found under docs/results (results.json from fleet_monitor)
  runs/<id>.json      one run for replay: robot tracks (Isaac Sim ground truth when the run logged it, else the
                      poses Open-RMF got), Open-RMF statuses and issues, bag runs with their phases, scenario events
"""
import glob
import json
import os
import re
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DASH = os.path.dirname(HERE)
SRC = os.path.dirname(DASH)
WS = os.path.dirname(SRC)
NAV_GRAPH = os.path.join(SRC, 'amr_rmf_maps', 'nav_graphs', '0.yaml')
LAYOUT = os.path.join(SRC, 'amr_rmf_maps', 'config', 'airside_layout.yaml')
MAP_YAML = os.path.join(SRC, 'amr_navigation', 'maps', 'airport_v5.yaml')
FLEET = os.path.join(SRC, 'amr_fleet_adapter', 'config', 'fleet_config.yaml')
NAV2 = os.path.join(SRC, 'amr_navigation', 'config', 'nav2_template.yaml')
RESULTS = os.path.join(WS, 'docs', 'results')
OUT = os.path.join(DASH, 'public')


def airport():
    g = yaml.safe_load(open(NAV_GRAPH))
    layout = yaml.safe_load(open(LAYOUT))
    fleet = yaml.safe_load(open(FLEET))
    lv = g['levels'][layout.get('level', 'L1')]
    verts = []
    for x, y, p in lv['vertices']:
        verts.append({'x': round(x, 2), 'y': round(y, 2), 'name': p.get('name') or '',
                      'charger': bool(p.get('is_charger')), 'park': bool(p.get('is_parking_spot')),
                      'hold': bool(p.get('is_holding_point')), 'mutex': p.get('mutex') or ''})
    lanes = []
    for a, b, p in lv['lanes']:
        lanes.append({'a': a, 'b': b, 'two_way': bool(p.get('is_bidirectional')),
                      'speed': float(p.get('speed_limit') or 0.0), 'mutex': p.get('mutex') or ''})
    rmf, ad = fleet['rmf_fleet'], fleet['adapter']
    nav2 = open(NAV2).read()                       # a template with <robot> placeholders: read the two numbers

    def nav2_num(key, default):
        m = re.search(rf'^\s*{key}:\s*([0-9.]+)', nav2, re.M)
        return float(m.group(1)) if m else default
    return {
        'source': 'amr_rmf_maps/nav_graphs/0.yaml',
        'vertices': verts, 'lanes': lanes,
        'stands': layout['stands'],
        'lane1_y': layout['lane1_y'], 'lane2_y': layout['lane2_y'],
        'fleet': {
            'speed': rmf['limits']['linear'][0], 'accel': rmf['limits']['linear'][1],
            'turn': rmf['limits']['angular'][0], 'vicinity': rmf['profile']['vicinity'],
            'footprint': rmf['profile']['footprint'],
            'recharge_threshold': rmf['recharge_threshold'],
            'load_s': ad['action_durations']['load'], 'unload_s': ad['action_durations']['unload'],
            'battery': ad['battery_sim'],
            # what Nav2 drives (the simulation of the planned fleet uses these; Open-RMF plans with the limits)
            'drive_speed': nav2_num('desired_linear_vel', 0.6),
            'turn_rate': nav2_num('rotate_to_heading_angular_vel', 0.6),
        },
    }


def map_png(path):
    """Walls / obstacles of the SLAM map as a transparent PNG (one pixel = 0.2 m); returns its placement."""
    from PIL import Image
    m = yaml.safe_load(open(MAP_YAML))
    im = Image.open(os.path.join(os.path.dirname(MAP_YAML), m['image'])).convert('L')
    res = float(m['resolution'])
    w, h = im.size
    k = 2
    small = im.resize((w // k, h // k), Image.Resampling.BOX)    # mean: any wall pixel darkens the cell
    alpha = small.point(lambda v: 0 if v > 245 else min(255, int((255 - v) * 1.6)))
    rgba = Image.new('RGBA', small.size, (196, 203, 212, 0))
    rgba.putalpha(alpha)
    rgba.save(path, optimize=True)
    ox, oy = m['origin'][0], m['origin'][1]
    return {'image': 'map.png', 'x0': ox, 'y0': oy, 'x1': ox + w * res, 'y1': oy + h * res}


def parse_issue(s):
    try:
        d = json.loads(s) if isinstance(s, str) else s
        return {'category': d.get('category', ''), 'detail': d.get('detail', {})}
    except (ValueError, AttributeError):
        return {'category': str(s)[:60], 'detail': {}}


def run(dirpath):
    d = json.load(open(os.path.join(dirpath, 'results.json')))
    truth = {}
    sim_ev = os.path.join(dirpath, 'sim_events.jsonl')
    sim_lines = []
    if os.path.exists(sim_ev):
        for line in open(sim_ev):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            if e.get('action') == 'track' and e.get('points'):
                truth[e['robot']] = e['points']
            else:
                sim_lines.append(e)
    robots = {}
    for name, r in sorted(d.get('robots', {}).items(), key=lambda kv: int(kv[0].rsplit('_', 1)[-1])):
        track = truth.get(name) or r.get('track') or []
        robots[name] = {
            'track': [[round(t, 2), round(x, 2), round(y, 2)] for t, x, y in track if t is not None],
            'truth': name in truth,
            'statuses': r.get('statuses', []),
            'issues': [parse_issue(i) for i in r.get('issues', [])],
            'distance_m': r.get('distance_m'),
            'battery_start': r.get('battery_start'), 'battery_end': r.get('battery'),
        }
    runs = []
    for b in d.get('bag_runs', []):
        phases = []
        for ph in b.get('phases', []):
            try:
                steps = json.loads(ph.get('detail') or '[]')
                where = next((s['category'].split('place:')[1].rstrip(']') for s in steps
                              if 'Go to' in s.get('category', '')), '')
            except (ValueError, IndexError, AttributeError):
                where = ''
            phases.append({'start': ph.get('start_s'), 'finish': ph.get('finish_s'), 'to': where})
        runs.append({'id': b['id'], 'robot': b.get('robot'), 'detail': b.get('detail', ''),
                     'kind': 'arr' if 'arrival' in b.get('category', '') + b.get('detail', '') else 'dep',
                     'status': b.get('status'), 'start': b.get('start_time_s') or b.get('underway_s'),
                     'finish': b.get('finish_time_s'), 'estimate': b.get('original_estimate_s'),
                     'duration': b.get('duration_s'), 'phases': phases, 'labels': b.get('labels', [])})
    events = [e for e in d.get('events', []) if e.get('action') != 'track']
    known = {(e.get('t'), e.get('detail')) for e in events}
    events += [e for e in sim_lines if (e.get('t'), e.get('detail')) not in known]
    events = [{'t': e.get('t'), 'action': e.get('action'), 'detail': e.get('detail') or e.get('what') or '',
               'robot': e.get('robot'), 'at': e.get('at'), 'metres': e.get('metres')} for e in events]
    events.sort(key=lambda e: (e['t'] is None, e['t'] or 0))
    s = d.get('summary', {})
    keep = ('bag_runs', 'completed', 'mean_run_s', 'distance_m', 'robots', 'min_separation_m',
            'min_separation_pair', 'min_separation_at_s', 'sim_duration_s', 'real_time_factor', 'started',
            'title', 'description')
    return {'summary': {k: s.get(k) for k in keep}, 'robots': robots, 'bag_runs': runs, 'events': events}


def report_checks():
    """Each run's verdict from the scenario_check reports (T15, T16): run dir -> {report, label, verdict, notes, late}.

    A run listed in several reports keeps the latest report's entry (T14 runs are listed again in T15)."""
    out = {}
    for rep in sorted(glob.glob(os.path.join(RESULTS, '*', 'results.json'))):
        try:
            d = json.load(open(rep))
        except (ValueError, OSError):
            continue
        if not isinstance(d, dict) or 'runs' not in d or 'criteria' not in d:
            continue                                        # a run's own results.json, not a report
        base = os.path.dirname(rep)
        for row in d['runs']:
            if not row.get('dir') or 'check' not in row:
                continue
            c = row['check']
            out[os.path.normpath(os.path.join(base, row['dir']))] = {
                'report': os.path.basename(base), 'scenario': row.get('scenario'), 'label': row.get('label'),
                'verdict': c.get('verdict', {}), 'notes': c.get('notes', {}),
                'late': [x.get('late_s') for x in c.get('runs', [])]}
        out['_criteria'] = [{'key': k, 'title': t, 'limit': lim} for k, t, lim in d['criteria']]
    return out


def main():
    os.makedirs(os.path.join(OUT, 'data'), exist_ok=True)
    os.makedirs(os.path.join(OUT, 'runs'), exist_ok=True)
    a = airport()
    a['map'] = map_png(os.path.join(OUT, 'data', 'map.png'))
    json.dump(a, open(os.path.join(OUT, 'data', 'airport.json'), 'w'), separators=(',', ':'))
    print(f"airport: {len(a['vertices'])} vertices, {len(a['lanes'])} lanes -> public/data/")

    checks = report_checks()
    index = []
    for res in sorted(glob.glob(os.path.join(RESULTS, '**', 'results.json'), recursive=True)):
        dirpath = os.path.dirname(res)
        rel = os.path.relpath(dirpath, RESULTS)
        if rel.startswith('t11_') or os.sep + 'logs' in os.sep + rel:
            continue                      # T11 runs predate Open-RMF (no bag runs); skip raw logs
        try:
            r = run(dirpath)
        except (ValueError, KeyError, OSError, AttributeError, TypeError) as e:
            print(f'  skip {rel}: {e}', file=sys.stderr)
            continue
        if not r['bag_runs'] or not any(v['track'] for v in r['robots'].values()):
            continue
        rid = rel.replace(os.sep, '__')
        json.dump(r, open(os.path.join(OUT, 'runs', rid + '.json'), 'w'), separators=(',', ':'))
        s = r['summary']
        task = rel.split(os.sep)[0].split('_')[0].upper()
        truth_close = next((e['metres'] for e in r['events'] if e['action'] == 'closest'
                            and str(e.get('detail', '')).startswith('robots') and e.get('metres') is not None), None)
        index.append({'id': rid, 'task': task, 'name': rel.split(os.sep)[-1] if os.sep in rel else rel,
                      'title': s.get('title') or rel, 'started': s.get('started'),
                      'bag_runs': s.get('bag_runs'), 'completed': s.get('completed'),
                      'min_separation_m': s.get('min_separation_m'), 'closest_truth_m': truth_close,
                      'sim_duration_s': s.get('sim_duration_s'), 'real_time_factor': s.get('real_time_factor'),
                      'distance_m': s.get('distance_m'),
                      'truth': any(v['truth'] for v in r['robots'].values()),
                      'runs': [{'robot': b['robot'], 'kind': b['kind'], 'status': b['status'],
                                'route': b['detail'].split(' ', 3)[-1] if b['detail'] else '',
                                'duration': b['duration'], 'estimate': b['estimate']} for b in r['bag_runs']],
                      'checks': checks.get(os.path.normpath(dirpath))})
    index.sort(key=lambda i: (i['task'], i['name']), reverse=False)
    json.dump(index, open(os.path.join(OUT, 'runs', 'index.json'), 'w'), indent=1)
    json.dump({'criteria': checks.get('_criteria', [])}, open(os.path.join(OUT, 'runs', 'criteria.json'), 'w'), indent=1)
    print(f'runs: {len(index)} recorded runs -> public/runs/')


if __name__ == '__main__':
    main()
