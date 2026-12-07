"""Record what Open-RMF does with the fleet: task states, robot tracks, battery, closest approach; write a report.

  ros2 run amr_fleet_tasks fleet_monitor --out docs/results/t13_rmf              # until Ctrl-C
  ros2 run amr_fleet_tasks fleet_monitor --out /tmp/run --tasks 2 --timeout 3600  # stop when 2 bag runs are done
  ros2 run amr_fleet_tasks fleet_monitor --out /tmp/run --rebuild                  # report again from results.json

The fleet adapter (and the task dispatcher) stream their state to an RMF API server over a websocket when started
with a server URI. This monitor is that server, in its smallest form: start it first, then the fleet with
  ros2 launch amr_fleet_bringup fleet_bringup.launch.py server_uri:=ws://localhost:7878
It writes <out>/results.json (every task with its status changes and phase times, every robot's track, distance,
battery, closest approach between robots) and <out>/index.html (the same as tables and tracks on the nav graph).
Times are simulation seconds (RMF runs on Isaac Sim's /clock).

Live view (T19): with --live-port (default 7879; 0 = off) the monitor also serves the fleet's current state to
browsers: the dashboard (src/amr-fleet-dashboard, source "Live") connects to ws://localhost:7879 and gets a snapshot
twice a second: every robot's pose, battery, status and issues, and the bag runs with their phases.

Problem scenarios (T14): --events reads the JSON-lines logs of the Isaac Sim bridge (--scenario-log) and of
scenario_runner (--log), and the report adds the scenario's events (also marked on the map) and the closest any robot
came to an obstacle, avatar or other robot (ground truth from Isaac Sim). --title sets the report's heading.
"""
import argparse
import base64
import hashlib
import html
import json
import math
import os
import re
import signal
import socket
import struct
import sys
import threading
import time

import yaml

GUID = b'258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
TERMINAL = {'completed', 'failed', 'canceled', 'killed', 'skipped'}


class WebsocketServer(threading.Thread):
    """Minimal RFC 6455 server (text frames, ping/pong, close); calls on_message(str) for every message."""

    def __init__(self, port, on_message):
        super().__init__(daemon=True)
        self.port, self.on_message = port, on_message
        self.clients = 0

    def run(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(('0.0.0.0', self.port))
        srv.listen(8)
        while True:
            conn, _ = srv.accept()
            threading.Thread(target=self._client, args=(conn,), daemon=True).start()

    def _client(self, conn):
        try:
            buf = b''
            while b'\r\n\r\n' not in buf:
                chunk = conn.recv(4096)
                if not chunk:
                    return
                buf += chunk
            head, buf = buf.split(b'\r\n\r\n', 1)
            key = re.search(rb'Sec-WebSocket-Key:\s*(\S+)', head, re.I)
            if key is None:
                conn.sendall(b'HTTP/1.1 400 Bad Request\r\n\r\n')
                return
            accept = base64.b64encode(hashlib.sha1(key.group(1) + GUID).digest())
            conn.sendall(b'HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                         b'Sec-WebSocket-Accept: ' + accept + b'\r\n\r\n')
            self.clients += 1

            def need(n):
                nonlocal buf
                while len(buf) < n:
                    chunk = conn.recv(1 << 16)
                    if not chunk:
                        raise EOFError
                    buf += chunk
                out, buf = buf[:n], buf[n:]
                return out

            message = bytearray()
            while True:
                b0, b1 = need(2)
                op, n = b0 & 0x0F, b1 & 0x7F
                if n == 126:
                    n = struct.unpack('>H', need(2))[0]
                elif n == 127:
                    n = struct.unpack('>Q', need(8))[0]
                mask = need(4) if b1 & 0x80 else b'\0\0\0\0'
                data = need(n)
                if n:
                    data = (int.from_bytes(data, 'big') ^ int.from_bytes((mask * (n // 4 + 1))[:n], 'big')
                            ).to_bytes(n, 'big')
                if op == 8:                                    # close
                    conn.sendall(b'\x88\x00')
                    return
                if op == 9:                                    # ping -> pong
                    conn.sendall(bytes([0x8A, len(data)]) + data if len(data) < 126 else b'\x8A\x00')
                    continue
                if op in (1, 2):
                    message = bytearray(data)
                elif op == 0:
                    message += data
                else:
                    continue
                if b0 & 0x80:                                  # final fragment
                    try:
                        self.on_message(message.decode('utf-8', 'replace'))
                    except Exception as e:  # noqa: BLE001  one bad message must not drop the connection
                        print(f'fleet_monitor: bad message: {e}', file=sys.stderr, flush=True)
        except (EOFError, ConnectionError, OSError):
            pass
        finally:
            conn.close()


class LiveServer(threading.Thread):
    """Pushes snapshot() as a JSON text frame to every connected browser, `rate` times a second (server to client
    frames are not masked). Clients only listen; a client that is gone is dropped on the next send."""

    def __init__(self, port, snapshot, rate=2.0):
        super().__init__(daemon=True)
        self.port, self.snapshot, self.period = port, snapshot, 1.0 / rate
        self.conns, self.lock = [], threading.Lock()
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)     # bound here, so a busy port is reported
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(('0.0.0.0', self.port))
        self.srv.listen(8)

    def run(self):
        threading.Thread(target=self._push, daemon=True).start()
        while True:
            conn, _ = self.srv.accept()
            threading.Thread(target=self._accept, args=(conn,), daemon=True).start()

    def _accept(self, conn):
        try:
            conn.settimeout(5.0)
            buf = b''
            while b'\r\n\r\n' not in buf:
                chunk = conn.recv(4096)
                if not chunk:
                    conn.close()
                    return
                buf += chunk
            key = re.search(rb'Sec-WebSocket-Key:\s*(\S+)', buf, re.I)
            if key is None:
                conn.sendall(b'HTTP/1.1 400 Bad Request\r\n\r\n')
                conn.close()
                return
            accept = base64.b64encode(hashlib.sha1(key.group(1) + GUID).digest())
            conn.sendall(b'HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                         b'Sec-WebSocket-Accept: ' + accept + b'\r\n\r\n')
            conn.settimeout(2.0)
            with self.lock:
                self.conns.append(conn)
        except OSError:
            conn.close()

    @staticmethod
    def frame(text):
        data = text.encode('utf-8')
        n = len(data)
        head = bytes([0x81, n]) if n < 126 else (bytes([0x81, 126]) + struct.pack('>H', n) if n < 65536
                                                 else bytes([0x81, 127]) + struct.pack('>Q', n))
        return head + data

    def _push(self):
        while True:
            time.sleep(self.period)
            with self.lock:
                conns = list(self.conns)
            if not conns:
                continue
            try:
                msg = self.frame(json.dumps(self.snapshot(), separators=(',', ':')))
            except Exception as e:  # noqa: BLE001  never stop the feed for one bad snapshot
                print(f'fleet_monitor: live snapshot failed: {e}', file=sys.stderr, flush=True)
                continue
            for c in conns:
                try:
                    c.sendall(msg)
                except OSError:
                    with self.lock:
                        if c in self.conns:
                            self.conns.remove(c)
                    c.close()


class Recorder:
    def __init__(self, nav_graph):
        self.lock = threading.Lock()
        self.tasks = {}          # id -> dict
        self.robots = {}         # name -> dict
        self.sim_ms = None       # latest robot state time seen (sim clock, ms)
        self.counts = {}
        self.started = time.strftime('%Y-%m-%d %H:%M')
        self.nav_graph = nav_graph
        self.event_files = []    # JSON-lines scenario logs (bridge --scenario-log, scenario_runner --log)
        self.events = None       # events of an earlier run (--rebuild without --events)
        self.title = 'Open-RMF fleet run'
        self.description = ''

    def read_events(self):
        if not self.event_files:
            return list(self.events or [])
        events = []
        for path in self.event_files:
            try:
                with open(path, 'r', encoding='utf-8') as f:
                    events += [json.loads(line) for line in f if line.strip()]
            except (OSError, ValueError):
                continue
        return sorted(events, key=lambda e: (e.get('t') is None, e.get('t') or 0.0))

    def t(self):
        return None if self.sim_ms is None else round(self.sim_ms / 1000.0, 1)

    def handle(self, raw):
        msg = json.loads(raw)
        kind, data = msg.get('type', '?'), msg.get('data', {})
        with self.lock:
            self.counts[kind] = self.counts.get(kind, 0) + 1
            if kind == 'fleet_state_update':
                self._fleet(data)
            elif kind == 'task_state_update':
                self._task(data)

    def _fleet(self, data):
        robots = data.get('robots') or {}
        for name, r in robots.items():
            loc = r.get('location') or {}
            if r.get('unix_millis_time'):
                self.sim_ms = max(self.sim_ms or 0, int(r['unix_millis_time']))
            if 'x' not in loc:
                continue
            rob = self.robots.setdefault(name, {'track': [], 'distance_m': 0.0, 'battery_start': r.get('battery'),
                                                'statuses': [], 'issues': []})
            p = (round(float(loc['x']), 2), round(float(loc['y']), 2))
            if not rob['track'] or math.dist(p, rob['track'][-1][1:]) >= 0.5:
                if rob['track']:
                    step = math.dist(p, rob['track'][-1][1:])
                    if step < 10.0:                        # ignore pose jumps (AMCL re-localisation)
                        rob['distance_m'] += step
                rob['track'].append([self.t(), p[0], p[1]])
            rob['pose'] = [p[0], p[1], round(float(loc.get('yaw', 0.0)), 2)]
            rob['battery'] = r.get('battery')
            st = r.get('status')
            if not rob['statuses'] or rob['statuses'][-1][1] != st:
                rob['statuses'].append([self.t(), st, r.get('task_id', '')])
            rob['task_id'] = r.get('task_id', '')
            for issue in r.get('issues') or []:
                key = json.dumps(issue, sort_keys=True)
                if key not in rob['issues']:
                    rob['issues'].append(key)

    def _task(self, s):
        booking = s.get('booking') or {}
        tid = booking.get('id') or s.get('id')
        if not tid:
            return
        task = self.tasks.setdefault(tid, {'id': tid, 'status_log': [], 'first_seen_s': self.t()})
        status = s.get('status', '')
        if not task['status_log'] or task['status_log'][-1][1] != status:
            task['status_log'].append([self.t(), status])
        assigned = s.get('assigned_to') or {}
        task.update({'category': s.get('category'), 'detail': s.get('detail') if isinstance(s.get('detail'), str)
                     else json.dumps(s.get('detail')), 'status': status, 'robot': assigned.get('name'),
                     'requester': booking.get('requester'), 'labels': booking.get('labels') or []})
        for key in ('unix_millis_start_time', 'unix_millis_finish_time', 'original_estimate_millis'):
            if s.get(key):
                task[key.replace('unix_millis_', '').replace('_millis', '') + '_s'] = round(s[key] / 1000.0, 1)
        phases = []
        for pid, ph in sorted((s.get('phases') or {}).items(), key=lambda kv: int(kv[0])):
            d = ph.get('detail') if isinstance(ph.get('detail'), str) else ''
            phases.append({'id': int(pid), 'category': ph.get('category'), 'detail': d,
                           'start_s': round(ph['unix_millis_start_time'] / 1000.0, 1)
                           if ph.get('unix_millis_start_time') else None,
                           'finish_s': round(ph['unix_millis_finish_time'] / 1000.0, 1)
                           if ph.get('unix_millis_finish_time') else None})
        if phases:
            task['phases'] = phases

    def snapshot(self):
        """The fleet now, for the live view: robots and bag runs, in simulation seconds."""
        with self.lock:
            robots = {n: {'pose': r.get('pose'), 'battery': r.get('battery'), 'status': (r['statuses'][-1][1]
                          if r.get('statuses') else None), 'task_id': r.get('task_id', ''), 'issues': r.get('issues', []),
                          'distance_m': round(r.get('distance_m', 0.0), 1)}
                      for n, r in self.robots.items() if r.get('pose')}
            tasks = [{k: t.get(k) for k in ('id', 'category', 'detail', 'status', 'robot', 'labels', 'phases',
                                             'start_time_s', 'finish_time_s', 'original_estimate_s', 'first_seen_s')}
                     for t in self.tasks.values()]
            return {'type': 'snapshot', 't': self.t(), 'robots': robots, 'tasks': tasks, 'messages': dict(self.counts),
                    'started': self.started, 'title': self.title}

    def min_separation(self):
        """(distance, robot a, robot b, time) of the closest approach while at least one of the two is working
        (robots parked in neighbouring bays do not count), from the tracks interpolated in time."""
        def pos(track, t):
            pts = [p for p in track if p[0] is not None]
            if not pts:
                return None
            if t <= pts[0][0]:
                return pts[0][1:]
            for (t0, x0, y0), (t1, x1, y1) in zip(pts, pts[1:]):
                if t0 <= t <= t1:
                    f = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                    return [x0 + (x1 - x0) * f, y0 + (y1 - y0) * f]
            return pts[-1][1:]

        def busy(statuses, t):
            st = [s for ts, s, _ in statuses if ts is None or ts <= t]
            return bool(st) and st[-1] not in ('idle', 'charging', None)

        best = (math.inf, None, None, None)
        names = sorted(self.robots)
        times = sorted({p[0] for r in self.robots.values() for p in r['track'] if p[0] is not None})
        for t in times:
            for i, a in enumerate(names):
                for b in names[i + 1:]:
                    ra, rb = self.robots[a], self.robots[b]
                    if not (busy(ra['statuses'], t) or busy(rb['statuses'], t)):
                        continue
                    pa, pb = pos(ra['track'], t), pos(rb['track'], t)
                    if pa and pb and math.dist(pa, pb) < best[0]:
                        best = (math.dist(pa, pb), a, b, t)
        return best

    def bag_runs(self):
        return [t for t in self.tasks.values() if 'bag_run' in str(t.get('category')) or
                t.get('requester') == 'amr_fleet_tasks']

    def settled(self, n_tasks, still_s):
        """n_tasks bag runs finished, no robot on a task, and none has moved 0.5 m for still_s sim seconds (the
        drive back to the bay after a task is not an RMF task, so the robot reads idle while it is still moving)."""
        runs = self.bag_runs()
        done = len(runs) >= n_tasks and all(t.get('status') in TERMINAL for t in runs)
        idle = all(not r.get('task_id') for r in self.robots.values())
        now = self.t()
        # a last track point without a time is the robot's first report (before the sim clock was known): it has
        # not moved since
        still = now is not None and all(r['track'] and (r['track'][-1][0] is None or
                                                        now - r['track'][-1][0] >= still_s)
                                        for r in self.robots.values())
        return done and idle and still

    # ------------------------------------------------------------------ report
    def results(self, wall_s):
        runs = self.bag_runs()
        for t in runs:
            log = t['status_log']
            start = next((ts for ts, st in log if st == 'underway'), t.get('start_time_s'))
            end = next((ts for ts, st in log if st in TERMINAL), t.get('finish_time_s'))
            t['queued_s'] = log[0][0] if log else None
            t['underway_s'], t['finished_s'] = start, end
            t['duration_s'] = round(end - start, 1) if start is not None and end is not None else None
            t['wait_s'] = round(start - log[0][0], 1) if start is not None and log and log[0][0] is not None \
                else None
        ok = [t for t in runs if t.get('status') == 'completed']
        sep = self.min_separation()
        durs = [t['duration_s'] for t in ok if t.get('duration_s') is not None]
        times = [ts for r in self.robots.values() for ts, *_ in r['track'] if ts is not None]
        summary = {
            'bag_runs': len(runs), 'completed': len(ok),
            'mean_run_s': round(sum(durs) / len(durs), 1) if durs else None,
            'distance_m': round(sum(r['distance_m'] for r in self.robots.values()), 1),
            'robots': len(self.robots),
            'min_separation_m': None if sep[1] is None else round(sep[0], 2),
            'min_separation_pair': None if sep[1] is None else f'{sep[1]} / {sep[2]}',
            'min_separation_at_s': sep[3],
            'sim_duration_s': round(max(times) - min(times), 1) if times else None,
            'wall_duration_s': round(wall_s, 1),
            'messages': dict(self.counts),
            'started': time.strftime('%Y-%m-%d %H:%M'),
        }
        if summary['sim_duration_s'] and wall_s:
            summary['real_time_factor'] = round(summary['sim_duration_s'] / wall_s, 2)
        for r in self.robots.values():
            r['distance_m'] = round(r['distance_m'], 1)
        summary['started'] = self.started or summary['started']
        others = [t for t in self.tasks.values() if t not in runs]
        events = self.read_events()
        summary['title'], summary['description'] = self.title, self.description
        return {'summary': summary, 'bag_runs': runs, 'other_tasks': others, 'robots': self.robots,
                'events': events}

    def svg(self, robots, events=()):
        with open(self.nav_graph, 'r', encoding='utf-8') as f:
            lvl = next(iter(yaml.safe_load(f)['levels'].values()))
        V = lvl['vertices']
        pts = [p for r in robots.values() for _, *p in r['track']]
        xs = [v[0] for v in V] + [p[0] for p in pts]
        ys = [v[1] for v in V] + [p[1] for p in pts]
        x0, x1, y0, y1 = min(xs) - 4, max(xs) + 4, min(ys) - 4, max(ys) + 4
        W = 1000.0
        k = W / (x1 - x0)
        H = (y1 - y0) * k
        sx = lambda x: (x - x0) * k            # noqa: E731
        sy = lambda y: (y1 - y) * k            # noqa: E731
        out = [f'<svg viewBox="0 0 {W:.0f} {H:.0f}" role="img" aria-label="Robot tracks on the Open-RMF lanes">']
        for a, b, *_ in lvl['lanes']:
            out.append(f'<line x1="{sx(V[a][0]):.1f}" y1="{sy(V[a][1]):.1f}" x2="{sx(V[b][0]):.1f}" '
                       f'y2="{sy(V[b][1]):.1f}" class="lane"/>')
        for v in V:
            name = (v[2] or {}).get('name', '')
            if name.endswith('_load') or name.startswith(('makeup_', 'reclaim_')):
                out.append(f'<circle cx="{sx(v[0]):.1f}" cy="{sy(v[1]):.1f}" r="4" class="place"/>'
                           f'<text x="{sx(v[0]) + 6:.1f}" y="{sy(v[1]) - 6:.1f}" class="pl">{html.escape(name)}</text>')
        colours = ['#d1495b', '#2e86ab', '#edae49', '#3c8d2f', '#7d4fa1', '#00798c']
        for i, (name, r) in enumerate(sorted(robots.items())):
            if len(r['track']) > 1:
                c = colours[i % len(colours)]
                line = ' '.join(f'{sx(x):.1f},{sy(y):.1f}' for _, x, y in r['track'])
                out.append(f'<polyline points="{line}" fill="none" stroke="{c}" stroke-width="2.5" '
                           f'stroke-linejoin="round" opacity="0.9"/>')
                _, x, y = r['track'][0]
                out.append(f'<circle cx="{sx(x):.1f}" cy="{sy(y):.1f}" r="5" fill="{c}"/>'
                           f'<text x="{sx(x) + 7:.1f}" y="{sy(y) - 8 - 14 * i:.1f}" class="rl" fill="{c}">'
                           f'{html.escape(name)}</text>')
        for i, ev in enumerate(e for e in events if e.get('action') == 'start' and e.get('at')):
            x, y = (float(v) for v in ev['at'])
            if not (x0 <= x <= x1 and y0 <= y <= y1):
                continue
            kind, label = ev.get('do'), html.escape(f"{ev.get('event', '')} ({ev.get('t')} s)")
            if kind == 'obstacle' and ev.get('size'):
                w, h = float(ev['size'][0]) * k, float(ev['size'][1]) * k
                out.append(f'<rect x="{sx(x) - w / 2:.1f}" y="{sy(y) - h / 2:.1f}" width="{w:.1f}" height="{h:.1f}" '
                           f'class="ev"/>')
            elif kind == 'breakdown':
                out.append(f'<path d="M{sx(x) - 6:.1f},{sy(y) - 6:.1f}l12,12m0,-12l-12,12" class="evx"/>')
            else:
                out.append(f'<circle cx="{sx(x):.1f}" cy="{sy(y):.1f}" r="6" class="ev"/>')
            out.append(f'<text x="{sx(x) + 9:.1f}" y="{sy(y) + 16 + 13 * i:.1f}" class="evl">{label}</text>')
        out.append('</svg>')
        return ''.join(out)

    def write(self, out_dir, wall_s):
        with self.lock:
            res = self.results(wall_s)
            svg = self.svg(res['robots'], res['events'])
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, 'results.json'), 'w', encoding='utf-8') as f:
            json.dump(res, f, indent=1)
        s = res['summary']
        e = lambda v: html.escape('–' if v is None else str(v))   # noqa: E731
        rows = []
        for t in res['bag_runs']:
            ph = '; '.join(phase_text(p) for p in t.get('phases', []))
            rows.append(f"<tr><td>{e(t.get('detail'))}</td><td>{e(t.get('robot'))}</td><td>{e(t.get('status'))}"
                        f"</td><td class=n>{e(t.get('wait_s'))}</td><td class=n>{e(t.get('duration_s'))}</td>"
                        f"<td>{html.escape(ph)}</td></tr>")
        rrows = []
        for name, r in sorted(res['robots'].items()):
            b0, b1 = r.get('battery_start'), r.get('battery')
            bat = f'{b0 * 100:.0f} → {b1 * 100:.0f} %' if b0 is not None and b1 is not None else '–'
            rrows.append(f"<tr><td>{e(name)}</td><td class=n>{r['distance_m']}</td><td>{bat}</td>"
                         f"<td>{e(' → '.join(st for _, st, _ in r['statuses'][-6:]))}</td>"
                         f"<td>{e(len(r['issues']))}</td></tr>")
        erows, crows = [], []
        for ev in res['events']:
            if ev.get('action') == 'closest':
                crows.append(f"<tr><td>{e(ev.get('what'))}</td><td class=n>{e(ev.get('metres'))}</td>"
                             f"<td>{e(ev.get('robot'))}</td><td class=n>{e(ev.get('t'))}</td></tr>")
            elif ev.get('action') in ('start', 'end', 'arrive', 'task', 'error'):
                erows.append(f"<tr><td class=n>{e(ev.get('t'))}</td><td>{e(ev.get('event') or ev.get('task'))}</td>"
                             f"<td>{e(ev.get('action'))}</td><td>{e(ev.get('robot'))}</td>"
                             f"<td>{e(ev.get('detail'))}</td></tr>")
        scen = ''
        if erows:
            scen += ('<h2>Scenario events</h2><table><thead><tr><th>t (s)</th><th>Event</th><th></th><th>Robot</th>'
                     f"<th>What</th></tr></thead><tbody>{''.join(erows)}</tbody></table>")
        if crows:
            scen += ('<h2>Closest approaches (Isaac Sim ground truth)</h2><table><thead><tr><th>Between</th>'
                     f"<th>m</th><th>Robot</th><th>t (s)</th></tr></thead><tbody>{''.join(crows)}</tbody></table>"
                     '<p class=m>Robot centre (base_link) to the obstacle\'s edge, the avatar\'s centre or the other '
                     'robot\'s centre. The robot body reaches 0.41 m ahead of the centre and 0.33 m to each side.</p>')
        desc = f"<p>{e(s.get('description'))}</p>" if s.get('description') else ''
        page = f'''<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Open-RMF fleet run</title>
<style>body{{font:15px/1.5 system-ui,sans-serif;margin:24px auto;max-width:1060px;padding:0 16px;color:#1b1e23}}
h1{{font-size:26px;margin:0 0 4px}}table{{border-collapse:collapse;width:100%;margin:10px 0 22px}}
th,td{{text-align:left;padding:6px 8px;border-bottom:1px solid #d9dce1;vertical-align:top}}td.n{{text-align:right}}
.k{{display:flex;flex-wrap:wrap;gap:10px 28px;margin:12px 0 18px}}.k b{{display:block;font-size:22px}}
svg{{width:100%;height:auto;background:#f4f5f2;border-radius:8px}}.lane{{stroke:#b9bdc4;stroke-width:1.4}}
.place{{fill:#1b1e23}}.pl{{font-size:11px;fill:#1b1e23}}.rl{{font-size:12px;font-weight:600}}
.m{{color:#5d636e;font-size:13px}}.ev{{fill:#e07a1f;fill-opacity:.55;stroke:#a24d05;stroke-width:1.5}}
.evx{{stroke:#b3001b;stroke-width:3}}.evl{{font-size:11px;fill:#a24d05;font-weight:600}}</style></head><body>
<h1>{e(s.get('title') or 'Open-RMF fleet run')}: {s['completed']}/{s['bag_runs']} bag runs completed</h1>{desc}
<p class=m>{e(s['started'])} · {s['robots']} robots · times in simulation seconds · real-time factor
{e(s.get('real_time_factor'))}</p>
<div class=k><div><b>{e(s['mean_run_s'])} s</b>mean bag run</div><div><b>{s['distance_m']} m</b>driven</div>
<div><b>{e(s['min_separation_m'])} m</b>closest approach ({e(s['min_separation_pair'])})</div>
<div><b>{e(s['sim_duration_s'])} s</b>simulated</div></div>
{scen}<h2>Bag runs</h2><table><thead><tr><th>Task</th><th>Robot</th><th>Status</th><th>Wait (s)</th><th>Run (s)</th>
<th>Phases</th></tr></thead><tbody>{''.join(rows)}</tbody></table>
<h2>Robots</h2><table><thead><tr><th>Robot</th><th>Driven (m)</th><th>Battery</th><th>Last states</th>
<th>Issues</th></tr></thead><tbody>{''.join(rrows)}</tbody></table>
<h2>Tracks on the nav graph</h2>{svg}
<p class=m>Tracks are the poses the fleet adapter reported to Open-RMF (AMCL), every 0.5 m. Wait = queued to underway;
run = underway to completed. Raw data: results.json.</p></body></html>'''
        with open(os.path.join(out_dir, 'index.html'), 'w', encoding='utf-8') as f:
            f.write(page)
        return res


def phase_text(p):
    """'to makeup_1, load (128 s)' from an RMF phase (its detail is a JSON list of the phase's activities)."""
    parts = []
    try:
        steps = json.loads(p.get('detail') or '[]')
    except ValueError:
        steps = []
    for step in steps if isinstance(steps, list) else []:
        cat = str(step.get('category', ''))
        m = re.search(r'Go to \[place:([^\]]+)\]', cat)
        if m:
            parts.append(f'to {m.group(1)}')
        elif 'action' in cat.lower():
            m = re.search(r'action (\w+)', str(step.get('detail', '')))
            parts.append(m.group(1) if m else 'action')
    text = ', '.join(parts) or str(p.get('category') or 'phase')
    if p.get('start_s') is not None and p.get('finish_s') is not None:
        text += f" ({p['finish_s'] - p['start_s']:.0f} s)"
    return text


def main(argv=sys.argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=7878)
    ap.add_argument('--live-port', type=int, default=7879,
                    help='serve the fleet state to the dashboard\'s live view on this port (0 = off)')
    ap.add_argument('--out', default=os.path.join(os.environ.get('PWD', '.'), 'docs', 'results', 't13_rmf'))
    ap.add_argument('--tasks', type=int, default=0, help='stop once this many bag runs have finished and every '
                                                         'robot is idle and still (0 = run until Ctrl-C or --timeout)')
    ap.add_argument('--still', type=float, default=30.0, help='sim s every robot must have stood still (back in '
                                                           'its bay) before --tasks counts as done')
    ap.add_argument('--settle', type=float, default=10.0, help='wall s to keep recording after that')
    ap.add_argument('--timeout', type=float, default=0.0, help='wall s before stopping anyway (0 = none)')
    ap.add_argument('--nav_graph', default=None)
    ap.add_argument('--rebuild', action='store_true', help='rewrite <out>/index.html from <out>/results.json')
    ap.add_argument('--events', action='append', default=[], metavar='FILE.jsonl',
                    help='scenario event log to include (repeatable): bridge --scenario-log, scenario_runner --log')
    ap.add_argument('--title', default=None, help='report heading (default: Open-RMF fleet run)')
    ap.add_argument('--description', default=None, help='a paragraph under the heading')
    a = ap.parse_args([x for x in argv[1:] if not x.startswith('--ros-args')])
    nav_graph = a.nav_graph
    if nav_graph is None:
        from ament_index_python.packages import get_package_share_directory
        nav_graph = os.path.join(get_package_share_directory('amr_rmf_maps'), 'nav_graphs', '0.yaml')

    rec = Recorder(nav_graph)
    rec.event_files = a.events
    if a.title:
        rec.title = a.title
    if a.description:
        rec.description = a.description
    if a.rebuild:                                   # rewrite the report of an earlier run
        with open(os.path.join(a.out, 'results.json'), 'r', encoding='utf-8') as f:
            old = json.load(f)
        rec.robots = old['robots']
        rec.tasks = {t['id']: t for t in old['bag_runs'] + old.get('other_tasks', [])}
        rec.counts = old['summary'].get('messages', {})
        rec.started = old['summary'].get('started')
        rec.events = old.get('events')
        rec.title = a.title or old['summary'].get('title') or rec.title
        rec.description = a.description or old['summary'].get('description') or ''
        res = rec.write(a.out, old['summary'].get('wall_duration_s', 0.0))
        print(f"fleet_monitor: rebuilt {os.path.join(a.out, 'index.html')}: {res['summary']}")
        return
    server = WebsocketServer(a.port, rec.handle)
    server.start()
    if a.live_port:
        try:
            LiveServer(a.live_port, rec.snapshot).start()
            print(f'fleet_monitor: live view on ws://localhost:{a.live_port} (dashboard source "Live")', flush=True)
        except OSError as e:
            print(f'fleet_monitor: no live view: port {a.live_port}: {e}', flush=True)
    t0 = time.time()
    print(f'fleet_monitor: listening on ws://localhost:{a.port}, writing {a.out}', flush=True)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    settled_at, last_report, last_status = None, 0.0, ''
    while not stop.wait(1.0):
        now = time.time()
        with rec.lock:
            runs = rec.bag_runs()
            status = ', '.join(f"{t['id'][-8:]} {t.get('status')} ({t.get('robot') or '-'})" for t in runs)
            settled = a.tasks and rec.settled(a.tasks, a.still)
        if status != last_status:
            print(f'fleet_monitor: t={rec.t()} s  {status or "no bag runs yet"}', flush=True)
            last_status = status
        if now - last_report > 60:
            rec.write(a.out, now - t0)
            last_report = now
        if settled:
            settled_at = settled_at or now
            if now - settled_at >= a.settle:
                break
        else:
            settled_at = None
        if a.timeout and now - t0 > a.timeout:
            print('fleet_monitor: timeout', flush=True)
            break
    res = rec.write(a.out, time.time() - t0)
    s = res['summary']
    print(f"fleet_monitor: done: {s['completed']}/{s['bag_runs']} bag runs completed, {s['distance_m']} m, "
          f"closest approach {s['min_separation_m']} m; report: {os.path.join(a.out, 'index.html')}", flush=True)


if __name__ == '__main__':
    main()
