#!/usr/bin/env python3
"""Nav2 test (tasks T07, T11): send each robot to its goals and back with Nav2 (no Open-RMF), along the lanes of the
Open-RMF nav graph, measure the run and write the numbers as results.json and a one-page report index.html.

  ros2 run amr_navigation nav2_baseline_test.py                       # default missions for iw_hub_1, 7, 11, 27
  ros2 run amr_navigation nav2_baseline_test.py --goals iw_hub_1:C3_load iw_hub_7:-60,70 --dwell 5
  ros2 run amr_navigation nav2_baseline_test.py --goals "iw_hub_1:makeup_1>B2_load>C3_load>reclaim_1"   # a bag cycle

Needs Isaac Sim (tools/run_isaac_bridge.sh --robots ...) and Nav2 for the same robots (fleet.launch.py robots:=...).
A goal is a named waypoint of the Open-RMF nav graph (A1_load, makeup_1, park_11, ...) or "x,y" in world metres;
several goals joined by ">" are driven one after another; then every robot drives back to its spawn pose ("home").

Robots follow the painted lanes: each leg is the shortest route through the nav graph (one-way lanes respected) from
the graph vertex nearest the robot to the goal (or, for "x,y" and home, to the vertex nearest it, then the point
itself), with a waypoint every --lane_step metres, sent as one NavigateThroughPoses goal. Nav2 then only plans
the short hops between waypoints, which run along the lanes. --straight sends one NavigateToPose goal per leg
instead (Nav2 plans freely, straight across the apron). Measured per leg: result, sim time, distance driven,
straight-line distance, final position error; per robot: AMCL error against ground truth; for the fleet: closest
approach between two robots and the real-time factor. Ground truth is the robot's spawn pose (robots.yaml) composed
with its Isaac Sim odometry (/chassis/odom_iw_<id>, which starts at zero where the robot spawned).
"""
import argparse
import base64
import datetime
import html
import io
import json
import math
import os
import time

import sys

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lane_drive import shortest_route  # noqa: E402  (same directory, installed next to this script)

DEFAULT_GOALS = ['iw_hub_1:reclaim_1', 'iw_hub_7:A1_load', 'iw_hub_11:C3_load', 'iw_hub_27:makeup_1']
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_ABORTED: 'aborted',
          GoalStatus.STATUS_CANCELED: 'canceled'}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Robot:
    def __init__(self, cfg, legs):
        self.name, self.id = cfg['name'], int(cfg['id'])
        s = cfg['spawn']
        self.spawn = (float(s['x']), float(s['y']), float(s.get('yaw', 0.0)))
        self.legs = legs                  # [(label, x, y, yaw)]
        self.leg = -1
        self.truth = None                 # (x, y, yaw) world
        self.odometer = 0.0
        self.track = []
        self.amcl_err = []
        self.results = []
        self.current = None
        self.done = False

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        sx, sy, syaw = self.spawn
        c, s = math.cos(syaw), math.sin(syaw)
        pose = (sx + c * p.x - s * p.y, sy + s * p.x + c * p.y, syaw + yaw_of(q))
        if self.truth is not None:
            step = math.hypot(pose[0] - self.truth[0], pose[1] - self.truth[1])
            if step < 1.0:                # ignore a jump (sim reset)
                self.odometer += step
        self.truth = pose
        if not self.track or math.hypot(pose[0] - self.track[-1][0], pose[1] - self.track[-1][1]) > 0.5:
            self.track.append((round(pose[0], 2), round(pose[1], 2)))

    def on_amcl(self, msg):
        if self.truth is None:
            return
        p = msg.pose.pose.position
        self.amcl_err.append(math.hypot(p.x - self.truth[0], p.y - self.truth[1]))


class BaselineTest(Node):
    def __init__(self, a, robots, places):
        super().__init__('nav2_baseline_test')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.a, self.robots, self.places = a, robots, places
        self.min_sep = (float('inf'), None, None)
        amcl_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.nav = {}
        for r in robots:
            self.create_subscription(Odometry, f'/chassis/odom_iw_{r.id}', r.on_odom, 10)
            self.create_subscription(PoseWithCovarianceStamped, f'/{r.name}/amcl_pose', r.on_amcl, amcl_qos)
            self.nav[r.name] = (ActionClient(self, NavigateToPose, f'/{r.name}/navigate_to_pose') if a.straight else
                                ActionClient(self, NavigateThroughPoses, f'/{r.name}/navigate_through_poses'))
        self.create_timer(0.2, self.check_separation)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def check_separation(self):
        live = [r for r in self.robots if r.truth is not None]
        for i, a in enumerate(live):
            for b in live[i + 1:]:
                d = math.hypot(a.truth[0] - b.truth[0], a.truth[1] - b.truth[1])
                if d < self.min_sep[0]:
                    self.min_sep = (d, a.name, b.name)

    def pose_stamped(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return ps

    def lane_route(self, start, label, x, y, yaw):
        """[(x, y, yaw)] waypoints along the nav graph from `start` (joining the lane it stands on, if any) to the
        goal, every --lane_step metres, and the route length (m). yaw None = face along the last lane segment."""
        target = label if label in self.places else f'{x}:{y}'
        route, _ = shortest_route(self.a.nav_graph, start[:2], None, target, snap=1.0)
        if math.dist(route[-1], (x, y)) > 0.05:          # "x,y" goal or home: off the graph, drive on to it
            route.append((x, y))
        if math.dist(route[0], start[:2]) > 0.05:
            route.insert(0, tuple(start[:2]))
        pts = []                                          # [x, y, heading]; a segment's end = a route vertex
        for (ax, ay), (bx, by) in zip(route, route[1:]):
            d = math.dist((ax, ay), (bx, by))
            if d < 1e-6:
                continue
            h = math.atan2(by - ay, bx - ax)
            k = max(1, math.ceil(d / self.a.lane_step))
            pts += [[ax + (bx - ax) * i / k, ay + (by - ay) * i / k, h, i == k] for i in range(1, k + 1)]
        for p, q in zip(pts, pts[1:]):
            if p[3]:
                p[2] = q[2]                               # at a vertex, face the way the robot leaves it
        if yaw is not None and pts:
            pts[-1][2] = yaw
        pts = [tuple(p[:3]) for p in pts]
        length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
        while len(pts) > 1 and math.dist(pts[0][:2], start[:2]) <= 0.8:   # skip the ones it stands on
            pts.pop(0)
        return pts, round(length, 1)

    def start(self, r):
        self.next_leg(r)

    def next_leg(self, r, retry=False):
        if not retry:
            r.leg += 1
            r.tries = 0
        if r.leg >= len(r.legs):
            r.done = True
            self.get_logger().info(f'[{r.name}] all legs done')
            return
        label, x, y, yaw = r.legs[r.leg]
        start = r.truth or r.spawn
        if self.a.straight:
            goal = NavigateToPose.Goal()
            goal.pose = self.pose_stamped(x, y, yaw if yaw is not None else math.atan2(y - start[1], x - start[0]))
            route_m, n = None, 1
        else:
            poses, route_m = self.lane_route(start, label, x, y, yaw)
            goal = NavigateThroughPoses.Goal()
            goal.poses = [self.pose_stamped(*p) for p in poses]
            n = len(poses)
        if retry:                                          # same leg, re-planned from where the robot is
            r.current.update({'lane_m': route_m, 'retries': r.tries})
        else:
            r.current = {'robot': r.name, 'leg': label, 'goal': [round(x, 2), round(y, 2)],
                         'from': [round(start[0], 2), round(start[1], 2)],
                         'straight_m': round(math.hypot(x - start[0], y - start[1]), 2),
                         'lane_m': route_m, 't0': self.now_s(), 'odo0': r.odometer, 'recoveries': 0,
                         'retries': 0, 'wall0': time.time()}
        self.get_logger().info(f'[{r.name}] leg {r.leg + 1}/{len(r.legs)}{" retry " + str(r.tries) if retry else ""}: '
                               f'-> {label} ({x:.1f}, {y:.1f})'
                               + (f', {route_m} m along the lanes, {n} waypoints' if route_m is not None else ''))

        def feedback(fb):
            r.current['recoveries'] = max(r.current['recoveries'], fb.feedback.number_of_recoveries)

        fut = self.nav[r.name].send_goal_async(goal, feedback_callback=feedback)
        fut.add_done_callback(lambda f: self.on_accept(r, f))

    def on_accept(self, r, fut):
        handle = fut.result()
        if not handle.accepted:
            self.finish_leg(r, 'rejected')
            return
        r.handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.finish_leg(r, STATUS.get(f.result().status,
                                                                                            'failed')))

    def finish_leg(self, r, status):
        if r.current is None:
            return
        if status in ('aborted', 'rejected') and r.tries < self.a.retries:
            r.tries += 1                                   # like a fleet manager: re-plan from here and go again
            self.get_logger().warn(f'[{r.name}] {r.current["leg"]}: {status}; retry {r.tries}/{self.a.retries}')
            self.next_leg(r, retry=True)
            return
        c, now = r.current, self.now_s()
        gx, gy = c['goal']
        truth = r.truth or r.spawn
        c.update({'result': status, 'sim_s': round(now - c.pop('t0'), 1),
                  'wall_s': round(time.time() - c.pop('wall0'), 1),
                  'driven_m': round(r.odometer - c.pop('odo0'), 2),
                  'final_error_m': round(math.hypot(truth[0] - gx, truth[1] - gy), 2)})
        c['efficiency'] = round(c['straight_m'] / c['driven_m'], 2) if c['driven_m'] > 0.1 else None
        r.results.append(c)
        r.current = None
        self.get_logger().info(f"[{r.name}] {c['leg']}: {status} in {c['sim_s']} s sim, {c['driven_m']} m, "
                               f"error {c['final_error_m']} m")
        if status != 'succeeded' and not self.a.continue_on_failure:
            r.done = True
            return
        if r.leg + 1 < len(r.legs):
            t_end = now + self.a.dwell

            def wait():
                if self.now_s() >= t_end:
                    timer.cancel()
                    self.next_leg(r)
            timer = self.create_timer(0.5, wait)
        else:
            self.next_leg(r)

    def timeout_check(self):
        for r in self.robots:
            if r.current and self.now_s() - r.current['t0'] > self.a.leg_timeout:
                self.get_logger().warn(f'[{r.name}] leg timed out; cancelling')
                if getattr(r, 'handle', None):
                    r.handle.cancel_goal_async()
                self.finish_leg(r, 'timeout')


def goal_xy(spec, places):
    if spec in places:
        return places[spec]
    try:
        x, y = (float(v) for v in spec.split(','))
        return x, y
    except ValueError:
        raise SystemExit(f'goal {spec!r} is neither a nav graph waypoint ({", ".join(sorted(places))}) nor "x,y"')


def write_report(out, meta, robots, map_yaml):
    legs = [leg for r in robots for leg in r.results]
    ok = sum(1 for leg in legs if leg['result'] == 'succeeded')
    errs = [e for r in robots for e in r.amcl_err]
    summary = {
        'legs': len(legs), 'succeeded': ok,
        'success_rate': round(ok / len(legs), 3) if legs else 0.0,
        'distance_m': round(sum(r.odometer for r in robots), 1),
        'mean_leg_sim_s': round(sum(leg['sim_s'] for leg in legs) / len(legs), 1) if legs else None,
        'mean_speed_mps': (round(sum(leg['driven_m'] for leg in legs) / sum(leg['sim_s'] for leg in legs), 2)
                           if legs and sum(leg['sim_s'] for leg in legs) > 0 else None),
        'amcl_error_mean_m': round(sum(errs) / len(errs), 3) if errs else None,
        'amcl_error_max_m': round(max(errs), 3) if errs else None,
        **meta,
    }
    per_robot = [{'robot': r.name, 'legs_ok': sum(1 for leg in r.results if leg['result'] == 'succeeded'),
                  'legs': len(r.legs), 'distance_m': round(r.odometer, 1),
                  'amcl_error_mean_m': round(sum(r.amcl_err) / len(r.amcl_err), 3) if r.amcl_err else None,
                  'amcl_error_max_m': round(max(r.amcl_err), 3) if r.amcl_err else None,
                  'amcl_samples': len(r.amcl_err)} for r in robots]
    data = {'summary': summary, 'robots': per_robot, 'legs': legs,
            'tracks': {r.name: r.track for r in robots}}
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'results.json'), 'w', encoding='utf-8') as f:
        json.dump(data, f, indent=2)
    with open(os.path.join(out, 'index.html'), 'w', encoding='utf-8') as f:
        f.write(report_html(data, robots, map_yaml))
    return summary


def map_background(map_yaml, robots, pad=8.0):
    """(data URI of the map cropped around the tracks, world box) or (None, box)."""
    pts = [p for r in robots for p in r.track] + [r.spawn[:2] for r in robots] + \
          [leg[1:3] for r in robots for leg in r.legs]
    xmin, xmax = min(p[0] for p in pts) - pad, max(p[0] for p in pts) + pad
    ymin, ymax = min(p[1] for p in pts) - pad, max(p[1] for p in pts) + pad
    try:
        from PIL import Image
        with open(map_yaml, 'r', encoding='utf-8') as f:
            m = yaml.safe_load(f)
        img = Image.open(os.path.join(os.path.dirname(map_yaml), m['image']))
        res, (ox, oy) = float(m['resolution']), m['origin'][:2]
        h = img.size[1]
        box = (int((xmin - ox) / res), int(h - (ymax - oy) / res), int((xmax - ox) / res), int(h - (ymin - oy) / res))
        crop = img.crop(box).convert('L')
        crop = crop.point(lambda v: 205 if v < 100 else 250)      # obstacles grey, free near-white
        buf = io.BytesIO()
        crop.save(buf, format='PNG', optimize=True)
        return 'data:image/png;base64,' + base64.b64encode(buf.getvalue()).decode(), (xmin, ymin, xmax, ymax)
    except Exception:  # noqa: BLE001  report without the map
        return None, (xmin, ymin, xmax, ymax)


def _r2(v):
    return None if v is None else round(v, 2)


def report_html(data, robots, map_yaml):
    s = data['summary']
    colours = ['#d9480f', '#1971c2', '#2f9e44', '#9c36b5', '#e67700', '#0c8599']
    bg, (xmin, ymin, xmax, ymax) = map_background(map_yaml, robots)
    W = 900.0
    scale = W / (xmax - xmin)
    H = (ymax - ymin) * scale

    def sx(x):
        return (x - xmin) * scale

    def sy(y):
        return (ymax - y) * scale

    svg = [f'<svg viewBox="0 0 {W:.0f} {H:.0f}" role="img" aria-label="Robot tracks on the airport map">']
    if bg:
        svg.append(f'<image href="{bg}" x="0" y="0" width="{W:.0f}" height="{H:.0f}" preserveAspectRatio="none"/>')
    for i, r in enumerate(robots):
        c = colours[i % len(colours)]
        if len(r.track) > 1:
            pts = ' '.join(f'{sx(x):.1f},{sy(y):.1f}' for x, y in r.track)
            svg.append(f'<polyline points="{pts}" fill="none" stroke="{c}" stroke-width="2.5" '
                       f'stroke-linejoin="round"/>')
        svg.append(f'<circle cx="{sx(r.spawn[0]):.1f}" cy="{sy(r.spawn[1]):.1f}" r="5" fill="{c}"/>')
        right = sx(r.spawn[0]) > W - 90                      # keep labels near the right edge inside the plot
        svg.append(f'<text x="{sx(r.spawn[0]) + (-7 if right else 7):.1f}" y="{sy(r.spawn[1]) - 7:.1f}" '
                   f'fill="{c}" font-size="13" font-weight="600" text-anchor="{"end" if right else "start"}">'
                   f'{html.escape(r.name)}</text>')
        for label, gx, gy, _ in r.legs[:-1]:
            svg.append(f'<rect x="{sx(gx) - 5:.1f}" y="{sy(gy) - 5:.1f}" width="10" height="10" fill="none" '
                       f'stroke="{c}" stroke-width="2"/>')
            svg.append(f'<text x="{sx(gx) + 8:.1f}" y="{sy(gy) + 4:.1f}" font-size="12" fill="#333">'
                       f'{html.escape(label)}</text>')
    svg.append('</svg>')

    def fmt(v, unit=''):
        return '–' if v is None else f'{v}{unit}'

    tiles = [('Legs succeeded', f"{s['succeeded']} / {s['legs']}"),
             ('Distance driven', fmt(s['distance_m'], ' m')),
             ('Mean leg time (sim)', fmt(s['mean_leg_sim_s'], ' s')),
             ('Mean speed', fmt(s['mean_speed_mps'], ' m/s')),
             ('AMCL error mean / max (m)', f"{fmt(_r2(s['amcl_error_mean_m']))} / {fmt(_r2(s['amcl_error_max_m']))}"),
             ('Closest two robots', fmt(s['min_separation_m'], ' m')),
             ('Real-time factor', fmt(s['real_time_factor']))]
    leg_rows = ''.join(
        f"<tr><td>{html.escape(leg['robot'])}</td><td>{html.escape(leg['leg'])}</td>"
        f"<td class='{'ok' if leg['result'] == 'succeeded' else 'bad'}'>{leg['result']}</td>"
        f"<td>{leg['sim_s']}</td><td>{leg['wall_s']}</td><td>{leg['driven_m']}</td><td>{leg['straight_m']}</td>"
        f"<td>{fmt(leg['efficiency'])}</td><td>{leg['final_error_m']}</td><td>{leg['recoveries']}</td>"
        f"<td>{leg.get('retries', 0)}</td></tr>"
        for leg in data['legs'])
    robot_rows = ''.join(
        f"<tr><td>{html.escape(r['robot'])}</td><td>{r['legs_ok']} / {r['legs']}</td><td>{r['distance_m']}</td>"
        f"<td>{fmt(r['amcl_error_mean_m'])}</td><td>{fmt(r['amcl_error_max_m'])}</td><td>{r['amcl_samples']}</td></tr>"
        for r in data['robots'])
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Nav2 test: {len(robots)} AMRs</title>
<style>
 body {{ font: 15px/1.45 system-ui, -apple-system, Segoe UI, sans-serif; color: #1f2328; margin: 0; background: #f6f7f9; }}
 main {{ max-width: 960px; margin: 0 auto; padding: 28px 20px 48px; }}
 h1 {{ font-size: 24px; margin: 0 0 4px; }} h2 {{ font-size: 17px; margin: 30px 0 10px; }}
 .sub {{ color: #57606a; margin: 0 0 20px; }}
 .tiles {{ display: grid; grid-template-columns: repeat(auto-fill, minmax(170px, 1fr)); gap: 10px; }}
 .tile {{ background: #fff; border: 1px solid #d8dee4; border-radius: 8px; padding: 12px 14px; }}
 .tile b {{ display: block; font-size: 20px; font-variant-numeric: tabular-nums; }}
 .tile span {{ color: #57606a; font-size: 13px; }}
 table {{ width: 100%; border-collapse: collapse; background: #fff; border: 1px solid #d8dee4; font-size: 14px; }}
 th, td {{ padding: 7px 10px; border-bottom: 1px solid #eaeef2; text-align: right; font-variant-numeric: tabular-nums; }}
 th:first-child, td:first-child, th:nth-child(2), td:nth-child(2) {{ text-align: left; }}
 th {{ background: #f6f8fa; font-weight: 600; }}
 .ok {{ color: #1a7f37; font-weight: 600; }} .bad {{ color: #cf222e; font-weight: 600; }}
 figure {{ margin: 0; background: #fff; border: 1px solid #d8dee4; border-radius: 8px; padding: 8px; }}
 svg {{ width: 100%; height: auto; display: block; }}
 figcaption, .note {{ color: #57606a; font-size: 13px; margin-top: 8px; }}
</style></head><body><main>
<h1>Nav2 test with {len(robots)} AMRs</h1>
<p class="sub">{html.escape(s['scene'])} in Isaac Sim → per-robot Nav2 (AMCL, NavFn, Regulated Pure Pursuit) on
{html.escape(s['map'])}. Each robot drives to its goals, waits {s['dwell_s']} s at each and drives back to its spawn
pose. Routing: {html.escape(s.get('routing', 'straight (NavigateToPose)'))}. No Open-RMF: robots do not coordinate.
Run {html.escape(s['started'])}.</p>
<div class="tiles">{''.join(f'<div class="tile"><b>{v}</b><span>{html.escape(k)}</span></div>' for k, v in tiles)}</div>
<h2>Legs</h2>
<table><tr><th>Robot</th><th>Leg</th><th>Result</th><th>Sim s</th><th>Wall s</th><th>Driven m</th>
<th>Straight m</th><th>Efficiency</th><th>End error m</th><th>Recoveries</th><th>Retries</th></tr>{leg_rows}</table>
<h2>Robots</h2>
<table><tr><th>Robot</th><th>Legs ok</th><th>Distance m</th><th>AMCL err mean m</th><th>AMCL err max m</th>
<th>AMCL samples</th></tr>{robot_rows}</table>
<h2>Tracks</h2>
<figure>{''.join(svg)}<figcaption>Ground-truth tracks (spawn pose + Isaac Sim odometry) on the scene-generated map;
dots are spawn poses, squares are goals.</figcaption></figure>
<p class="note">Efficiency = straight-line distance / distance driven. End error = ground-truth distance from the goal
when Nav2 reported the result. Closest two robots = smallest centre-to-centre distance during the run
({html.escape(str(s['min_separation_pair']))}). Real-time factor = sim time / wall time.</p>
</main></body></html>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    nav_share = get_package_share_directory('amr_navigation')
    ap.add_argument('--goals', nargs='+', default=DEFAULT_GOALS,
                    help='robot:goal pairs, goal = nav graph waypoint or x,y, or several joined by ">" '
                         '(default: %(default)s)')
    ap.add_argument('--robots_file', default=os.path.join(nav_share, 'config', 'robots.yaml'))
    ap.add_argument('--nav_graph', default=os.path.join(get_package_share_directory('amr_rmf_maps'),
                                                        'nav_graphs', '0.yaml'))
    ap.add_argument('--map', default=os.path.join(nav_share, 'maps', 'airport.yaml'),
                    help='map for the report background (the one Nav2 uses)')
    ap.add_argument('--scene', default='scene/airport_scene_v5.usd', help='scene name for the report')
    ap.add_argument('--dwell', type=float, default=5.0, help='sim seconds at the goal before driving back')
    ap.add_argument('--stagger', type=float, default=0.0, help='sim seconds between robot starts')
    ap.add_argument('--leg_timeout', type=float, default=600.0, help='sim seconds before a leg is cancelled')
    ap.add_argument('--continue_on_failure', action='store_true', help='drive back home even if the goal failed')
    ap.add_argument('--straight', action='store_true',
                    help='one NavigateToPose goal per leg: Nav2 plans freely instead of along the lanes')
    ap.add_argument('--lane_step', type=float, default=6.0, help='metres between waypoints along a lane')
    ap.add_argument('--retries', type=int, default=2,
                    help='times an aborted leg is re-planned from where the robot is and sent again')
    ap.add_argument('--out', default=os.path.join(os.environ.get('PWD', '.'), 'docs', 'results', 't07_baseline'))
    a = ap.parse_args()

    with open(a.robots_file, 'r', encoding='utf-8') as f:
        fleet = {r['name']: r for r in yaml.safe_load(f)['robots']}
    with open(a.nav_graph, 'r', encoding='utf-8') as f:
        verts = yaml.safe_load(f)['levels']['L1']['vertices']
    places = {v[2]['name']: (float(v[0]), float(v[1])) for v in verts if v[2].get('name')}

    robots = []
    for spec in a.goals:
        name, _, goal = spec.partition(':')
        if name not in fleet:
            raise SystemExit(f'{name} is not in {a.robots_file}')
        cfg = fleet[name]
        sx, sy = float(cfg['spawn']['x']), float(cfg['spawn']['y'])
        legs = [(g, *goal_xy(g, places), None) for g in goal.split('>')]
        robots.append(Robot(cfg, legs + [('home', sx, sy, float(cfg['spawn'].get('yaw', 0.0)))]))

    rclpy.init()
    node = BaselineTest(a, robots, places)
    log = node.get_logger()
    try:
        log.info('waiting for Nav2 action servers and odometry ...')
        for r in robots:
            if not node.nav[r.name].wait_for_server(timeout_sec=180.0):
                raise SystemExit(f'/{r.name}/navigate_{"to_pose" if a.straight else "through_poses"} is not '
                                 f'available: is Nav2 running for {r.name}?')
        t_wait = time.time()
        while any(r.truth is None for r in robots) and time.time() - t_wait < 60:
            rclpy.spin_once(node, timeout_sec=0.1)
        if any(r.truth is None for r in robots):
            raise SystemExit('no odometry from ' + ', '.join(r.name for r in robots if r.truth is None))
        wall0, sim0 = time.time(), node.now_s()
        started = datetime.datetime.now().strftime('%Y-%m-%d %H:%M')
        pending = list(robots)
        next_start = sim0
        while not all(r.done for r in robots):
            if pending and node.now_s() >= next_start:
                node.start(pending.pop(0))
                next_start = node.now_s() + a.stagger
            node.timeout_check()
            rclpy.spin_once(node, timeout_sec=0.1)
        wall, sim = time.time() - wall0, node.now_s() - sim0
        meta = {'scene': a.scene, 'map': os.path.basename(a.map), 'started': started, 'dwell_s': a.dwell,
                'routing': 'straight (NavigateToPose)' if a.straight else 'nav graph lanes (NavigateThroughPoses)',
                'sim_duration_s': round(sim, 1), 'wall_duration_s': round(wall, 1),
                'real_time_factor': round(sim / wall, 2) if wall > 0 else None,
                'min_separation_m': round(node.min_sep[0], 2) if node.min_sep[1] else None,
                'min_separation_pair': f'{node.min_sep[1]} / {node.min_sep[2]}' if node.min_sep[1] else None}
        summary = write_report(a.out, meta, robots, a.map)
        log.info(f"done: {summary['succeeded']}/{summary['legs']} legs succeeded; report: "
                 f"{os.path.join(a.out, 'index.html')}")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
