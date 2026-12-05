#!/usr/bin/env python3
"""Drive one AMR along the Open-RMF nav graph's lanes to a named waypoint, without Nav2 or Open-RMF.

  ros2 run amr_navigation lane_drive.py --robot iw_hub_1 --goal C3_load
  ros2 run amr_navigation lane_drive.py --robot iw_hub_7 --goal makeup_1 --speed 0.6 --done-file /tmp/done
  ros2 run amr_navigation lane_drive.py --goal C3_load,B2_load,A1_load,park_1     # a tour: one goal after another

The route is the shortest path through the nav graph (its one-way lanes respected) from the robot's bay
(park_<id>, else the waypoint nearest its spawn pose) to --goal; with several goals (comma-separated), from each
goal on to the next. The robot follows it with pure pursuit, turning in
place where the lane turns sharply, on its Isaac Sim odometry (/chassis/odom_iw_<id>, zero at the spawn pose) composed
with its spawn pose from robots.yaml: the scene's ground truth, so no map or localisation is needed. It drives
/cmd_vel_iw_<id>, stops at the goal and exits (writing --done-file, if given). Obstacles are not checked: the lanes
are clear of the scene (generate_nav_graph.py), but other robots are not.
"""
import argparse
import heapq
import math
import os
import sys

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def on_lanes(verts, lanes, p, snap):
    """[(a, b, t, q, off)] for each lane a -> b passing within snap m of p: q = the closest point on it, t its
    fraction along the lane, off = its distance from p."""
    out = []
    for a, b, *_ in lanes:
        (ax, ay), (bx, by) = verts[a][:2], verts[b][:2]
        dx, dy = bx - ax, by - ay
        n = dx * dx + dy * dy
        if n == 0:
            continue
        t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / n))
        q = (ax + t * dx, ay + t * dy)
        if math.dist(p, q) <= snap:
            out.append((a, b, t, q, math.dist(p, q)))
    return out


def shortest_route(graph_file, start_xy, start_name, goal, snap=0.0):
    """[(x, y), ...] along the nav graph from start_name (or the vertex nearest start_xy) to the waypoint `goal`
    (a name, or "x:y" for the vertex nearest that point), and its length.

    snap > 0: a start_xy (when start_name is not given) or "x:y" goal within snap m of a lane joins the graph on
    that lane, in its direction (the route then starts or ends at the closest point on the lane), instead of at the
    nearest vertex, which may lie across other lanes. The nearest vertex stays an option, at its straight-line cost."""
    with open(graph_file, 'r', encoding='utf-8') as f:
        level = next(iter(yaml.safe_load(f)['levels'].values()))
    verts, lanes = level['vertices'], level['lanes']
    names = {v[2].get('name'): i for i, v in enumerate(verts) if v[2].get('name')}
    goal_xy = None
    if goal not in names and ':' in goal:        # "x:y" = the graph vertex nearest that point
        goal_xy = tuple(float(c) for c in goal.split(':'))
        names[goal] = min(range(len(verts)), key=lambda i: math.dist(verts[i][:2], goal_xy))
    if goal not in names:
        raise SystemExit(f"--goal {goal}: no such waypoint (known: {', '.join(sorted(names))})")
    start = names.get(start_name)
    if start is None and start_name and ':' in start_name:
        sx, sy = (float(c) for c in start_name.split(':'))
        start = min(range(len(verts)), key=lambda i: math.dist(verts[i][:2], (sx, sy)))
    adj = {i: [] for i in range(len(verts))}
    for a, b, *_ in lanes:
        adj[a].append((b, math.dist(verts[a][:2], verts[b][:2])))
    pos = {i: tuple(map(float, v[:2])) for i, v in enumerate(verts)}
    S, G = 'start', 'goal'                       # virtual nodes for points on a lane
    via = {}                                     # (i, j) -> (cost, lane point) of the cheapest virtual edge

    def link(i, j, w, q):
        if (i, j) not in via or w < via[(i, j)][0]:
            via[(i, j)] = (w, q)

    if start is None and snap > 0:
        near = min(range(len(verts)), key=lambda i: math.dist(verts[i][:2], start_xy))
        link(S, near, math.dist(pos[near], start_xy), pos[near])
        for a, b, t, q, off in on_lanes(verts, lanes, start_xy, snap):
            link(S, b, off + math.dist(q, pos[b]), q)
        start = S
    elif start is None:
        start = min(range(len(verts)), key=lambda i: math.dist(verts[i][:2], start_xy))
    target = names[goal]
    if goal_xy is not None and snap > 0:
        link(target, G, math.dist(pos[target], goal_xy), pos[target])
        starts = {(a, b): t for a, b, t, q, off in on_lanes(verts, lanes, start_xy, snap)} if start == S else {}
        for a, b, t, q, off in on_lanes(verts, lanes, goal_xy, snap):
            if starts.get((a, b), 2.0) <= t:     # start and goal on the same lane, goal ahead
                link(S, G, math.dist(start_xy, goal_xy), q)
            link(a, G, math.dist(pos[a], q) + off, q)
        target = G
    for (i, j), (w, q) in via.items():
        adj.setdefault(i, []).append((j, w))
    dist, prev, todo, k = {start: 0.0}, {}, [(0.0, 0, start)], 0
    while todo:
        d, _, i = heapq.heappop(todo)
        if i == target:
            break
        if d > dist[i]:
            continue
        for j, w in adj.get(i, []):
            if d + w < dist.get(j, math.inf):
                dist[j], prev[j] = d + w, i
                k += 1
                heapq.heappush(todo, (d + w, k, j))
    if target not in dist:
        where = start_xy if start == S else verts[start][:2]
        raise SystemExit(f'no route along the lanes from {where} to {goal}')
    path, i = [target], target
    while i != start:
        i = prev[i]
        path.append(i)
    path.reverse()
    pts = [pos[i] for i in path if i not in (S, G)]
    if path[0] == S and len(path) > 1:
        pts.insert(0, via[(S, path[1])][1])         # where the robot joins the lane
    if path[-1] == G and len(path) > 1:
        pts.append(via[(path[-2], G)][1])           # where it leaves the lane for the goal point
    out = [p for n, p in enumerate(pts) if n == 0 or math.dist(p, pts[n - 1]) > 1e-6]
    return out, dist[target]


class LaneDrive(Node):
    def __init__(self, a, robot, route):
        super().__init__('lane_drive', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.a, self.route = a, route
        s = robot['spawn']
        self.spawn = (float(s['x']), float(s['y']), float(s.get('yaw', 0.0)))
        self.seg = 0                       # route segment the robot is on
        self.turning = False
        self.done = False
        self.t0 = None
        self.pub = self.create_publisher(Twist, f"/cmd_vel_iw_{robot['id']}", 10)
        self.create_subscription(Odometry, f"/chassis/odom_iw_{robot['id']}", self.on_odom, 10)

    def pose(self, msg):
        sx, sy, syaw = self.spawn
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        c, s = math.cos(syaw), math.sin(syaw)
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return sx + c * p.x - s * p.y, sy + s * p.x + c * p.y, syaw + yaw

    def lookahead(self, x, y):
        """Point `lookahead` metres further along the route from the robot's projection onto its segment; also
        advances self.seg past finished segments."""
        r = self.route
        while self.seg < len(r) - 2:
            (ax, ay), (bx, by) = r[self.seg], r[self.seg + 1]
            L2 = (bx - ax) ** 2 + (by - ay) ** 2
            if ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / L2 < 1.0 and math.dist((x, y), (bx, by)) > 0.15:
                break
            self.seg += 1
        (ax, ay), (bx, by) = r[self.seg], r[self.seg + 1]
        L = math.dist((ax, ay), (bx, by))
        t = max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / (L * L)))
        left, i, px, py = self.a.lookahead, self.seg, ax + t * (bx - ax), ay + t * (by - ay)
        while True:                         # walk `left` metres along the route, but stop at a sharp turn
            nx, ny = r[i + 1]
            d = math.dist((px, py), (nx, ny))
            if d >= left or i + 2 >= len(r) or self.sharp(i + 1):
                k = min(1.0, left / d) if d > 1e-9 else 1.0
                return px + k * (nx - px), py + k * (ny - py), i
            left -= d
            px, py, i = nx, ny, i + 1

    def sharp(self, i):
        """Does the route turn by more than 45 degrees at point i?"""
        (ax, ay), (bx, by), (cx, cy) = self.route[i - 1], self.route[i], self.route[i + 1]
        h1, h2 = math.atan2(by - ay, bx - ax), math.atan2(cy - by, cx - bx)
        return abs(math.remainder(h2 - h1, math.tau)) > math.radians(45)

    def on_odom(self, msg):
        if self.done:
            return
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.t0 = self.t0 if self.t0 is not None else now
        x, y, yaw = self.pose(msg)
        tx, ty, i = self.lookahead(x, y)
        # the goal counts only on the last segment: a tour may pass it, or start there, before the end
        to_goal = math.dist((x, y), self.route[-1]) if self.seg >= len(self.route) - 2 else math.inf
        cmd = Twist()
        if to_goal < self.a.tolerance:
            self.pub.publish(cmd)
            self.done = True
            self.get_logger().info(f'reached {self.a.goal} at ({x:.2f}, {y:.2f}) after {now - self.t0:.1f} s sim time, '
                                   f'{to_goal:.2f} m from it')
            if self.a.done_file:
                with open(self.a.done_file, 'w', encoding='utf-8') as f:
                    f.write(f'{self.a.goal} {now - self.t0:.1f}\n')
            return
        err = math.remainder(math.atan2(ty - y, tx - x) - yaw, math.tau)
        # turn in place when facing well away from the lane (corners), until lined up again
        self.turning = abs(err) > (math.radians(12) if self.turning else math.radians(40))
        if self.turning:
            cmd.angular.z = math.copysign(min(self.a.turn_rate, max(0.15, 1.5 * abs(err))), err)
        else:
            ld = max(0.3, math.dist((x, y), (tx, ty)))
            # slow down for the goal and for the next sharp turn
            corner = math.dist((x, y), self.route[i + 1]) if i + 2 < len(self.route) and self.sharp(i + 1) else math.inf
            v = min(self.a.speed, 0.6 * to_goal + 0.08, 0.6 * corner + 0.15) * max(0.3, math.cos(err))
            cmd.linear.x = v
            cmd.angular.z = max(-self.a.turn_rate, min(self.a.turn_rate, 2.0 * v * math.sin(err) / ld))
        self.pub.publish(cmd)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    try:
        from ament_index_python.packages import get_package_share_directory
        nav, rmf = get_package_share_directory('amr_navigation'), get_package_share_directory('amr_rmf_maps')
    except Exception:  # noqa: BLE001  (running from source without a sourced workspace)
        nav, rmf = os.path.join(here, '..'), os.path.join(here, '..', '..', 'amr_rmf_maps')
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--robot', default='iw_hub_1')
    ap.add_argument('--goal', default='C3_load',
                    help='nav graph waypoint (A1_load, makeup_1, park_11, ..., or x:y for the vertex nearest that '
                         'point), or several, comma-separated, for a tour')
    ap.add_argument('--speed', type=float, default=0.8, help='top speed on straight lanes (m/s)')
    ap.add_argument('--turn-rate', type=float, default=0.8, help='top turning rate (rad/s)')
    ap.add_argument('--lookahead', type=float, default=1.0, help='pure pursuit lookahead (m)')
    ap.add_argument('--tolerance', type=float, default=0.15, help='stop this close to the goal (m)')
    ap.add_argument('--done-file', default=None, help='file written when the goal is reached')
    ap.add_argument('--nav-graph', default=os.path.join(rmf, 'nav_graphs', '0.yaml'))
    ap.add_argument('--robots-file', default=os.path.join(nav, 'config', 'robots.yaml'))
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    with open(a.robots_file, 'r', encoding='utf-8') as f:
        robots = {r['name']: r for r in yaml.safe_load(f)['robots']}
    if a.robot not in robots:
        raise SystemExit(f'--robot {a.robot} not in {a.robots_file}')
    robot = robots[a.robot]
    spawn = (float(robot['spawn']['x']), float(robot['spawn']['y']))
    route, length, start = [], 0.0, f"park_{robot['id']}"
    for goal in [g.strip() for g in a.goal.split(',') if g.strip()]:
        leg, n = shortest_route(a.nav_graph, route[-1] if route else spawn, start, goal)
        route += leg[1:] if route and math.dist(route[-1], leg[0]) < 1e-6 else leg
        length, start = length + n, goal
    if math.dist(route[0], spawn) > 0.05:
        route.insert(0, spawn)               # start from where the robot stands
    rclpy.init()
    node = LaneDrive(a, robot, route)
    node.get_logger().info(f"{a.robot}: {len(route)} route points, {length:.1f} m along the lanes to {a.goal}: "
                           + ' -> '.join(f'({x:.1f}, {y:.1f})' for x, y in route))
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
