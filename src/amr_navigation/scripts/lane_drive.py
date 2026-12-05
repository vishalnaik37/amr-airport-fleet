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


def shortest_route(graph_file, start_xy, start_name, goal):
    """[(x, y), ...] along the nav graph from start_name (or the vertex nearest start_xy) to the waypoint `goal`
    (a name, or "x:y" for the vertex nearest that point)."""
    with open(graph_file, 'r', encoding='utf-8') as f:
        level = next(iter(yaml.safe_load(f)['levels'].values()))
    verts, lanes = level['vertices'], level['lanes']
    names = {v[2].get('name'): i for i, v in enumerate(verts) if v[2].get('name')}
    if goal not in names and ':' in goal:        # "x:y" = the graph vertex nearest that point
        gx, gy = (float(c) for c in goal.split(':'))
        names[goal] = min(range(len(verts)), key=lambda i: math.dist(verts[i][:2], (gx, gy)))
    if goal not in names:
        raise SystemExit(f"--goal {goal}: no such waypoint (known: {', '.join(sorted(names))})")
    start = names.get(start_name)
    if start is None and start_name and ':' in start_name:
        sx, sy = (float(c) for c in start_name.split(':'))
        start = min(range(len(verts)), key=lambda i: math.dist(verts[i][:2], (sx, sy)))
    if start is None:
        start = min(range(len(verts)), key=lambda i: math.dist(verts[i][:2], start_xy))
    adj = {i: [] for i in range(len(verts))}
    for a, b, _ in lanes:
        adj[a].append((b, math.dist(verts[a][:2], verts[b][:2])))
    dist, prev, todo = {start: 0.0}, {}, [(0.0, start)]
    while todo:
        d, i = heapq.heappop(todo)
        if i == names[goal]:
            break
        if d > dist[i]:
            continue
        for j, w in adj[i]:
            if d + w < dist.get(j, math.inf):
                dist[j], prev[j] = d + w, i
                heapq.heappush(todo, (d + w, j))
    if names[goal] not in dist:
        raise SystemExit(f'no route along the lanes from {verts[start][:2]} to {goal}')
    path, i = [names[goal]], names[goal]
    while i != start:
        i = prev[i]
        path.append(i)
    return [tuple(map(float, verts[i][:2])) for i in reversed(path)], dist[names[goal]]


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
