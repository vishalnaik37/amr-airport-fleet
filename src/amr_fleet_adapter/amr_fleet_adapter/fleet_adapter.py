"""Open-RMF fleet adapter (EasyFullControl) for the iw_hub fleet: RMF <-> one Nav2 stack per robot.

  ros2 run amr_fleet_adapter fleet_adapter                         # every robot in robots.yaml
  ros2 run amr_fleet_adapter fleet_adapter --robots iw_hub_1       # a subset (comma-separated)

The robot list comes from amr_navigation/config/robots.yaml (charger = park_<id>); fleet settings from
config/fleet_config.yaml; the nav graph from amr_rmf_maps/nav_graphs/0.yaml. A robot joins RMF when its first AMCL
pose arrives, so robots that are not in the scene yet are simply not used. perform_action "load" / "unload" wait for
the simulated crew and move the robot's lift; at a dock whose belt is stopped (/belts/<dock>/running false) they
pause until it runs again, and RMF is told the action will take longer.

Fleet rules added in task T16 (each fixes a failure found in T15, docs/results/t15_tests):
  * one robot at a time at a dock (F1): not here but in the nav graph, an Open-RMF mutex group over each dock spur
    (amr_rmf_maps airside_layout.yaml `one_robot`). Holding the robot's place in the traffic schedule while the
    action runs over (override_schedule) was tried first: Open-RMF then re-negotiated thousands of times and kept
    sending the waiting robot on into the dock box.
  * reached-but-off goals (F2): re-sent, then accepted within accept_tolerance, else reported (robot_client_api).
  * no-progress watchdog (F3): a robot with a navigation command that has not moved stuck_move_m in stuck_timeout_s
    is set to 'error' in Open-RMF and raises a 'robot_stuck' issue; both clear once it moves again.
  * off-lane report (F4): a robot more than off_lane_m from the lane it was sent along (Nav2 driving round an
    obstacle) raises an 'off_lane' issue, cleared when it is back on the lane.
  * lane speed limits (F5): the nav graph's lane speed_limit (the stand lanes) goes to Nav2 as /<robot>/speed_limit.
"""
import argparse
import datetime
import math
import os
import sys
import tempfile
import threading
import time

import rclpy
import rclpy.node
import rmf_adapter
import rmf_adapter.easy_full_control as rmf_easy
import rmf_adapter.robot_update_handle as rmf_handle
import yaml
from ament_index_python.packages import get_package_share_directory
from rmf_adapter import Adapter

from .robot_client_api import RobotAPI


def load_robots(robots_file, selection='all'):
    with open(robots_file, 'r', encoding='utf-8') as f:
        robots = yaml.safe_load(f)['robots']
    if selection.strip().lower() in ('', 'all'):
        return robots
    known = {r['name']: r for r in robots}
    wanted = [s.strip() for s in selection.split(',') if s.strip()]
    missing = [w for w in wanted if w not in known]
    if missing:
        raise SystemExit(f"--robots {selection}: {', '.join(missing)} not in {robots_file}")
    return [known[w] for w in wanted]


class RobotAdapter:
    """RMF callbacks and state updates for one robot."""

    def __init__(self, name, api, node, map_name, cfg, lane_speeds=None):
        self.name, self.api, self.node, self.map_name, self.cfg = name, api, node, map_name, cfg
        self.lane_speeds = lane_speeds or {}  # (from vertex, to vertex) -> speed limit (m/s) from the nav graph
        self.update_handle = None
        self.execution = None          # current RMF command (navigation leg or action)
        self.action = None             # (category, end time [s], lift height) while performing an action
        self.belt_wait = None          # (dock, remaining action s, since [s]) while a stopped belt pauses the action
        self.gave_up = False
        self.last_vertex = None        # nav-graph index of the last destination (start of the next lane)
        self.leg = None                # (start xy, destination xy) of the current navigation leg
        self.progress = None           # (xy, since [s]) last place the robot made progress from (watchdog)
        self.stuck = None              # (IssueTicket, xy) while reported stuck
        self.off_lane = None           # IssueTicket while reported off its lane
        self.off_since = None          # sim time the robot first went off its lane

    def now(self):
        return self.api.get_clock().now().nanoseconds * 1e-9

    def log_info(self, text):
        self.node.get_logger().info(f'[{self.name}] {text}')

    def log_warn(self, text):
        self.node.get_logger().warn(f'[{self.name}] {text}')

    # --- RMF callbacks -------------------------------------------------------
    def navigate(self, destination, execution):
        self.node.get_logger().info(f'[{self.name}] navigate to {destination.name or "waypoint"} '
                                    f'({destination.position[0]:.2f}, {destination.position[1]:.2f})')
        self.action, self.gave_up = None, False
        self.execution = execution
        data = self.api.data(self.name)
        start = tuple(data[0][:2]) if data else tuple(destination.position[:2])
        self.leg = (start, tuple(destination.position[:2]))
        self.progress = (start, self.now())
        limit = destination.speed_limit or 0.0
        if not limit and destination.graph_index is not None and self.last_vertex is not None:
            limit = self.lane_speeds.get((self.last_vertex, destination.graph_index), 0.0)
        self.api.set_speed_limit(self.name, limit)
        if limit:
            self.log_info(f'lane speed limit {limit:.2f} m/s')
        self.last_vertex = destination.graph_index
        self.api.navigate(self.name, destination.position)

    def stop(self, activity):
        if self.execution is not None and self.execution.identifier.is_same(activity):
            self.node.get_logger().info(f'[{self.name}] stop requested by RMF')
            self.execution, self.action, self.leg = None, None, None
            self.api.stop(self.name)

    def execute_action(self, category, description, execution):
        duration = float(self.cfg.get('action_durations', {}).get(category, 10.0))
        lift = self.cfg.get('lift_heights', {}).get(category)
        now = self.now()
        self.node.get_logger().info(f'[{self.name}] action "{category}" for {duration:.0f} s')
        self.execution, self.action, self.belt_wait, self.leg = execution, (category, now + duration, lift), None, None
        execution.update_remaining_time(datetime.timedelta(seconds=duration))

    def belt_paused(self, now):
        """True while the action waits for a stopped belt at the robot's dock (load / unload only)."""
        category, end, lift = self.action
        dock = self.api.stopped_belt_near(self.name) if category in ('load', 'unload') else None
        if dock is not None:
            if self.belt_wait is None:
                self.belt_wait = (dock, max(0.0, end - now), now)
                self.node.get_logger().warn(f'[{self.name}] belt at {dock} stopped: "{category}" paused')
            # RMF: still the same work left, plus an unknown wait; report the remaining work time
            self.execution.update_remaining_time(datetime.timedelta(seconds=self.belt_wait[1]))
            return True
        if self.belt_wait is not None:
            dock, remaining, since = self.belt_wait
            self.action = (category, now + remaining, lift)
            self.belt_wait = None
            self.node.get_logger().info(f'[{self.name}] belt at {dock} running again after {now - since:.0f} s: '
                                        f'"{category}" resumed ({remaining:.0f} s left)')
        return False

    # --- watchdog (F3) and off-lane report (F4) ------------------------------
    def issue(self, tier, category, detail):
        try:
            return self.update_handle.more().create_issue(tier, category, detail)
        except Exception as e:  # noqa: BLE001
            self.log_warn(f'could not raise the {category} issue: {e}')
            return None

    def resolve(self, ticket, detail):
        if ticket is not None:
            try:
                ticket.resolve(detail)
            except Exception as e:  # noqa: BLE001
                self.log_warn(f'could not resolve an issue: {e}')

    def watch(self, pose, now):
        xy = (pose[0], pose[1])
        if self.stuck is not None:                       # reported: clear once the robot is moving again
            if self.api.moved_since(self.name, self.stuck[1]) >= float(self.cfg.get('unstuck_move_m', 0.5)):
                self.resolve(self.stuck[0], {'message': 'moving again'})
                self.update_handle.more().override_status(None)
                self.stuck, self.progress = None, (xy, now)
                self.log_info('moving again: issue robot_stuck resolved, status back to normal')
            return
        navigating = self.execution is not None and self.action is None
        if not navigating:
            self.progress = None
            return
        if self.progress is None or self.api.moved_since(self.name, self.progress[0]) >= \
                float(self.cfg.get('stuck_move_m', 0.3)):
            self.progress = (xy, now)
            return
        waited = now - self.progress[1]
        if waited >= float(self.cfg.get('stuck_timeout_s', 45.0)):
            detail = {'message': f'{self.name} has not moved for {waited:.0f} s with a navigation command',
                      'position': [round(xy[0], 2), round(xy[1], 2)],
                      'destination': [round(v, 2) for v in self.leg[1]] if self.leg else None}
            ticket = self.issue(rmf_handle.Tier.Error, 'robot_stuck', detail)
            self.update_handle.more().override_status('error')
            self.stuck = (ticket, xy)
            self.log_warn(f'no progress for {waited:.0f} s at ({xy[0]:.2f}, {xy[1]:.2f}): status error, '
                          'issue robot_stuck raised')

    def watch_lane(self, pose, now):
        def seg_dist(p, a, b):
            ax, ay, bx, by = a[0], a[1], b[0], b[1]
            dx, dy = bx - ax, by - ay
            ll = dx * dx + dy * dy
            k = 0.0 if ll == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / ll))
            return math.hypot(p[0] - ax - k * dx, p[1] - ay - k * dy)

        d = seg_dist(pose, *self.leg) if self.leg is not None and self.action is None else 0.0
        limit = float(self.cfg.get('off_lane_m', 0.8))
        if d > limit:
            self.off_since = self.off_since or now
            if self.off_lane is None and now - self.off_since >= float(self.cfg.get('off_lane_s', 2.0)):
                detail = {'message': f'{self.name} is {d:.1f} m off the lane it was sent along (something on the '
                                     'lane?); it is driving round it',
                          'position': [round(pose[0], 2), round(pose[1], 2)],
                          'lane': [[round(v, 2) for v in p] for p in self.leg]}
                self.off_lane = self.issue(rmf_handle.Tier.Warning, 'off_lane', detail)
                self.log_warn(f'{d:.2f} m off its lane at ({pose[0]:.2f}, {pose[1]:.2f}): issue off_lane raised')
        elif d < limit / 2.0 or self.leg is None:
            self.off_since = None
            if self.off_lane is not None:
                self.resolve(self.off_lane, {'message': 'back on the lane'})
                self.off_lane = None
                self.log_info('back on its lane: issue off_lane resolved')

    # --- periodic update -----------------------------------------------------
    def state(self):
        data = self.api.data(self.name)
        if data is None:
            return None, 0.0
        pose, soc, cov = data
        return rmf_easy.RobotState(self.map_name, pose, soc), cov

    def update(self):
        state, cov = self.state()
        if state is None or self.update_handle is None:
            return
        now = self.now()
        # 1. finish the current command (from Nav2's result / the action timer), whatever AMCL's uncertainty
        if self.execution is not None:
            if self.action is not None:
                paused = self.belt_paused(now)
                category, end, lift = self.action
                if not paused and now >= end:
                    if lift is not None:
                        self.api.set_lift(self.name, lift)
                    self.node.get_logger().info(f'[{self.name}] action "{category}" done')
                    self.execution.finished()
                    self.execution, self.action = None, None
            else:
                self.api.retry_if_failed(self.name)
                result = self.api.navigation_result(self.name)
                if result == 'reached':
                    self.node.get_logger().info(f'[{self.name}] reached waypoint ({state.position[0]:.2f}, '
                                                f'{state.position[1]:.2f})')
                    self.execution.finished()
                    self.execution, self.leg = None, None
                elif result == 'failed' and not self.gave_up:
                    self.gave_up = True
                    self.node.get_logger().warn(f'[{self.name}] Nav2 could not reach the waypoint; '
                                                'leaving it to RMF to re-plan')
        self.watch(state.position, now)
        self.watch_lane(state.position, now)
        # 2. report the pose to RMF, unless AMCL is badly lost (a wrong pose would mislead the traffic schedule)
        if cov > float(self.cfg.get('max_pose_covariance', 2.0)):
            self.node.get_logger().warn(f'[{self.name}] AMCL x-variance {cov:.2f} m^2 too high; holding the '
                                        'last pose in RMF', throttle_duration_sec=10.0)
            return
        activity = self.execution.identifier if self.execution is not None else None
        self.update_handle.update(state, activity)


def main(argv=sys.argv):
    rclpy.init(args=argv)
    rmf_adapter.init_rclcpp()

    nav_share = get_package_share_directory('amr_navigation')
    share = get_package_share_directory('amr_fleet_adapter')
    maps_share = get_package_share_directory('amr_rmf_maps')
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--robots', default='all', help="'all' or comma-separated robot names")
    ap.add_argument('--robots_file', default=os.path.join(nav_share, 'config', 'robots.yaml'))
    ap.add_argument('--fleet_config', default=os.path.join(share, 'config', 'fleet_config.yaml'))
    ap.add_argument('--nav_graph', default=os.path.join(maps_share, 'nav_graphs', '0.yaml'))
    ap.add_argument('--server_uri', default=None, help='RMF API server websocket, e.g. ws://localhost:8000/_internal')
    ap.add_argument('--no_sim_time', action='store_true', help='use wall time instead of Isaac Sim /clock')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv)[1:])

    robots = load_robots(a.robots_file, a.robots)
    with open(a.nav_graph, 'r', encoding='utf-8') as f:
        graph = yaml.safe_load(f)
    docks = {v[2]['name']: (float(v[0]), float(v[1])) for level in graph['levels'].values()
             for v in level['vertices'] if str(v[2].get('name', '')).startswith(('makeup_', 'reclaim_'))}
    lane_speeds = {(int(l[0]), int(l[1])): float(l[2].get('speed_limit') or 0.0) for level in graph['levels'].values()
                   for l in level['lanes'] if len(l) > 2 and float(l[2].get('speed_limit') or 0.0) > 0.0}
    with open(a.fleet_config, 'r', encoding='utf-8') as f:
        config = yaml.safe_load(f)
    cfg = config.pop('adapter', {})
    config['rmf_fleet']['robots'] = {r['name']: {'charger': f"park_{r['id']}", 'responsive_wait': False}
                                     for r in robots}
    fd, merged = tempfile.mkstemp(prefix='iw_hub_fleet_', suffix='.yaml')
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        yaml.safe_dump(config, f, sort_keys=False)

    server_uri = a.server_uri or None             # '' from the launch file = no API server
    fleet_config = rmf_easy.FleetConfiguration.from_config_files(merged, a.nav_graph, server_uri)
    if fleet_config is None:
        raise SystemExit(f'Open-RMF could not parse {a.fleet_config} (merged: {merged}) with {a.nav_graph}')
    fleet_config.default_max_merge_waypoint_distance = float(cfg.get('max_merge_waypoint_distance', 0.5))
    fleet_config.default_max_merge_lane_distance = float(cfg.get('max_merge_lane_distance', 1.0))

    fleet_name = config['rmf_fleet']['name']
    use_sim_time = not a.no_sim_time
    node = rclpy.node.Node(f'{fleet_name}_command_handle')
    # Adapter.make() returns None if it cannot find the RMF traffic schedule in time (slow DDS discovery when the
    # whole fleet starts at once): keep trying instead of failing.
    adapter, attempt = None, 0
    while adapter is None and rclpy.ok():
        attempt += 1
        adapter = Adapter.make(f'{fleet_name}_fleet_adapter')
        if adapter is None:
            node.get_logger().warn(f'RMF traffic schedule not found yet (attempt {attempt}); is rmf_core running? '
                                   'retrying in 2 s')
            time.sleep(2.0)
    if adapter is None:
        return
    if use_sim_time:
        node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        adapter.node.use_sim_time()
    fleet_handle = adapter.add_easy_fleet(fleet_config)
    api = RobotAPI(robots, cfg, use_sim_time, docks)
    map_name = cfg.get('map_name', 'L1')
    robot_adapters = {r['name']: RobotAdapter(r['name'], api, node, map_name, cfg, lane_speeds) for r in robots}
    adapter.start()
    node.get_logger().info(f'{fleet_name}: {len(robots)} robots configured; each joins RMF when its AMCL pose '
                           f'arrives (nav graph {a.nav_graph})')

    def update_loop():
        period = 1.0 / float(config['rmf_fleet'].get('robot_state_update_frequency', 10.0))
        while rclpy.ok():
            for name, rob in robot_adapters.items():
                try:
                    if rob.update_handle is None:
                        state, _ = rob.state()
                        if state is not None:
                            callbacks = rmf_easy.RobotCallbacks(rob.navigate, rob.stop, rob.execute_action)
                            rob.update_handle = fleet_handle.add_robot(
                                name, state, fleet_config.get_known_robot_configuration(name), callbacks)
                            node.get_logger().info(f'[{name}] joined RMF at ({state.position[0]:.2f}, '
                                                   f'{state.position[1]:.2f})')
                    else:
                        rob.update()
                except Exception as e:  # noqa: BLE001  keep the other robots running
                    node.get_logger().error(f'[{name}] update failed: {e}')
            time.sleep(period)

    threading.Thread(target=update_loop, daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
