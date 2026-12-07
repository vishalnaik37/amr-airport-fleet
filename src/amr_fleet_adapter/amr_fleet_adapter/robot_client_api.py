"""ROS 2 side of the fleet adapter: talks to each robot's Nav2 stack and Isaac Sim lift, keeps a simulated battery.

Per robot iw_hub_N (from amr_navigation/config/robots.yaml):
  pose     <- /iw_hub_N/amcl_pose            (geometry_msgs/PoseWithCovarianceStamped, map frame)
  goals    -> /iw_hub_N/navigate_to_pose     (nav2_msgs/action/NavigateToPose)
  speed    -> /iw_hub_N/speed_limit          (nav2_msgs/SpeedLimit, m/s; 0 = none): the nav-graph lane's speed limit
  lift     -> /iwhub_lift_N                  (std_msgs/Float64, metres; Isaac Sim lift graph)
Per dock (makeup_N / reclaim_N in the nav graph):
  belt     <- /belts/<dock>/running          (std_msgs/Bool, latched; missing = running). While a dock's belt is
                                             stopped, load / unload there waits (problem scenario "belt stopped")
Based on the RobotClientAPI of the Multi-AMR-Fleet-Coordination-Isaac-Sim-OpenRMF project.
"""
import math
import threading

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RobotState:
    """Everything the adapter knows about one robot."""

    def __init__(self, robot, initial_soc):
        self.name = robot['name']
        self.id = robot['id']
        bay = robot.get('bay') or robot.get('spawn', {})    # park_<id> in the nav graph (generate_nav_graph.py)
        self.charger_xy = (float(bay.get('x', 0.0)), float(bay.get('y', 0.0)))
        self.pose = None              # [x, y, yaw] in the map frame
        self.covariance = 0.0
        self.soc = initial_soc
        self.cmd_id = 0               # bumped on every navigate/stop, so stale Nav2 callbacks are ignored
        self.goal_handle = None
        self.goal = None              # [x, y, yaw] of the active Nav2 goal
        self.nav_done = False
        self.nav_failed = False
        self.retries_left = 0


class RobotAPI(Node):
    def __init__(self, robots, adapter_cfg, use_sim_time=True, docks=None):
        super().__init__('iw_hub_fleet_robot_api')
        if use_sim_time:
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self._lock = threading.Lock()
        self.cfg = adapter_cfg
        bat = adapter_cfg.get('battery_sim', {})
        self.robots = {r['name']: RobotState(r, float(bat.get('initial_soc', 1.0))) for r in robots}
        self.nav_clients, self.lift_pubs, self.speed_pubs = {}, {}, {}
        amcl_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name, st in self.robots.items():
            self.create_subscription(PoseWithCovarianceStamped, f'/{name}/amcl_pose',
                                     lambda msg, n=name: self._on_pose(n, msg), amcl_qos)
            self.nav_clients[name] = ActionClient(self, NavigateToPose, f'/{name}/navigate_to_pose')
            self.lift_pubs[name] = self.create_publisher(Float64, f'/iwhub_lift_{st.id}', 10)
            self.speed_pubs[name] = self.create_publisher(SpeedLimit, f'/{name}/speed_limit', amcl_qos)
        self.docks = dict(docks or {})                 # name -> (x, y)
        self.belt_running = {d: True for d in self.docks}
        for dock in self.docks:
            self.create_subscription(Bool, f'/belts/{dock}/running',
                                     lambda msg, d=dock: self._on_belt(d, msg), amcl_qos)
        self._last_battery_t = None
        self.create_timer(1.0, self._battery_tick)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)
        threading.Thread(target=self._executor.spin, daemon=True).start()

    # ---------------------------------------------------------------- state
    def _on_pose(self, name, msg):
        p = msg.pose.pose
        with self._lock:
            st = self.robots[name]
            new = [p.position.x, p.position.y, yaw_from_quaternion(p.orientation)]
            if st.pose is not None:   # battery drain with distance driven
                st.soc -= float(self.cfg.get('battery_sim', {}).get('drain_per_metre', 0.0)) * \
                    math.hypot(new[0] - st.pose[0], new[1] - st.pose[1])
            st.pose, st.covariance = new, msg.pose.covariance[0]
            st.soc = min(1.0, max(0.0, st.soc))

    def _battery_tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self._last_battery_t is None else max(0.0, now - self._last_battery_t)
        self._last_battery_t = now
        bat = self.cfg.get('battery_sim', {})
        with self._lock:
            for st in self.robots.values():
                if st.pose is None:
                    continue
                on_charger = math.hypot(st.pose[0] - st.charger_xy[0], st.pose[1] - st.charger_xy[1]) <= \
                    float(bat.get('charger_radius', 0.6))
                rate = float(bat.get('charge_per_second', 0.0)) if on_charger else \
                    -float(bat.get('drain_per_second', 0.0))
                st.soc = min(1.0, max(0.0, st.soc + rate * dt))

    def _on_belt(self, dock, msg):
        with self._lock:
            changed = self.belt_running.get(dock, True) != bool(msg.data)
            self.belt_running[dock] = bool(msg.data)
        if changed:
            self.get_logger().info(f'belt at {dock} {"running" if msg.data else "STOPPED"}')

    def stopped_belt_near(self, name):
        """The dock within dock_radius of the robot whose belt is stopped, or None."""
        radius = float(self.cfg.get('dock_radius', 1.5))
        with self._lock:
            pose = self.robots[name].pose
            if pose is None:
                return None
            for dock, (x, y) in self.docks.items():
                if not self.belt_running.get(dock, True) and math.hypot(pose[0] - x, pose[1] - y) <= radius:
                    return dock
        return None

    def data(self, name):
        """(pose [x, y, yaw], battery soc, covariance) or None until AMCL has published a pose."""
        with self._lock:
            st = self.robots[name]
            return None if st.pose is None else (list(st.pose), st.soc, st.covariance)

    # ---------------------------------------------------------------- navigation
    def navigate(self, name, pose):
        with self._lock:
            st = self.robots[name]
            st.cmd_id += 1
            st.goal, st.nav_done, st.nav_failed = list(pose), False, False
            st.retries_left = int(self.cfg.get('nav_retries', 3))
            cmd = st.cmd_id
        self._send_goal(name, pose, cmd)

    def _send_goal(self, name, pose, cmd):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose[0]), float(pose[1])
        goal.pose.pose.orientation.z = math.sin(float(pose[2]) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(pose[2]) / 2.0)
        client = self.nav_clients[name]
        if not client.server_is_ready():
            self.get_logger().warn(f'[{name}] navigate_to_pose server not ready; goal will be retried')
            with self._lock:
                self.robots[name].nav_failed = True
            return
        client.send_goal_async(goal).add_done_callback(lambda f: self._on_goal_response(name, cmd, f))

    def _on_goal_response(self, name, cmd, future):
        handle = future.result()
        with self._lock:
            st = self.robots[name]
            if cmd != st.cmd_id:
                if handle is not None and handle.accepted:
                    handle.cancel_goal_async()        # a newer command superseded this goal
                return
            if handle is None or not handle.accepted:
                st.nav_failed = True
                return
            st.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._on_result(name, cmd, f))

    def _on_result(self, name, cmd, future):
        status = future.result().status
        with self._lock:
            st = self.robots[name]
            if cmd != st.cmd_id:
                return
            st.goal_handle = None
            if status == GoalStatus.STATUS_SUCCEEDED:
                st.nav_done = True
            elif status != GoalStatus.STATUS_CANCELED:
                st.nav_failed = True

    def retry_if_failed(self, name):
        """Re-send an aborted/rejected goal while retries are left. Returns False once retries are used up."""
        with self._lock:
            st = self.robots[name]
            if not st.nav_failed or st.goal is None:
                return True
            if st.retries_left <= 0:
                return False
            st.retries_left -= 1
            st.nav_failed = False
            goal, cmd = list(st.goal), st.cmd_id
        self.get_logger().info(f'[{name}] Nav2 goal failed; retrying ({st.retries_left} left)')
        self._send_goal(name, goal, cmd)
        return True

    def navigation_result(self, name):
        """'reached', 'failed' (retries used up) or None while Nav2 is still on it.

        Nav2 can report a goal as reached while the AMCL pose is still more than goal_tolerance away (its goal checker
        uses the odometry-based TF, not the AMCL pose RMF sees; T15 F2: 0.62 m off, the task then waited for good).
        Such a goal is re-sent while retries are left; after that it counts as reached within accept_tolerance, and
        as failed beyond it (the adapter then raises an issue instead of waiting silently).
        """
        with self._lock:
            st = self.robots[name]
            if st.goal is None or st.pose is None:
                return None
            if st.nav_failed and st.retries_left <= 0:
                return 'failed'
            if not st.nav_done:
                return None
            off = math.hypot(st.pose[0] - st.goal[0], st.pose[1] - st.goal[1])
            if off <= float(self.cfg.get('goal_tolerance', 0.5)):
                return 'reached'
            if st.retries_left > 0:
                st.retries_left -= 1
                st.nav_done = False
                goal, cmd, left = list(st.goal), st.cmd_id, st.retries_left
            elif off <= float(self.cfg.get('accept_tolerance', 1.0)):
                self.get_logger().warn(f'[{name}] Nav2 reached the goal {off:.2f} m off by AMCL; accepting it')
                return 'reached'
            else:
                st.nav_failed = True
                return 'failed'
        self.get_logger().warn(f'[{name}] Nav2 reports the goal reached but AMCL puts the robot {off:.2f} m from it; '
                               f're-sending ({left} left)')
        self._send_goal(name, goal, cmd)
        return None

    def set_speed_limit(self, name, limit):
        """Nav2 speed limit in m/s (0 = none) for the lane the robot is about to drive."""
        self.speed_pubs[name].publish(SpeedLimit(percentage=False, speed_limit=float(limit or 0.0)))

    def moved_since(self, name, xy):
        """Distance (m) of the robot from xy, or 0 without a pose."""
        with self._lock:
            pose = self.robots[name].pose
        return 0.0 if pose is None else math.hypot(pose[0] - xy[0], pose[1] - xy[1])

    def stop(self, name):
        with self._lock:
            st = self.robots[name]
            st.cmd_id += 1
            st.goal, st.nav_done, st.nav_failed = None, False, False
            handle, st.goal_handle = st.goal_handle, None
        if handle is not None:
            handle.cancel_goal_async()

    # ---------------------------------------------------------------- lift
    def set_lift(self, name, height):
        self.lift_pubs[name].publish(Float64(data=float(height)))
