#!/usr/bin/env python3
"""Fake differential-drive base: lets the iw_hub model drive around in RViz without a robot or a simulator.

In : /cmd_vel (geometry_msgs/Twist)
Out: TF odom -> the configured base frame, /odom (nav_msgs/Odometry), /joint_states (drive wheels turn, casters swivel and roll,
     lift follows /cmd_vel linear.z: teleop_twist_keyboard t = up, b = down; static_joints held at 0)
Pure kinematics: no physics, no obstacles, no sensors. Stops if /cmd_vel is silent for cmd_timeout seconds.
Parameters: wheel_separation 0.47, wheel_radius 0.10 (agv_01), rate 50 Hz, cmd_timeout 0.5 s, odom_frame, base_frame.
"""
import math
import signal
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


class FakeBase(Node):
    def __init__(self):
        super().__init__('fake_base')
        p = self.declare_parameter
        self.sep = p('wheel_separation', 0.47).value
        self.r = p('wheel_radius', 0.10).value
        self.timeout = p('cmd_timeout', 0.5).value
        self.odom_frame, self.base_frame = p('odom_frame', 'odom').value, p('base_frame', 'base_footprint').value
        self.joints = [p('left_joint', 'left_drive_joint').value, p('right_joint', 'right_drive_joint').value]
        strings = lambda name: [s for s in p(name, [''], ParameterDescriptor(
            type=ParameterType.PARAMETER_STRING_ARRAY)).value if s]
        # passive trailing casters: swivel (vertical axis) + roll joint, pivot (x, y) in base_frame
        self.swivel_joints, self.roll_joints = strings('caster_swivel_joints'), strings('caster_roll_joints')
        xy = p('caster_xy', [0.0], ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE_ARRAY)).value
        self.caster_xy = [(xy[2 * i], xy[2 * i + 1]) for i in range(len(xy) // 2)]
        if not len(self.swivel_joints) == len(self.roll_joints) == len(self.caster_xy):
            self.get_logger().warn('caster_swivel_joints, caster_roll_joints and caster_xy differ in length: casters off')
            self.swivel_joints, self.roll_joints, self.caster_xy = [], [], []
        self.trail = p('caster_trail', 0.0272).value   # horizontal pivot -> wheel axle offset
        self.caster_r = p('caster_radius', 0.07).value
        self.swivel = [0.0] * len(self.caster_xy)
        self.roll = [0.0] * len(self.caster_xy)
        # prismatic lift driven by /cmd_vel linear.z (teleop_twist_keyboard: t = up, b = down), clamped to its limits
        self.lift_joint = p('lift_joint', '').value
        self.lift_min, self.lift_max = p('lift_min', 0.0).value, p('lift_max', 0.04).value
        self.lift_speed = p('lift_speed', 0.02).value   # m/s while the key is held
        self.lift = self.lift_min
        # any other movable joints: held at 0 so robot_state_publisher has TF for every link
        self.static_joints = strings('static_joints')
        self.x = self.y = self.yaw = 0.0
        self.wheel = [0.0, 0.0]
        self.cmd, self.cmd_t = Twist(), None
        self.last = self.get_clock().now()
        self.tfb = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(1.0 / p('rate', 50.0).value, self.step)
        self.get_logger().info('fake base ready: drive with  ros2 run teleop_twist_keyboard teleop_twist_keyboard'
                               + ('  (t / b: lift up / down)' if self.lift_joint else ''))

    def on_cmd(self, m):
        self.cmd, self.cmd_t = m, self.get_clock().now()

    def update_casters(self, v, w, dt, substeps=10):
        """Trailing caster with no side slip. Pivot velocity in base frame: vp = (v - w*py, w*px).
        Wheel heading h = (cos a, sin a), normal n = (-sin a, cos a), wheel trails the pivot by `trail` along -h.
        No lateral slip at the wheel  ->  da/dt = (vp . n) / trail - w ;  roll rate = (vp . h) / caster_radius.
        Returns the roll rates (rad/s)."""
        h, rates = dt / substeps, []
        for i, (px, py) in enumerate(self.caster_xy):
            vx, vy = v - w * py, w * px
            a = self.swivel[i]
            for _ in range(substeps):   # substeps: the short trail makes the swivel ODE stiff at 50 Hz
                lateral, along = -vx * math.sin(a) + vy * math.cos(a), vx * math.cos(a) + vy * math.sin(a)
                if along < 0 and abs(lateral) < 1e-6:   # wheel leading the pivot: unstable, a real caster flips
                    lateral = 1e-3
                a += (lateral / self.trail - w) * h
            self.swivel[i] = math.atan2(math.sin(a), math.cos(a))
            rates.append((vx * math.cos(a) + vy * math.sin(a)) / self.caster_r)
            self.roll[i] += rates[-1] * dt
        return rates

    def step(self):
        now = self.get_clock().now()
        dt = (now - self.last).nanoseconds * 1e-9
        self.last = now
        fresh = self.cmd_t is not None and (now - self.cmd_t).nanoseconds * 1e-9 < self.timeout
        v, w = (self.cmd.linear.x, self.cmd.angular.z) if fresh else (0.0, 0.0)
        # midpoint integration of the unicycle model
        mid = self.yaw + 0.5 * w * dt
        self.x += v * math.cos(mid) * dt
        self.y += v * math.sin(mid) * dt
        self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))
        self.wheel[0] += (v - w * self.sep / 2) / self.r * dt
        self.wheel[1] += (v + w * self.sep / 2) / self.r * dt
        stamp = now.to_msg()
        qz, qw = math.sin(self.yaw / 2), math.cos(self.yaw / 2)

        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, self.odom_frame, self.base_frame
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tfb.sendTransform(t)

        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, self.odom_frame, self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        self.odom_pub.publish(o)

        roll_speed = self.update_casters(v, w, dt)
        lift_names, lift_pos, lift_vel = [], [], []
        if self.lift_joint:
            vz = self.cmd.linear.z if fresh else 0.0
            prev = self.lift
            if vz:
                self.lift = min(self.lift_max, max(self.lift_min, self.lift + math.copysign(self.lift_speed, vz) * dt))
            lift_names, lift_pos, lift_vel = [self.lift_joint], [self.lift], [(self.lift - prev) / dt if dt else 0.0]
        n = len(self.static_joints)
        js = JointState(
            name=self.joints + self.swivel_joints + self.roll_joints + lift_names + self.static_joints,
            position=list(self.wheel) + self.swivel + self.roll + lift_pos + [0.0] * n,
            velocity=[(v - w * self.sep / 2) / self.r, (v + w * self.sep / 2) / self.r]
            + [0.0] * len(self.swivel) + roll_speed + lift_vel + [0.0] * n)
        js.header.stamp = stamp
        self.js_pub.publish(js)


def main():
    rclpy.init()
    try:
        rclpy.spin(FakeBase())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)


if __name__ == '__main__':
    main()
