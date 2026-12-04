#!/usr/bin/env python3
"""Turn Isaac Sim's partial RTX LiDAR scans into full 360 deg scans.

  ros2 run amr_navigation scan_accumulator.py --ros-args -p input:=/front_2d_lidar_iw_1 \
      -p output:=/iw_hub_1/front_scan_full -p use_sim_time:=true

Isaac Sim publishes a LaserScan every sim frame, holding only the beams swept during that frame (a 60 deg slice of the
10 Hz rotation at 60 Hz), although its header claims a full 0.1 s sweep. AMCL, the scan merger and the costmaps then
see a sixth of the surroundings at a time. (Setting omni:sensor:Core:accumulateOutputs on the LiDAR gives full scans
with every range at -1 in Isaac Sim 6.0, so it cannot be used.) This node keeps the last valid return of every beam
with its time and, once per rotation (`window`, default 0.1 s of sim time), publishes a scan with the beams seen in
that window; the rest are reported as no return (inf), as a real spinning LiDAR's sweep would be.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanAccumulator(Node):
    def __init__(self):
        super().__init__('scan_accumulator')
        self.input = self.declare_parameter('input', 'scan').value
        self.output = self.declare_parameter('output', 'scan_full').value
        self.window = float(self.declare_parameter('window', 0.1).value)
        self.pub = self.create_publisher(LaserScan, self.output, qos_profile_sensor_data)
        self.create_subscription(LaserScan, self.input, self.on_scan, qos_profile_sensor_data)
        self.ranges = self.stamps = None
        self.next_publish = None
        self.get_logger().info(f'{self.input} -> {self.output} (full scans every {self.window} s)')

    def on_scan(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        r = np.asarray(msg.ranges, dtype=np.float32)
        if self.ranges is None or len(self.ranges) != len(r) or (self.next_publish and t < self.next_publish - 1.0):
            # first scan, a new beam count, or sim time went backwards (Isaac Sim stopped / reset)
            self.ranges = np.full(len(r), np.inf, dtype=np.float32)
            self.stamps = np.full(len(r), -np.inf)
            self.next_publish = t + self.window
        valid = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        self.ranges[valid] = r[valid]
        self.stamps[valid] = t
        if t + 1e-6 < self.next_publish:
            return
        fresh = self.stamps > t - self.window - 1e-6
        out = LaserScan()
        out.header = msg.header
        out.angle_min, out.angle_max, out.angle_increment = msg.angle_min, msg.angle_max, msg.angle_increment
        out.time_increment, out.scan_time = msg.time_increment, self.window
        out.range_min, out.range_max = msg.range_min, msg.range_max
        out.ranges = np.where(fresh, self.ranges, np.inf).astype(np.float32).tolist()
        self.pub.publish(out)
        # next rotation; skip ahead if Isaac Sim fell behind by more than one window
        self.next_publish += self.window * max(1, math.floor((t - self.next_publish) / self.window) + 1)


def main():
    rclpy.init()
    node = ScanAccumulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
