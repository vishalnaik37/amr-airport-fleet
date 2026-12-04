"""Merge each AMR's front + rear 2D LiDAR into one 360 deg scan: /<name>/scan_merged_1 in frame <name>/base_link.

  ros2 launch amr_navigation lidar_merger.launch.py                    # every robot in config/robots.yaml
  ros2 launch amr_navigation lidar_merger.launch.py robots:=iw_hub_1   # a subset (comma-separated)

Starts one ira_laser_tools laserscan_multi_merger per robot (namespace <name>). Each merger waits until both input
scans exist, so it can be started before Isaac Sim. With accumulate:=true (default) each LiDAR first goes through a
scan_accumulator (/<name>/front_scan_full, /<name>/back_scan_full): Isaac Sim publishes only the slice of the
rotation swept in one sim frame, and the accumulator turns those slices into one full scan per rotation.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fleet_common import load_robots  # noqa: E402


def mergers(context):
    robots = load_robots(LaunchConfiguration('robots_file').perform(context),
                         LaunchConfiguration('robots').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    accumulate = LaunchConfiguration('accumulate').perform(context).lower() == 'true'
    actions = []
    for robot in robots:
        name, rid = robot['name'], robot['id']
        inputs = [f'/front_2d_lidar_iw_{rid}', f'/back_2d_lidar_iw_{rid}']
        if accumulate:
            full = [f'/{name}/front_scan_full', f'/{name}/back_scan_full']
            for side, src, dst in zip(('front', 'back'), inputs, full):
                actions.append(Node(package='amr_navigation', executable='scan_accumulator.py',
                                    name=f'{side}_scan_accumulator', namespace=name, output='screen',
                                    parameters=[{'use_sim_time': use_sim_time, 'input': src, 'output': dst,
                                                 'window': 0.1}]))
            inputs = full
        actions.append(Node(
            package='ira_laser_tools',
            executable='laserscan_multi_merger',
            name='laserscan_multi_merger',
            namespace=name,
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'laserscan_topics': ' '.join(inputs),
                'destination_frame': f"{robot['name']}/base_link",
                'scan_destination_topic': f"/{robot['name']}/scan_merged_1",
                'cloud_destination_topic': f"/{robot['name']}/merged_cloud",
                'angle_min': -3.141592,
                'angle_max': 3.141592,
                'angle_increment': 0.0058,   # ~0.33 deg, 1084 beams per merged scan
                'scan_time': 0.1,            # both LiDARs run at 10 Hz (scene/archive/amr.usd)
                'range_min': 0.12,
                'range_max': 40.0,           # LiDAR far range in scene/archive/amr.usd
            }],
        ))
    return actions


def generate_launch_description():
    share = get_package_share_directory('amr_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='all', description="'all' or comma-separated robot names"),
        DeclareLaunchArgument('robots_file', default_value=os.path.join(share, 'config', 'robots.yaml'),
                              description='Fleet list: name, id, spawn pose per robot'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use Isaac Sim /clock'),
        DeclareLaunchArgument('accumulate', default_value='true',
                              description="assemble Isaac Sim's partial LiDAR scans into full rotations first"),
        OpaqueFunction(function=mergers),
    ])
