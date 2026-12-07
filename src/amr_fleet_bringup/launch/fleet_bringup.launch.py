"""Whole fleet in one command: LiDAR mergers + shared map + Nav2 per robot + RViz + Open-RMF core + fleet adapter.

Start Isaac Sim first, then:
  ros2 launch amr_fleet_bringup fleet_bringup.launch.py                      # the fleet: iw_hub_1..10 (north + west lot)
  ros2 launch amr_fleet_bringup fleet_bringup.launch.py robots:=iw_hub_1     # robots present in the scene
  ros2 launch amr_fleet_bringup fleet_bringup.launch.py robots:=all          # all 40 in robots.yaml
  ros2 launch amr_fleet_bringup fleet_bringup.launch.py rviz:=false map:=/path/to/map.yaml
  ros2 launch amr_fleet_bringup fleet_bringup.launch.py server_uri:=ws://localhost:7878   # state to fleet_monitor

Then send work:
  ros2 run amr_fleet_tasks dispatch_bag_run --type departure --stand B2
  ros2 run amr_fleet_tasks flight_scheduler
"""
import os

from ament_index_python.packages import get_package_share_directory

FLEET = ','.join(f'iw_hub_{i}' for i in range(1, 11))   # the 10-AMR fleet
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav = get_package_share_directory('amr_navigation')
    here = get_package_share_directory('amr_fleet_bringup')
    L = LaunchConfiguration
    return LaunchDescription([
        # The fleet is 10 AMRs (decided 7 Dec): iw_hub_1..6 in the north lot, 7..10 in the west lot. The scene and
        # robots.yaml keep all 40 (the east depot, iw_hub_11..40, is not used); robots:=all starts them all.
        DeclareLaunchArgument('robots', default_value=FLEET,
                              description="the fleet (iw_hub_1..10), 'all' (40) or comma-separated robot names"),
        DeclareLaunchArgument('map', default_value=os.path.join(nav, 'maps', 'airport.yaml')),
        DeclareLaunchArgument('keepout_mask', default_value=os.path.join(nav, 'maps', 'keepout_mask.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('keepout', default_value='auto',
                              description="aircraft keep-out filter: 'auto' (if the mask file exists), 'true', 'false'"),
        DeclareLaunchArgument('server_uri', default_value='',
                              description='websocket the adapter and dispatcher stream task and fleet state to, e.g. '
                                          'ws://localhost:7878 (ros2 run amr_fleet_tasks fleet_monitor); empty = off'),
        DeclareLaunchArgument('navigation', default_value='true',
                              description='start the mergers and Nav2 (false: only RMF + adapter)'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'fleet.launch.py')),
                                 launch_arguments={'robots': L('robots'), 'map': L('map'), 'rviz': L('rviz'),
                                                   'keepout_mask': L('keepout_mask'),
                                                   'keepout': L('keepout')}.items(),
                                 condition=IfCondition(L('navigation'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(here, 'launch', 'rmf_core.launch.py')),
                                 launch_arguments={'server_uri': L('server_uri')}.items()),
        # start the adapter once the RMF schedule is up (it also retries on its own if discovery is slow)
        TimerAction(period=5.0, actions=[
            Node(package='amr_fleet_adapter', executable='fleet_adapter', name='iw_hub_fleet_adapter',
                 output='screen', arguments=['--robots', L('robots'), '--server_uri', L('server_uri')])]),
    ])
