"""Map the airport with one robot: its LiDAR merger + SLAM Toolbox (online async) on the merged scan.

  ros2 launch amr_navigation slam.launch.py                  # map with iw_hub_1
  ros2 launch amr_navigation slam.launch.py robot:=iw_hub_2

Drive the robot (lane_drive.py with a tour of goals, or teleop on /cmd_vel_iw_N), watch /map in RViz (fixed frame
"map"), then save:
  ros2 run nav2_map_server map_saver_cli -f src/amr_navigation/maps/airport_raw --ros-args -p use_sim_time:=true
and align it to the Isaac Sim world with prepare_map.py --spawn <the robot's spawn pose> (README, "Map the airport").
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fleet_common import load_robots, robot_params_text  # noqa: E402


def slam(context):
    share = get_package_share_directory('amr_navigation')
    robot_name = LaunchConfiguration('robot').perform(context)
    robot = load_robots(LaunchConfiguration('robots_file').perform(context), robot_name)[0]
    # slam_airport.yaml is written for iw_hub_1: retarget its frames and scan topic to the chosen robot
    with open(LaunchConfiguration('slam_params').perform(context), 'r', encoding='utf-8') as f:
        params = robot_params_text(f.read().replace('iw_hub_1', '<robot>'), robot, 'slam')
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'lidar_merger.launch.py')),
            launch_arguments={'robots': robot['name']}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('slam_toolbox'), 'launch',
                                                       'online_async_launch.py')),
            launch_arguments={'slam_params_file': params, 'use_sim_time': 'true'}.items()),
    ]


def generate_launch_description():
    share = get_package_share_directory('amr_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='iw_hub_1', description='Robot that maps (from robots.yaml)'),
        DeclareLaunchArgument('robots_file', default_value=os.path.join(share, 'config', 'robots.yaml')),
        DeclareLaunchArgument('slam_params', default_value=os.path.join(share, 'config', 'slam_airport.yaml')),
        OpaqueFunction(function=slam),
    ])
