"""Fleet bring-up: LiDAR mergers + shared map + one Nav2 stack per robot + RViz, for the robots in config/robots.yaml.

Start Isaac Sim first (tools/run_isaac_bridge.sh --cmd-vel-topic cmd_vel_iw_1), then:
  ros2 launch amr_navigation fleet.launch.py robots:=iw_hub_1      # robots present in the scene today
  ros2 launch amr_navigation fleet.launch.py                       # all of robots.yaml (once they are spawned)
  ros2 launch amr_navigation fleet.launch.py rviz:=false map:=/path/to/map.yaml

RViz (fixed frame "map") shows each robot's merged scan, planned path and footprint; its "2D Goal Pose" and
"2D Pose Estimate" tools act on the first robot listed. Goals for any robot from a terminal:
  ros2 action send_goal /iw_hub_1/navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 75.0, y: 5.0}, orientation: {w: 1.0}}}}"
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fleet_common import load_robots, rviz_config  # noqa: E402


def bringup(context):
    share = get_package_share_directory('amr_navigation')
    selection = LaunchConfiguration('robots').perform(context)
    robots_file = LaunchConfiguration('robots_file').perform(context)
    robots = load_robots(robots_file, selection)
    common = {'robots': selection, 'robots_file': robots_file}
    actions = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'lidar_merger.launch.py')),
                                 launch_arguments=common.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'navigation.launch.py')),
                                 launch_arguments={**common, 'map': LaunchConfiguration('map').perform(context),
                                                   'keepout_mask': LaunchConfiguration('keepout_mask').perform(context),
                                                   'keepout': LaunchConfiguration('keepout').perform(context)}.items()),
    ]
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                            arguments=['-d', rviz_config(robots)], parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory('amr_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='all', description="'all' or comma-separated robot names"),
        DeclareLaunchArgument('robots_file', default_value=os.path.join(share, 'config', 'robots.yaml')),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'airport_v5.yaml')),
        DeclareLaunchArgument('keepout_mask', default_value=os.path.join(share, 'maps', 'keepout_mask.yaml')),
        DeclareLaunchArgument('keepout', default_value='auto', description="'auto', 'true' or 'false'"),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=bringup),
    ])
