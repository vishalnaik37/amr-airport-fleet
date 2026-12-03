"""iw_hub robot model: robot_state_publisher (base_link -> sensors).

ros2 launch amr_description rsp.launch.py   [use_sim_time:=false]  [joint_state_publisher:=false]
The robot's drivers publish the rest: /scan, /camera*/image_raw + camera_info, /odom + TF odom -> iw_hub_1/base_link,
and drive the wheels from /cmd_vel. If the motor driver publishes no /joint_states, set joint_state_publisher:=true so the
two wheel frames exist (RViz shows the model complete; the stack itself does not need them).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('amr_description')
    urdf_path = os.path.join(share, 'urdf', 'iw_hub.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_desc = urdf_file.read()
    L = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('joint_state_publisher', default_value='false',
                              description='publish zero wheel joint states (when the motor driver does not)'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
             output='screen', parameters=[{'robot_description': robot_desc, 'use_sim_time': L('use_sim_time')}]),
        Node(package='joint_state_publisher', executable='joint_state_publisher', name='joint_state_publisher',
             output='screen', parameters=[{'use_sim_time': L('use_sim_time')}],
             condition=IfCondition(L('joint_state_publisher'))),
    ])
