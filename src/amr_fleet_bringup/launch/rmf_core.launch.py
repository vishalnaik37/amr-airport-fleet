"""Open-RMF core for the airport: traffic schedule, task dispatcher, mutex group supervisor and nav graph visualisation
(sim time). The mutex group supervisor grants the nav graph's mutex groups (task T16: one robot at a time on the
loading lane and dock box, dock_hatch, and on the reclaim spur, dock_south_corner); without it a robot that needs a
mutex group would wait for it for good.

  ros2 launch amr_fleet_bringup rmf_core.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('bidding_time_window', default_value='2.0',
                              description='s the dispatcher waits for fleet bids before assigning a task'),
        DeclareLaunchArgument('visualize', default_value='true', description='publish nav graph markers for RViz'),
        DeclareLaunchArgument('server_uri', default_value='', description='websocket for dispatch states; empty = off'),
        Node(package='rmf_traffic_ros2', executable='rmf_traffic_schedule', name='rmf_traffic_schedule_primary',
             output='screen', parameters=[sim]),
        Node(package='rmf_task_ros2', executable='rmf_task_dispatcher', name='rmf_dispatcher_node', output='screen',
             parameters=[sim, {'bidding_time_window': LaunchConfiguration('bidding_time_window'),
                               'server_uri': LaunchConfiguration('server_uri')}]),
        Node(package='rmf_fleet_adapter', executable='mutex_group_supervisor', name='mutex_group_supervisor',
             output='screen', parameters=[sim]),
        Node(package='rmf_visualization_navgraphs', executable='navgraph_visualizer_node',
             name='navgraph_visualizer', output='log', parameters=[sim, {'initial_map_name': 'L1'}],
             condition=IfCondition(LaunchConfiguration('visualize'))),
    ])
