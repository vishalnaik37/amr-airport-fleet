"""Nav2 for the fleet: one shared map server plus one Nav2 stack per robot in config/robots.yaml.

  ros2 launch amr_navigation navigation.launch.py                       # every robot in robots.yaml
  ros2 launch amr_navigation navigation.launch.py robots:=iw_hub_1      # a subset (comma-separated)
  ros2 launch amr_navigation navigation.launch.py map:=/path/to/map.yaml

Per robot (namespace iw_hub_N): AMCL, planner, controller (Regulated Pure Pursuit), smoother, behaviours, BT navigator,
waypoint follower, velocity smoother, collision monitor and two lifecycle managers. Actions: /iw_hub_N/navigate_to_pose and
/iw_hub_N/navigate_through_poses; AMCL publishes /iw_hub_N/amcl_pose and map -> iw_hub_N/odom.
Unlike nav2_bringup, TF is NOT namespaced: Isaac Sim publishes every robot's frames on the shared /tf.
Keep-out zones (aircraft): with maps/keepout_mask.yaml present (make_keepout_mask.py), one mask server and one
costmap filter info server serve the whole fleet and every robot's costmaps apply Nav2's KeepoutFilter.
Velocity chain: controller -> velocity smoother -> collision monitor -> /cmd_vel_iw_N. The collision monitor (task T16)
slows the robot to half speed while anything the LiDAR sees is within 0.6 m of its body (people, obstacles: T15 F4/F5);
collision_monitor:=false drives the robot straight from the velocity smoother, as before T16.
Needs the merged scans (lidar_merger.launch.py) and Isaac Sim running; fleet.launch.py starts everything.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fleet_common import load_robots, robot_params_file  # noqa: E402

NAV_NODES = [
    # (package, executable, node name, extra remappings)
    ('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_smoother', 'smoother_server', 'smoother_server', []),
    ('nav2_planner', 'planner_server', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', []),
    ('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower', []),
    ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_collision_monitor', 'collision_monitor', 'collision_monitor', []),   # publishes /cmd_vel_iw_N itself
]


def fleet_nav(context):
    robots = load_robots(LaunchConfiguration('robots_file').perform(context),
                         LaunchConfiguration('robots').perform(context))
    template = LaunchConfiguration('params_template').perform(context)
    log_level = LaunchConfiguration('log_level').perform(context)
    args = ['--ros-args', '--log-level', log_level]
    mask = LaunchConfiguration('keepout_mask').perform(context)
    keepout = LaunchConfiguration('keepout').perform(context).lower()
    use_keepout = keepout == 'true' or (keepout == 'auto' and os.path.isfile(mask))
    if keepout == 'true' and not os.path.isfile(mask):
        raise RuntimeError(f'keepout:=true but the mask {mask} does not exist (make_keepout_mask.py)')

    actions = [
        # One map for the whole fleet on /map (frame "map", aligned with the Isaac Sim world)
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'use_sim_time': True, 'yaml_filename': LaunchConfiguration('map').perform(context),
                          'topic_name': 'map', 'frame_id': 'map'}], arguments=args),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
             output='screen', parameters=[{'use_sim_time': True, 'autostart': True,
                                           'node_names': ['map_server'] + (['keepout_mask_server',
                                                                            'keepout_filter_info_server']
                                                                           if use_keepout else [])}]),
    ]
    if use_keepout:
        # One keep-out mask for the whole fleet; every robot's costmaps read /costmap_filter_info
        actions += [
            Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server', output='screen',
                 parameters=[{'use_sim_time': True, 'yaml_filename': mask, 'topic_name': 'keepout_filter_mask',
                              'frame_id': 'map'}], arguments=args),
            Node(package='nav2_map_server', executable='costmap_filter_info_server',
                 name='keepout_filter_info_server', output='screen',
                 parameters=[{'use_sim_time': True, 'type': 0, 'filter_info_topic': 'costmap_filter_info',
                              'mask_topic': 'keepout_filter_mask', 'base': 0.0, 'multiplier': 1.0}], arguments=args),
        ]
    # Without the mask the costmaps get no `filters` line: an empty list ([]) has no type, and the planner and
    # controller servers abort on it (InvalidParameterValueException).
    filters = '["keepout_filter"]' if use_keepout else None
    monitor = LaunchConfiguration('collision_monitor').perform(context).lower() == 'true'
    nodes = [n for n in NAV_NODES if monitor or n[2] != 'collision_monitor']
    for robot in robots:
        ns, rid = robot['name'], robot['id']
        params = robot_params_file(template, robot, 'nav2', {'<filters>': filters})
        actions.append(Node(package='nav2_amcl', executable='amcl', name='amcl', namespace=ns, output='screen',
                            parameters=[params], arguments=args))
        for pkg, exe, name, remaps in nodes:
            if name == 'velocity_smoother' and not monitor:   # last stage of the chain: drive the Isaac Sim robot
                remaps = remaps + [('cmd_vel_smoothed', f'/cmd_vel_iw_{rid}')]
            actions.append(Node(package=pkg, executable=exe, name=name, namespace=ns, output='screen',
                                parameters=[params], arguments=args, remappings=remaps))
        actions += [
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
                 namespace=ns, output='screen',
                 parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['amcl'], 'bond_timeout': 10.0}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                 namespace=ns, output='screen',
                 parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 10.0,
                              'node_names': [n[2] for n in nodes]}]),
        ]
    return actions


def generate_launch_description():
    share = get_package_share_directory('amr_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='all', description="'all' or comma-separated robot names"),
        DeclareLaunchArgument('robots_file', default_value=os.path.join(share, 'config', 'robots.yaml')),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'airport.yaml'),
                              description='Airport map in Isaac Sim world coordinates (default: maps/airport.yaml, the '
                                          'SLAM map; maps/airport_v5.yaml is built from the scene)'),
        DeclareLaunchArgument('params_template', default_value=os.path.join(share, 'config', 'nav2_template.yaml')),
        DeclareLaunchArgument('keepout_mask', default_value=os.path.join(share, 'maps', 'keepout_mask.yaml'),
                              description='Keep-out mask from make_keepout_mask.py (aligned with the map)'),
        DeclareLaunchArgument('keepout', default_value='auto',
                              description="'auto' (use the mask if the file exists), 'true' or 'false'"),
        DeclareLaunchArgument('collision_monitor', default_value='true',
                              description='slow down near anything the LiDAR sees (T16); false: as before T16'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=fleet_nav),
    ])
