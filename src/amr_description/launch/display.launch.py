"""View the iw_hub robot model in RViz: standalone (fake base / sliders) or live from Isaac Sim.

Standalone (no robot, drivers or simulator needed):
  ros2 launch amr_description display.launch.py              # drive it: a fake diff-drive base follows /cmd_vel
      then, in a second terminal:  ros2 run teleop_twist_keyboard teleop_twist_keyboard   (t / b: lift up / down)
  ros2 launch amr_description display.launch.py drive:=false # model only, standing still
  ros2 launch amr_description display.launch.py drive:=false gui:=true   # + slider window for the wheel joints

With Isaac Sim (start the sim first: tools/run_isaac_bridge.sh, from the workspace root):
  ros2 launch amr_description display.launch.py isaac:=true
      Isaac Sim drives the robot and publishes /clock, /joint_states, the robot's whole TF tree
      (iw_hub_1/odom -> iw_hub_1/base_link -> ...), /chassis/odom_iw_1 and both LaserScans.
      This launch adds only /robot_description (for the RViz model), static TF for the two camera
      links Isaac does not publish, and RViz on sim time. drive / gui are ignored.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('amr_description')
    with open(os.path.join(share, 'urdf', 'iw_hub.urdf'), 'r', encoding='utf-8') as f:
        robot_description = f.read()
    L = LaunchConfiguration

    def when(expr):
        """IfCondition on a Python expression over the launch args isaac / drive / gui (as 'true'/'false')."""
        return IfCondition(PythonExpression([
            "(lambda isaac, drive, gui: ", expr, ")('", L('isaac'), "' == 'true', '", L('drive'),
            "' == 'true', '", L('gui'), "' == 'true')"]))

    def rviz(config, frame, condition, sim_time):
        return Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                    arguments=['-d', config, '-f', frame],
                    parameters=[{'use_sim_time': sim_time}], condition=condition)

    standalone = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'rsp.launch.py')),
                                 launch_arguments={'joint_state_publisher': 'false'}.items(),
                                 condition=when('not isaac')),
        # Drive the model root and publish joint states for its actual wheel joints.
        Node(package='amr_description', executable='fake_base.py', name='fake_base', output='screen',
             parameters=[{
                 'base_frame': 'iw_hub_1/base_link',
                 'left_joint': 'iw_hub_1/left_wheel_joint',
                 'right_joint': 'iw_hub_1/right_wheel_joint',
                 # rear casters: swivel pivots from the URDF swivel joint origins (chassis == base_link)
                 'caster_swivel_joints': ['iw_hub_1/left_swivel_joint', 'iw_hub_1/right_swivel_joint'],
                 'caster_roll_joints': ['iw_hub_1/left_caster_joint', 'iw_hub_1/right_caster_joint'],
                 'caster_xy': [-0.6500118, 0.0934576, -0.6500041, -0.0935007],
                 'caster_trail': 0.0272,
                 'caster_radius': 0.07,
                 # lift: teleop_twist_keyboard  t = up, b = down  (hold the key); limits from the URDF
                 'lift_joint': 'iw_hub_1/lift_joint',
                 'lift_min': 0.0,
                 'lift_max': 0.04,
                 'lift_speed': 0.05,
                 'wheel_radius': 0.08,
                 'wheel_separation': 0.5793,
             }],
             condition=when('not isaac and drive')),
        rviz(L('rviz_config'), 'odom', when('not isaac and drive'), False),
        # standing still: zero wheel angles, or sliders
        Node(package='joint_state_publisher', executable='joint_state_publisher', name='joint_state_publisher',
             condition=when('not isaac and not drive and not gui')),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             name='joint_state_publisher_gui', condition=when('not isaac and not drive and gui')),
        rviz(L('rviz_config'), 'iw_hub_1/base_link', when('not isaac and not drive'), False),
    ]

    isaac = [
        # /robot_description only: Isaac Sim already publishes every robot frame on /tf (with base_link, not
        # chassis, as the parent of the sensors), so this node's TF is sent to unused topics to avoid frames
        # with two parents.
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
             output='screen',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
             remappings=[('/tf', '/isaac_unused/tf'), ('/tf_static', '/isaac_unused/tf_static')],
             condition=when('isaac')),
        # The two stereo camera links are the only URDF links Isaac Sim does not publish (values from the URDF).
        *[Node(package='tf2_ros', executable='static_transform_publisher', name=f'{side}_camera_tf',
               arguments=['--x', '0.3150412', '--y', y, '--z', '0.054942',
                          '--roll', '1.5707964', '--pitch', '0', '--yaw', '-1.5707964',
                          '--frame-id', 'iw_hub_1/chassis', '--child-frame-id', f'iw_hub_1/camera_{side}'],
               parameters=[{'use_sim_time': True}], condition=when('isaac'))
          for side, y in (('left', '0.0831635'), ('right', '-0.0668366'))],
        rviz(L('isaac_rviz_config'), 'iw_hub_1/odom', when('isaac'), True),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('isaac', default_value='false',
                              description='true: visualise the robot live from Isaac Sim (no fake base, sim time)'),
        DeclareLaunchArgument('drive', default_value='true',
                              description='standalone: fake diff-drive base, /cmd_vel moves the robot'),
        DeclareLaunchArgument('gui', default_value='false',
                              description='standalone with drive:=false: joint_state_publisher_gui sliders'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(share, 'rviz', 'view_robot.rviz')),
        DeclareLaunchArgument('isaac_rviz_config', default_value=os.path.join(share, 'rviz', 'isaac_sim.rviz')),
        *standalone,
        *isaac,
    ])
