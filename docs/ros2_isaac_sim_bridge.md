# ROS 2 and Isaac Sim bridge

The AMR USD stage already contains Isaac ROS 2 graphs for odometry, TF, and
LiDAR. `tools/isaac_sim_ros2_bridge.py` enables the Isaac ROS 2 Bridge extension
and creates a runtime differential-drive graph for `/cmd_vel`, plus `/clock`
and `/joint_states` publishers. The stage itself is not modified.

This workspace uses ROS 2 Jazzy. Isaac Sim and ROS 2 must use the same
`ROS_DOMAIN_ID` and a compatible RMW/DDS implementation.

## Start the simulator

From the workspace root, in one terminal:

```bash
source /opt/ros/jazzy/setup.bash
/home/v-b-naik/isaacsim/python.sh tools/isaac_sim_ros2_bridge.py
```

By default this opens the airport scene `scene/airport_scene_v5.usd` (40 ROS-ready robots, only played). The robot
alone is `scene/archive/amr.usd`, with its articulation at `/Root/iw_hub_1`; the default wheel joint names and
geometry match this AMR. For a different stage or articulation path:

```bash
/home/v-b-naik/isaacsim/python.sh tools/isaac_sim_ros2_bridge.py \
  --scene /absolute/path/to/robot.usd \
  --robot-prim /World/iw_hub_1 \
  --left-wheel-joint left_wheel_joint \
  --right-wheel-joint right_wheel_joint
```

Use `--headless` to run without the Isaac Sim window.

## Start the ROS 2 side

In another terminal:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch amr_description isaac_bridge.launch.py
```

This starts `robot_state_publisher` with `use_sim_time:=true` and leaves
`/joint_states` to Isaac Sim. The bridge topics are:

| Direction | Topic | Type |
| --- | --- | --- |
| ROS 2 to Isaac Sim | `/cmd_vel` | `geometry_msgs/msg/Twist` |
| Isaac Sim to ROS 2 | `/clock` | `rosgraph_msgs/msg/Clock` |
| Isaac Sim to ROS 2 | `/joint_states` | `sensor_msgs/msg/JointState` |
| Isaac Sim to ROS 2 | `/odom`, `/tf` | `nav_msgs/msg/Odometry`, `tf2_msgs/msg/TFMessage` |
| Isaac Sim to ROS 2 | LiDAR topics configured in the USD stage | `sensor_msgs/msg/LaserScan` |

Check discovery and topic names with `ros2 topic list`, and confirm simulator
data with `ros2 topic echo /clock` and `ros2 topic echo /joint_states`.
`/clock` and joint states are published while the simulation is playing.
