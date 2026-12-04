# AMR fleet – ROS 2 Jazzy + Isaac Sim

Drive the iw_hub AMRs in the Isaac Sim airport from ROS 2: by keyboard, or with Nav2 for the whole fleet
(mapping, localisation and navigation per robot, see [Fleet navigation](#fleet-navigation-amr_navigation)).

## Build

```bash
cd ~/AMR_fleet/ros2_ws_1
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

`-DPython3_EXECUTABLE=/usr/bin/python3` is needed because `~/.local/bin/python3.11` (uv) comes first on `PATH` and
lacks `catkin_pkg`. The `cbs` alias in `~/.bashrc` already includes it.

## Run: Isaac Sim + ROS 2 + RViz

Use three terminals, each started in `~/AMR_fleet/ros2_ws_1`.

**1. Isaac Sim with the ROS 2 bridge**

```bash
tools/run_isaac_bridge.sh
```

Opens the airport scene `scene/merge_airport.usd`, connects the robot to ROS 2 and presses Play. Wait for
`Isaac Sim ROS 2 bridge ready` in the output. Add `--headless` to run without the Isaac Sim window.

To load only the robot, without the airport:

```bash
tools/run_isaac_bridge.sh --scene scene/amr.usd --robot-prim /Root/iw_hub_1
```

**5-AMR airport scene** (`scene/airport_scene_5amr_v3`): open
`scene/airport_scene_5amr_v3/airport_scene_5amr_v3.usda` in Isaac Sim and press Play, or

```bash
tools/run_isaac_bridge.sh --scene scene/airport_scene_5amr_v3/airport_scene_5amr_v3.usda
```

Each robot `iw_hub_N` (N = 1..5) has its own topics: `/cmd_vel_iw_N` (drive), `/chassis/odom_iw_N`,
`/front_2d_lidar_iw_N`, `/back_2d_lidar_iw_N`, `/iwhub_lift_N` (lift height, `std_msgs/Float64` in metres),
`/iw_hub_N/joint_states`, and TF frames `iw_hub_N/odom → iw_hub_N/base_link → …`; the scene publishes `/clock`.

```bash
ros2 topic pub -r 10 /cmd_vel_iw_3 geometry_msgs/msg/Twist "{linear: {x: 0.4}}"   # drive robot 3
ros2 topic pub --once /iwhub_lift_2 std_msgs/msg/Float64 "{data: 0.04}"           # raise robot 2's lift
```

The `.usda` is a small wrapper made by `tools/make_scene_ros_ready.py`: it sub-layers the exported scene unchanged
and adds the `/World/ROS2_Bridge` graph (`/clock`, joint states). Edits saved in Isaac Sim go to the wrapper. For a
new scene export, run it once (a `.usdz` is extracted to a folder first; a few seconds, no rendering):

```bash
~/isaacsim/python.sh tools/make_scene_ros_ready.py scene/<new_export>.usdz    # or a .usd root layer
```

It also lists every robot's topics and frames and warns if two robots share one. Export scenes as `.usd`
(File → Collect As) rather than `.usdz`: `.usdz` exports over 2 GiB are cut off at 2 GiB and cannot be opened
(`airport_scene_5amr_v3.usdz` lost a few dozen textures at the cut, mainly passengers' clothing and the dome
light; geometry, physics, robots and graphs are complete).
The extracted scene (~2 GB) is not in git; share it alongside the repo.

The launcher finds Isaac Sim in `~/isaacsim`, `/opt/isaacsim`, `/isaac-sim` or an Omniverse Launcher install
(`~/.local/share/ov/pkg/isaac-sim-*`). If yours is elsewhere, point it at the folder that contains `python.sh`:

```bash
export ISAACSIM_PATH=/path/to/isaacsim     # e.g. add to ~/.bashrc
```

It works from any directory, and passes other options to `tools/isaac_sim_ros2_bridge.py`
(`tools/run_isaac_bridge.sh --help` lists them).

**2. RViz**

```bash
source install/setup.bash
ros2 launch amr_description display.launch.py isaac:=true
```

Shows the robot model, both LiDAR scans and the odometry trail, on sim time. `isaac:=true` is required: without it
the launch file starts its own fake robot, which also listens to `/cmd_vel`.

**3. Keyboard control**

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keep this terminal focused while pressing keys:

| Key | Action |
|---|---|
| `i` / `,` | forward / backward |
| `j` / `l` | turn left / right on the spot |
| `u` `o` `m` `.` | curves |
| `k` | **stop** |
| `q` / `z` | all speeds +10 % / −10 % (starts at 0.5 m/s) |

**Always stop with `k`.** Isaac Sim keeps executing the last `/cmd_vel` it received, so closing the teleop terminal
leaves the robot driving. To stop it from any terminal:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

### Without the keyboard

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.0}}"   # Ctrl+C, then stop as above
ros2 topic pub --once /iwhub_lift_1 std_msgs/msg/Float64 "{data: 0.04}"   # lift up (0.0 – 0.04 m)
ros2 topic pub --once /iwhub_lift_1 std_msgs/msg/Float64 "{data: 0.0}"    # lift down
```

### Topics

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → Isaac Sim (drive) |
| `/iwhub_lift_1` | `std_msgs/Float64` | ROS → Isaac Sim (lift height, m) |
| `/clock` | `rosgraph_msgs/Clock` | Isaac Sim → ROS |
| `/joint_states` | `sensor_msgs/JointState` | Isaac Sim → ROS |
| `/chassis/odom_iw_1` | `nav_msgs/Odometry` | Isaac Sim → ROS |
| `/tf` | `tf2_msgs/TFMessage` | Isaac Sim → ROS (`iw_hub_1/odom` → `iw_hub_1/base_link` → …) |
| `/front_2d_lidar_iw_1`, `/back_2d_lidar_iw_1` | `sensor_msgs/LaserScan` | Isaac Sim → ROS |

### Check the connection

```bash
ros2 topic list                                   # must include /clock, /cmd_vel, /chassis/odom_iw_1
ros2 topic echo --once /chassis/odom_iw_1 --field pose.pose.position
```

With the Isaac Sim window open, the simulation runs slower than real time (about 40 % on this laptop), so the robot
covers less distance per wall-clock second than the commanded speed suggests.

## Fleet navigation (`amr_navigation`)

Nav2 for the whole fleet, generated from one robot list. 40 AMRs are configured (`iw_hub_1` … `iw_hub_40`, one
parking bay each); add more by adding entries.

| File | What it is |
|---|---|
| `config/robots.yaml` | The fleet: name (`iw_hub_N`), topic id (`N`), Isaac Sim spawn pose. Every launch file loops over it |
| `config/nav2_template.yaml` | Nav2 parameters written once; `<robot>`, `<id>` and the spawn pose are filled in per robot |
| `config/slam_airport.yaml` | SLAM Toolbox settings for mapping |
| `launch/lidar_merger.launch.py` | Front + rear LiDAR → `/iw_hub_N/scan_merged_1`, one merger per robot |
| `launch/slam.launch.py` | Mapping with one robot: its merger + SLAM Toolbox |
| `launch/navigation.launch.py` | Shared map server + one Nav2 stack per robot (AMCL, planner, Regulated Pure Pursuit controller, …) |
| `launch/fleet.launch.py` | Everything for navigation: mergers + Nav2 + RViz (RViz config generated from `robots.yaml`) |
| `scripts/prepare_map.py` | Aligns a saved SLAM map with the Isaac Sim world and grows it to cover the robots' area |

Every launch file takes `robots:=all` (default) or a comma-separated subset, e.g. `robots:=iw_hub_1`.
**Only `iw_hub_1` exists in `scene/merge_airport.usd` today**, so use `robots:=iw_hub_1` until the other 39 are
spawned in Isaac Sim. Nav2 drives each robot on `/cmd_vel_iw_N`, so start the bridge with
`--cmd-vel-topic cmd_vel_iw_1`.

### 1. Map the airport (once)

```bash
tools/run_isaac_bridge.sh --cmd-vel-topic cmd_vel_iw_1                       # terminal 1: Isaac Sim
ros2 launch amr_navigation slam.launch.py                                     # terminal 2: merger + SLAM
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_iw_1   # terminal 3
```

Watch `/map` grow in RViz (fixed frame `map`). Drive slowly along the terminal, the stands and the aircraft; SLAM
only adds a scan after about 0.5 m or 30° of movement. Do not restart Isaac Sim while mapping. Then save and prepare:

```bash
ros2 run nav2_map_server map_saver_cli -f src/amr_navigation/maps/airport_raw --ros-args -p use_sim_time:=true
ros2 run amr_navigation prepare_map.py --map src/amr_navigation/maps/airport_raw.yaml \
  --out src/amr_navigation/maps/airport.yaml --spawn 57 57.5 1.5708 --robots src/amr_navigation/config/robots.yaml \
  --resolution 0.1
ros2 run amr_navigation make_keepout_mask.py --map src/amr_navigation/maps/airport.yaml \
  --zones src/amr_navigation/config/keepout_zones.yaml --out src/amr_navigation/maps/keepout_mask.yaml
cbs        # installs the new map and keep-out mask
```

`--spawn X Y YAW` is the `robots.yaml` spawn pose of the robot that made the map (above: `iw_hub_1`, facing north):
SLAM starts the map where that robot stood, facing the way it faced, so the script rotates the map by YAW and shifts it
by (X, Y) to get Isaac Sim world coordinates, which is what `robots.yaml` and AMCL use. The script also grows the map to cover every spawn
point: SLAM leaves out open apron where the LiDAR hits nothing, and Nav2 cannot plan for a robot standing outside the
map. The `maps/airport.yaml` in the repo today is an early, almost empty test map; make a new one before navigating.

### 2. Navigate

```bash
tools/run_isaac_bridge.sh --cmd-vel-topic cmd_vel_iw_1                       # terminal 1
ros2 launch amr_navigation fleet.launch.py robots:=iw_hub_1                   # terminal 2
```

RViz opens on the map with each robot's scan, planned path and footprint. Its **2D Goal Pose** tool sends a goal to the
first robot listed. For any robot, from a terminal:

```bash
ros2 action send_goal /iw_hub_1/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 75.0, y: 5.0}, orientation: {w: 1.0}}}}"
```

Each robot gets `/iw_hub_N/navigate_to_pose`, `/iw_hub_N/navigate_through_poses` and `/iw_hub_N/amcl_pose`, the
interfaces the Open-RMF fleet adapter uses. TF is not namespaced: Isaac Sim publishes every robot's frames on the
shared `/tf` (`map → iw_hub_N/odom → iw_hub_N/base_link`).

For a whole-airport map (stands included) add `--bounds -95 -5 110 105 --resolution 0.1` to `prepare_map.py`: the
bounds cover the stands, lanes and bays, and 0.1 m cells keep each costmap at ~3 M cells instead of ~11 M (there are
two per robot). `make_keepout_mask.py` warns about any zone outside the map.

**Keep-out zones** (`config/keepout_zones.yaml`): one rectangle per aircraft (its outline in the scene + 1 m). The
LiDARs only see the tyres, so without them Nav2 would plan under fuselages and wings. When `maps/keepout_mask.yaml`
exists, `navigation.launch.py` loads it and every robot's costmaps apply Nav2's `KeepoutFilter`
(`keepout:=false` turns it off). Update the zones when the scene changes and regenerate the mask.

### Adding robots

Add an entry to `config/robots.yaml` (name `iw_hub_N`, id `N`, spawn pose) and rebuild. The robot must exist in
Isaac Sim with the same topic scheme as `iw_hub_1`: `/front_2d_lidar_iw_N`, `/back_2d_lidar_iw_N`,
`/chassis/odom_iw_N`, `/cmd_vel_iw_N` and frames `iw_hub_N/…`.

## Fleet management (Open-RMF)

Open-RMF assigns bag runs to robots, books their lanes and resolves conflicts; each robot's Nav2 drives it.
Install RMF once: `sudo apt install ros-jazzy-rmf-dev`.

| Package | What it is |
|---|---|
| `amr_rmf_maps` | Airside layout (`config/airside_layout.yaml`), generator, and the RMF nav graph `nav_graphs/0.yaml` |
| `amr_fleet_adapter` | EasyFullControl fleet adapter: RMF ↔ `/iw_hub_N/navigate_to_pose`, `/iw_hub_N/amcl_pose`, lift |
| `amr_fleet_tasks` | Bag-run requests: `dispatch_bag_run` (one-off) and `flight_scheduler` (flight plan) |
| `amr_fleet_bringup` | `fleet_bringup.launch.py`: mergers + Nav2 + RViz + RMF core + adapter in one command |

### Nav graph

One-way loop: Lane 1 east (y 33, by the terminal) and Lane 2 west (y 38, by the stands), joined at x −90 and
x 104, plus cross-overs Lane 2 → Lane 1. Each stand (A1, B2, C3) has a down lane from Lane 1 to `<stand>_load`
(outside the aircraft keep-out zone) and an exit back to Lane 2. Docks `makeup_1..3` (departure bags) and
`reclaim_1..3` (arrival bags) sit on short spurs from Lane 1. Every robot has a bay `park_<id>` at its
`robots.yaml` spawn pose, which is also its charger. Bays are grouped into parking lots (`parking` in
`config/airside_layout.yaml`):

* **north** — `iw_hub_1..5`, where `scene/airport_scene_5amr_v3` places them: two columns (x 57 and 59) of bays 2 m
  apart, facing north. An aisle runs beside each column (x 55 and x 61), a cross aisle joins them at y 55, and a
  two-way spine at x 61 leads down across Lane 2 to Lane 1.
* **grid** — `iw_hub_6..40`: a 10 × 4 grid east of the terminal (y 4.79..13.79), with aisles between row pairs and
  a spine at x 67 up to Lane 1.

When the scene or `robots.yaml` changes, edit `config/airside_layout.yaml` and regenerate:

```bash
ros2 run amr_rmf_maps generate_nav_graph.py     # from the workspace root: writes src/amr_rmf_maps/nav_graphs/0.yaml
cbs
```

### Run the fleet

```bash
tools/run_isaac_bridge.sh --cmd-vel-topic cmd_vel_iw_1                          # terminal 1: Isaac Sim
ros2 launch amr_fleet_bringup fleet_bringup.launch.py robots:=iw_hub_1           # terminal 2: everything else
```

Robots join RMF as soon as their AMCL pose arrives, so robots listed in `robots.yaml` but missing from the scene are
simply not used. Then send work (terminal 3):

```bash
ros2 run amr_fleet_tasks dispatch_bag_run --type departure --stand B2               # makeup dock -> B2
ros2 run amr_fleet_tasks dispatch_bag_run --type arrival --stand C3 --dock reclaim_2   # C3 -> reclaim_2
ros2 run amr_fleet_tasks flight_scheduler --dry_run                                   # show the sample timetable
ros2 run amr_fleet_tasks flight_scheduler                                             # send it (config/flights.yaml)
```

A bag run is an RMF compose task: go to the pick-up place → `load`, go to the drop-off → `unload`. The adapter
simulates the crew (`action_durations` in `amr_fleet_adapter/config/fleet_config.yaml`) and moves the robot's
lift on `/iwhub_lift_N` (up after loading, down after unloading). Idle robots return to their bay (RMF finishing
request `park`). The Isaac Sim robot has no battery, so the adapter simulates one (drains with distance and time,
charges on the bay) and RMF sends robots to charge at 20 %.

Monitor: `ros2 topic echo /fleet_states` (robot positions, battery, task) and `/task_api_responses`.

## Run: RViz only (no Isaac Sim)

```bash
ros2 launch amr_description display.launch.py                          # fake base: drive with teleop (t / b = lift)
ros2 launch amr_description display.launch.py drive:=false             # model only
ros2 launch amr_description display.launch.py drive:=false gui:=true   # joint sliders
```

## Troubleshooting

- **`nvidia-smi`: "Driver/library version mismatch", or Isaac Sim shows nothing:** the NVIDIA driver was updated
  without a reboot. Reboot.
- **Robot does not move:** `ros2 topic list` must show `/clock`; if not, Isaac Sim has not finished loading or is
  not playing.
- **`colcon build` fails with `No module named 'catkin_pkg'`:** build with
  `--cmake-args -DPython3_EXECUTABLE=/usr/bin/python3` (see Build).
