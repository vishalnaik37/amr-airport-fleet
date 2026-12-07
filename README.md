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

## Docker: the ROS 2 side in a container, Isaac Sim on the host

Everything ROS 2 (Nav2, SLAM Toolbox, Open-RMF, the fleet adapter, bag-run tasks, scenarios, RViz) can run in a
ROS 2 Jazzy container instead of a host install; Isaac Sim stays on the machine (it needs the GPU and its own
install). Needs Docker with Compose (user in the `docker` group).

```bash
tools/ros_docker.sh build                  # once: image amr_fleet_ros:jazzy (~6 GB), then colcon builds the workspace in it
tools/ros_docker.sh colcon build           # after code changes
tools/ros_docker.sh shell                  # a shell inside, ROS 2 and the workspace sourced
tools/ros_docker.sh <command...>           # any command inside, e.g.:
tools/ros_docker.sh ros2 launch amr_fleet_bringup fleet_bringup.launch.py robots:=iw_hub_1,iw_hub_2 rviz:=false
tools/ros_docker.sh ros2 run amr_fleet_tasks dispatch_bag_run --type departure --stand B2
tools/run_scenario.sh belt_stopped --docker   # a T14 scenario: Isaac Sim on the host, the ROS 2 side in containers
```

Isaac Sim on the host is started as before (`tools/run_isaac_bridge.sh`). Without a sourced ROS 2 install it uses the
Jazzy libraries that come with Isaac Sim (Fast DDS), so the host needs no ROS 2 at all.

How it fits together ([docker/](docker)):

* **Image** ([Dockerfile](docker/Dockerfile)): `ros:jazzy-ros-base` plus every dependency of the packages in `src/`
  (rosdep reads their `package.xml`), both DDS implementations and RViz. It holds no project code; rebuild it only
  when a `package.xml` gains a dependency (`tools/ros_docker.sh build`).
* **Workspace**: mounted from the host at the same path, so paths (maps, scenario files, `docs/results`) are the same
  inside and out. colcon builds it inside into Docker volumes for `build/`, `install/` and `log/`, apart from the
  host's own build (`tools/ros_docker.sh clean` deletes them). The container runs as you, so files it writes are yours.
  Folders outside the workspace are not visible inside; mount more with `AMR_DOCKER_MOUNTS=/dir1:/dir2
  tools/ros_docker.sh ...` (`run_scenario.sh --docker` does this itself for an `--out` folder elsewhere).
* **DDS** ([compose.yaml](docker/compose.yaml)): host network and host IPC, so discovery and Fast DDS shared memory
  reach Isaac Sim; `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` (default `rmw_fastrtps_cpp`, as Isaac Sim) are passed
  through. If topics are listed but no data arrives, try `FASTDDS_BUILTIN_TRANSPORTS=UDPv4 tools/ros_docker.sh ...`
  (and the same for Isaac Sim).
* **RViz**: the container opens windows on your display as you (if `xhost` does not already list
  `SI:localuser:<you>`, run `xhost +SI:localuser:$(id -un)` once per login), e.g.
  `tools/ros_docker.sh ros2 launch amr_fleet_bringup fleet_bringup.launch.py robots:=iw_hub_1`, or watch a scenario
  with `tools/run_scenario.sh robot_breakdown --docker --rviz`. When the host has `/dev/dri`, it is passed in
  ([compose.dri.yaml](docker/compose.dri.yaml)) so RViz renders on the GPU (Mesa) instead of the CPU.
* `src/topic_based_ros2_control` (git-ignored, left over in some checkouts) is skipped in the container
  ([colcon_defaults.yaml](docker/colcon_defaults.yaml)).

## Run: Isaac Sim + ROS 2 + RViz

Use three terminals, each started in `~/AMR_fleet/ros2_ws_1`.

**1. Isaac Sim with the ROS 2 bridge**

```bash
tools/run_isaac_bridge.sh
```

Opens the airport scene `scene/airport_scene_v5.usd` (40 AMRs `iw_hub_1..40`, already ROS-ready: each listens on
`/cmd_vel_iw_N`, and the scene publishes `/clock` and `/iw_hub_N/joint_states` for robots 1–5) and presses Play.
The scene is one self-contained file (flattened, 137 MB) plus its textures in `scene/textures/` (1.8 GB, not in
git: copy that folder next to the scene). Older scenes are in `scene/archive/`, among them
`airport_scene_v5_layered.usd`, the earlier v5 that sub-layered `airport_scene_5amr_v4.usdz`.
Wait for `Isaac Sim ROS 2 bridge ready` in the output. The single-robot scene is still available with
`--scene scene/archive/merge_airport.usd`. Add `--headless` to run without the Isaac Sim window.

To load only the robot, without the airport:

```bash
tools/run_isaac_bridge.sh --scene scene/archive/amr.usd --robot-prim /Root/iw_hub_1
```

**5-AMR airport scene** (`scene/archive/airport_scene_5amr_v3`): open
`scene/archive/airport_scene_5amr_v3/airport_scene_5amr_v3.usda` in Isaac Sim and press Play, or

```bash
tools/run_isaac_bridge.sh --scene scene/archive/airport_scene_5amr_v3/airport_scene_5amr_v3.usda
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
| `config/robots.yaml` | The fleet: name (`iw_hub_N`), topic id (`N`), Isaac Sim spawn pose, optional RMF parking bay. Every launch file loops over it |
| `config/nav2_template.yaml` | Nav2 parameters written once; `<robot>`, `<id>` and the spawn pose are filled in per robot |
| `config/slam_airport.yaml` | SLAM Toolbox settings for mapping |
| `launch/lidar_merger.launch.py` | Front + rear LiDAR → `/iw_hub_N/scan_merged_1`, one merger per robot |
| `launch/slam.launch.py` | Mapping with one robot: its merger + SLAM Toolbox |
| `launch/navigation.launch.py` | Shared map server + one Nav2 stack per robot (AMCL, planner, Regulated Pure Pursuit controller, …) |
| `launch/fleet.launch.py` | Everything for navigation: mergers + Nav2 + RViz (RViz config generated from `robots.yaml`) |
| `scripts/prepare_map.py` | Aligns a saved SLAM map with the Isaac Sim world and grows it to cover the robots' area |

Every launch file takes `robots:=all` (default) or a comma-separated subset, e.g. `robots:=iw_hub_1`.
All 40 robots exist in `scene/airport_scene_v5.usd` at their `robots.yaml` spawn poses. With the single-robot
`scene/archive/merge_airport.usd`, use `robots:=iw_hub_1` and start the bridge with `--cmd-vel-topic cmd_vel_iw_1`.

### 1. Map the airport (once)

The default map of every launch file is `maps/airport.yaml`, the SLAM map of the whole airport (T10, below).
`maps/airport_v5.yaml` is built from the scene geometry at robot height, already in Isaac Sim world coordinates (no
driving, no alignment): the reference the SLAM map is checked against, and usable with `map:=`. Rebuild it when the
scene changes (~9 min):

```bash
~/isaacsim/python.sh tools/make_map_from_scene.py      # scene/airport_scene_v5.usd -> src/amr_navigation/maps/airport_v5
ros2 run amr_navigation make_keepout_mask.py --map src/amr_navigation/maps/airport.yaml \
  --zones src/amr_navigation/config/keepout_zones.yaml --out src/amr_navigation/maps/keepout_mask.yaml
cbs        # installs the new map and keep-out mask
```

The SLAM map (T10), `maps/airport.yaml`, covers the whole airport and was made like this (~55 min):

```bash
tools/run_isaac_bridge.sh --headless --robots 1 --no-avatars                  # terminal 1: Isaac Sim, iw_hub_1 only
ros2 launch amr_navigation slam.launch.py                                     # terminal 2: merger + SLAM
ros2 run amr_navigation lane_drive.py --robot iw_hub_1 --speed 0.7 --turn-rate 0.5 \
  --goal C3_load,reclaim_1,-85:-24.5,park_7,A1_load,B2_load,makeup_1,park_40,park_1   # terminal 3: 1123 m of lanes
```

`lane_drive.py` drives the robot along the nav graph lanes: stand C3, down Connect_East to reclaim_1, round the whole
south forecourt and up Connect_West (`-85:-24.5` = the lane vertex nearest that point), the west lot, stands A1 and
B2, the baggage hatch, the east depot and back to its bay (1834 s of simulation time). To drive by hand instead:
`ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_iw_1`; drive slowly, SLAM only adds
a scan after about 0.5 m or 30° of movement. Watch `/map` grow in RViz (fixed frame `map`). Do not restart Isaac Sim
while mapping. Then save and prepare:

```bash
ros2 run nav2_map_server map_saver_cli -f src/amr_navigation/maps/airport_raw --ros-args -p use_sim_time:=true
ros2 run amr_navigation prepare_map.py --map src/amr_navigation/maps/airport_raw.yaml \
  --out src/amr_navigation/maps/airport.yaml --spawn 57 57.5 1.5708 --robots src/amr_navigation/config/robots.yaml \
  --resolution 0.1 --clean \
  --erase 64.68 -32.2 65.68 27.07 --erase -63.32 -32.2 -62.32 27.07 \
  --erase 61.8 26.07 65.68 27.07 --erase -63.32 26.07 -60.3 27.07 \
  --free-lanes src/amr_rmf_maps/nav_graphs/0.yaml     # --erase: slab edges, see below
ros2 run amr_navigation make_keepout_mask.py --map src/amr_navigation/maps/airport.yaml \
  --zones src/amr_navigation/config/keepout_zones.yaml --out src/amr_navigation/maps/keepout_mask.yaml
cbs        # installs the new map and keep-out mask
```

`--spawn X Y YAW` is the `robots.yaml` spawn pose of the robot that made the map (above: `iw_hub_1`, facing north):
SLAM starts the map where that robot stood, facing the way it faced, so the script rotates the map by YAW and shifts it
by (X, Y) to get Isaac Sim world coordinates, which is what `robots.yaml` and AMCL use. The script also grows the map to cover every spawn
point: SLAM leaves out open apron where the LiDAR hits nothing, and Nav2 cannot plan for a robot standing outside the
map. `--clean` fills the streaks and specks of unknown that SLAM leaves in open apron (its rays miss cells at long
range: gaps up to 2 cells wide and pockets up to 1 m² bounded by free cells) and removes lone wall cells with only
free space around them; unknown next to walls is kept. On the repo's map that made 288 m² free and removed 7 lone
wall cells. `--erase XMIN YMIN XMAX YMAX` (repeatable) frees the wall cells inside a world rectangle, before
`--clean`: walls SLAM drew that are not there for the robots (the slab edges below). `--free-lanes NAV_GRAPH` makes
the unknown cells within 1.5 m (`--lane-width 3.0`) of every nav graph lane free, also before `--clean`: on open
apron the LiDAR hits nothing, so SLAM left stretches of the painted lanes unknown (most of Connect_East, x 105, and
the forecourt ends), and Nav2's NavFn planner failed there ("Failed to create a plan from potential"). Wall cells are
never changed, and live obstacles still come from the LiDAR. On the repo's map it freed 682 m².

Check the SLAM map against the scene-built one (`tools/compare_maps.py`, which also draws
[docs/results/slam/airport_slam_vs_scene.png](docs/results/slam/airport_slam_vs_scene.png): scene walls black, SLAM
walls red):

```bash
python3 tools/compare_maps.py --map src/amr_navigation/maps/airport.yaml \
  --truth src/amr_navigation/maps/airport_v5.yaml --overlay docs/results/slam/airport_slam_vs_scene.png
```

For the repo's map (the whole airport: x -98..117, y -33..97; 10 853 m² free after `--free-lanes`, all four sides of the terminal):
95.3 % of its walls lie within 0.1 m of the scene walls and 100 % within 0.5 m, with no offset (best fit 0.00 m,
0.00°).

**Slab edges.** The terminal stands on a forecourt slab (x -62.8..65.2, y -32.9..26.6) with no collider. Its rim
used to be 0.17 m high, just above the LiDAR plane (z 0.163 m), and the LiDAR caught it whenever the robot pitched:
in 27–31 % of the scans taken near it. SLAM drew dotted lines 4 m outside the hall's east and west walls and short
bars across the hatch spur at y 26.6, about 900 wall cells. For Nav2 those were walls on the static map: the global
planner was blocked along 95 % of the east edge and 46 % of the west edge, and squeezed through gaps in the lines.
The obstacle layer would also have marked the same rim from live scans. The scene now scales the slab to 0.7 of its
height (`xformOp:scale` on `/World/airport_big/Airport_terminal/Forecourt/Forecourt`): rim 0.12 m, surface 0.106 m,
both below the LiDAR. A drive from park_1 to makeup_1 and back (2124 scans in range of the east edge) now has no
returns from it, and the `--erase` rectangles above remove the old lines from the map, which this SLAM run recorded
before the change. The slab's south edge (y -32.9) is a real wall in the scene and is kept. After the erase the
edges block 0.3 % of their length for the planner (the real wall at the south corners), and grid plans park_1 →
makeup_1 → B2_load and C3_load → reclaim_1 → park_25 keep the robot's inscribed radius clear of every wall.

SLAM sees 57 % of the scene walls next to seen space: aircraft bodies, vehicle decks and the like stand above the
LiDAR plane (z 0.163 m), so only their wheels and gear show up, while the scene map includes everything from 0.17 to 1.2 m.

In simulation the map is built on Isaac Sim's odometry (`use_scan_matching: false` in `config/slam_airport.yaml`):
the odometry is exact, while the open apron gives the scan matcher little to hold on to. With scan matching on, a
first map of the north side only (738 m tour) came out 98.5 % within 0.5 m but turned by 0.24°; whole-airport tours
drifted on the 80 m east connector and the forecourt (one wall or none within 40 m): the default settings drew the
terminal's south wall 1.2 m thick (81 % within 0.5 m), and a tighter 0.3 m search window still turned the south side
by about 1 m. On a real robot, whose odometry drifts, turn scan matching back on.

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

### Nav2 baseline test (task T07)

Four robots spread over the v5 airport each drive to a goal and back with plain Nav2 (no Open-RMF); the test writes
`docs/results/t07_baseline/results.json` and a one-page report `index.html` (success, times, distances, AMCL error
against ground truth, closest approach between robots, real-time factor, tracks on the map).

```bash
tools/run_isaac_bridge.sh --headless --robots 1,7,11,27 --no-avatars                 # terminal 1: loads in < 1 min
ros2 launch amr_navigation fleet.launch.py robots:=iw_hub_1,iw_hub_7,iw_hub_11,iw_hub_27 \
  keepout:=false rviz:=false
ros2 run amr_navigation nav2_baseline_test.py                                         # terminal 3, ~12 min wall
```

* `--robots` / `--no-avatars` open the scene through a temporary layer that deactivates the other robots and the
  passengers, so they are never loaded (all 40 robots with 80 LiDARs plus the avatars take very long to load).
* The commands above now run on the SLAM map (`maps/airport.yaml`, the default since T11). The committed T07
  results (4 Dec) used `maps/airport_v5.yaml`, generated from the scene geometry at robot height by
  `~/isaacsim/python.sh tools/make_map_from_scene.py` (~9 min); pass `map:=` / `--map` to use it again.
* The committed T07 results were also recorded before the docks moved to the baggage hatch: their `reclaim_2` and
  `makeup_2` goals were the old concourse-door docks. The default goals are now `reclaim_1` and `makeup_1`.
* Isaac Sim publishes each LiDAR scan as the slice of the rotation swept in one sim frame (60° at 60 Hz).
  `lidar_merger.launch.py` therefore runs a `scan_accumulator.py` per LiDAR that assembles full rotations before
  merging (`accumulate:=false` turns it off). Without it AMCL drifted metres off on the apron and long legs aborted.
* `--goals iw_hub_1:C3_load iw_hub_7:-60,70 ...` picks other goals (nav graph waypoints or `x,y`).
* Legs follow the nav graph lanes since T11 (see below); `--straight` gives the original T07 behaviour.

### Nav2 on the SLAM map (task T11)

Nav2 now runs on the T10 SLAM map: one stack per robot (namespace `iw_hub_N`) sharing one map server, AMCL started at
each robot's `robots.yaml` spawn pose, keep-out filter off (until T24). The robots drive the painted lanes:
`nav2_baseline_test.py` routes every leg along the shortest path on the Open-RMF nav graph
(`src/amr_rmf_maps/nav_graphs/0.yaml`, the same one-way lanes Open-RMF uses) and sends it as one
`NavigateThroughPoses` goal with a pose every 6 m (`--lane_step`) and at each lane corner. A leg that aborts is
re-planned from where the robot stands, up to `--retries 2` times (none were needed below). `--straight` sends a single
`NavigateToPose` goal instead, which is plain Nav2 cutting across the open apron. Results in `docs/results/t11_nav2/`:

| Test | Legs | Distance | AMCL error mean / max | Final error | Off the lanes (median / max) | Closest approach |
|---|---|---|---|---|---|---|
| One robot (iw_hub_1), a bag cycle: makeup_1 (point 1) → B2_load → C3_load → reclaim_1 (point 2, via Connect_East) → home | 5/5 | 708 m | 0.15 / 0.48 m | 0.16–0.37 m | 0.11 / 0.49 m | – |
| Four robots at once (the T07 test): iw_hub_1 → reclaim_1, 7 → A1_load, 11 → C3_load, 27 → makeup_1, and back | 8/8 | 803 m | 0.14 / 0.50 m | 0.12–0.41 m | 0.07–0.14 / 0.69 m | 3.95 m (11 / 27) |

"Off the lanes" is the distance of each recorded track point from the nearest nav graph lane. The earlier plain-Nav2
runs (single far goals) were a median 1–6 m and up to 23 m off the lanes; these stay on them. A robot that starts
on a lane but not at a graph vertex (iw_hub_11 spawns on Lane 1 at (50, 50)) joins that lane where it stands and in its
direction (`shortest_route(..., snap=1.0)` in `lane_drive.py`). It used to head for the nearest vertex, which cut
2 m across Lane 2 and added 30 m. The single-robot cycle is recorded in
`docs/results/nav2_slam_map/iw_hub_1_nav2_tour.mp4` (5 min, 4× simulation speed, chase camera and view from above).

```bash
tools/run_isaac_bridge.sh --headless --robots 1 --no-avatars              # terminal 1
ros2 launch amr_navigation fleet.launch.py robots:=iw_hub_1 keepout:=false rviz:=false
ros2 run amr_navigation nav2_baseline_test.py --goals "iw_hub_1:makeup_1>B2_load>C3_load>reclaim_1" \
  --leg_timeout 900 --out docs/results/t11_nav2/one_robot                 # 1255 s sim, 48 min wall
```

The four-robot run is the T07 command above with `--out docs/results/t11_nav2/four_robots` (637 s sim, 35 min wall).
`--goals robot:a>b>c` chains goals for one robot before it drives home.
With four stacks starting at once, a bringup sometimes aborts (`Aborting bringup` in the launch output: the map
server's lifecycle call failed, or a planner timed out waiting for its robot's first AMCL pose). Twice in five launches
on 5 Dec. Stop the launch and start it again; Isaac Sim can keep running.

**AMCL on open apron.** Connect_East (x 105) has nothing within LiDAR range for about 17 m (y 49 to 32), so AMCL
can only use odometry there. With the motion noise at 0.05 (`alpha1..5`), the particle cloud spread metres along that
stretch, and the leg to reclaim_1 aborted with empty plans. Replaying the T10 bag along Connect_East through four AMCL
copies gave a peak error of 28 m at 0.05, 2.4 m at 0.005, 1.3 m at 0.0005 and 0.18 m at 0.00005, because Isaac
Sim's odometry is exact. `nav2_template.yaml` now uses 0.00005. This value only suits the simulator: on a real robot
use 0.1–0.2 and add landmarks (or a GNSS/UWB fix) along featureless lanes.

Compared with T07 on the scene-built map (8/8, AMCL 0.15 / 0.39 m), the SLAM map localises as well. Nav2 still
does not coordinate robots: nothing books a lane or holds a robot back at a junction, and the robots only avoid each
other as live obstacles (an earlier run of the same test had two of them pass 1.40 m apart). Booking lanes and
keeping robots apart are what the Open-RMF fleet adapter adds.

### Lane drive video

One robot drives along the Open-RMF lanes (no Nav2 or Open-RMF: the shortest lane route, followed with pure pursuit on
the robot's odometry) while Isaac Sim records it:

```bash
tools/record_lane_drive.sh                      # iw_hub_1: its bay -> C3_load (~84 m, ~2 min of simulation, ~6 min wall)
tools/record_lane_drive.sh 7 A1_load            # any robot id and nav graph waypoint
```

Isaac Sim runs headless with only that robot and no avatars; the video, `docs/results/lane_drive/iw_hub_<id>_<goal>.mp4`,
shows a chase camera and a camera 18 m above the robot side by side, at simulation speed. The pieces can be used on
their own: `isaac_sim_ros2_bridge.py --record out.mp4 --record-robot N` (see `--help`) records any run, and
`ros2 run amr_navigation lane_drive.py --robot iw_hub_N --goal <waypoint>` drives a robot along the lanes.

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

### Coordination rules (task T12)

The rules are explicit (no learned policy). The nav graph says where robots may drive and in which direction; Open-RMF
decides who drives where and when.

| Rule | How it works | Where it is set |
|---|---|---|
| Drive only on the painted lanes | RMF plans every route on the nav graph and the adapter sends Nav2 one goal per graph waypoint | `amr_rmf_maps/nav_graphs/0.yaml`, generated from `config/airside_layout.yaml` |
| One-way loop | Lane 1 runs west (y 50), Lane 2 east (y 54), joined by Connect_West (x −85) and Connect_East (x 105); a cross-over Lane 2 → Lane 1 at x 61 (the north lot spine; the ones at x −35 and −5 crossed unpainted ground and were removed, T23). Forecourt ring: L1 east, L2 west. 40 lanes are one-way; 85 are two-way pairs (Connect_East, dock spurs, parking aisles and spines) | `airside_layout.yaml` (`lane1_heading`, `crossovers_x`, `south`) |
| Stands: in on one lane, out on the other | Entry lane from Lane 1 across Lane 2 up to `<stand>_load`, link east to `<stand>_exit`, exit lane down to Lane 2 | `airside_layout.yaml` (`stands`) |
| No reversing | Robots only drive forwards along a lane | `fleet_config.yaml` (`reversible: false`) |
| Right of way and no deadlocks | RMF's traffic schedule books every robot's planned itinerary; plans that would bring two robots within `vicinity` (1.5 m) of each other's 1.1 m footprint are negotiated before anyone moves (one robot waits at a waypoint or takes another route). A robot more than `max_delay` (45 s) late is re-planned | `fleet_config.yaml` (`profile`, `max_delay`) |
| Who does which bag run | The RMF dispatcher collects a bid from the fleet for every task (2 s window) and gives it to the robot that can finish it soonest, counting its queue and battery | `rmf_core.launch.py` (`bidding_time_window`) |
| Recharge at 20 % | The adapter simulates the battery (the Isaac Sim robot has none): drain per metre and per second, charge on the bay. Below 20 % RMF sends the robot to its charger and charges it to 100 % | `fleet_config.yaml` (`recharge_threshold`, `recharge_soc`, `battery_sim`) |
| One bay per robot; idle robots go home | `park_<id>` is each robot's bay, charger and holding point (40 bays); after a task RMF sends the robot back to it | `robots.yaml` (`bay`), `fleet_config.yaml` (`finishing_request: park`) |
| Keep-out zones round aircraft | Not active yet: the Nav2 keep-out filter is in place (`make_keepout_mask.py`, `keepout:=true`), the zones are task T24 | `amr_navigation/config/keepout_zones.yaml` |

Seen in the T13 run below: both robots left the north lot by the same spine (x 61), and RMF held iw_hub_1 on the
lot's cross aisle (8 s on standby) until iw_hub_2 had gone down it. iw_hub_2's run to makeup_1 went east on Lane 2
to the depot spine (x 67), across to Lane 1 and back west to the loading lane (x 63.5), because Lane 1 is one-way
westbound.

### Nav graph

The graph follows the lane markings of `scene/airport_scene_v5.usd`. One-way loop: Lane 1 west (y 50, by the
terminal's north face) and Lane 2 east (y 54, by the stands), joined at x −85 and x 105, plus a cross-over
Lane 2 → Lane 1 at x 61, the north lot spine. The cross-overs at x −35 and −5 crossed the unpainted ground between the
lanes and were removed (T23). Westbound trips after a stand now go round by x 61: A1 → west lot +320 s, B2 → A1
+220 s; bag runs and trips to the north lot and depot are unchanged. A south ring follows the painted lanes round the terminal: Connect_East
(x 105) runs from Lane 1 down to the forecourt and, two-way, back up (layout `south.east_two_way`), Forecourt_L2 (y −27.5) west, Connect_West (x −85) north back up to
Lane 1 / Lane 2, and Forecourt_L1 (y −24.5, along the terminal's south wall) east, with a cross-over L2 → L1 at
x 64.7. The arrows painted on Connect_East and Connect_West were flipped (5 Dec) to match this flow. Each stand (A1, B2, C3) has a painted entry lane from Lane 1, across Lane 2, up
to `<stand>_load` (y 85.5, beside the aircraft), a link east to `<stand>_exit` and a painted exit lane back to
Lane 2. Departure bags are loaded at `makeup_1`, at the terminal's baggage hatch (`/World/wall_hatch`, hall east
wall x 61, where the baggage chute comes out): a two-way spur runs from Lane 1 down the painted loading lane (x 63.5)
into its dock box, and the dock faces the hatch at (62.8, 22.2): the north end of the hall's east wall. Arrival bags
are dropped at `reclaim_1` at the wall's south end, by the hall's south-east corner: a two-way spur runs up from
Forecourt_L1 at x 64.7 and the dock faces the wall at (62.8, −21.0). So a departure run is makeup_1 → loading lane →
Lane 1 → stand (B2: 142 m), and an arrival run is stand → Lane 2 → Connect_East → Forecourt_L2 → reclaim_1 (C3:
239 m); the empty robot then goes east along Forecourt_L1 and back up Connect_East to Lane 1 (reclaim_1 → park_1:
180 m, → depot bay park_25: 186 m). More dock groups can be added under `docks`
in the layout. Every robot has a bay `park_<id>`, which is also its charger: its
`robots.yaml` `bay`, or its spawn pose when it has none. Bays are grouped into parking lots (`parking` in
`config/airside_layout.yaml`):

* **north** — `iw_hub_1..6`, where the scene places them (the painted charging area): two columns (x 57 and 59) of
  bays 2 m apart, facing north. An aisle runs beside each column (x 55 and x 61), a cross aisle joins them at
  y 55.6, and a two-way spine at x 61 leads down across Lane 2 to Lane 1.
* **west** — `iw_hub_7..10`, where the scene places them: one column at x −78, aisle and spine at x −76.
* **depot** — `iw_hub_11..40`: 3 rows × 10 bays east of the terminal (x 70..97, y 37/40/43), with aisles between
  row pairs and a spine at x 67 up to Lane 1. These robots start on the scene's lanes and stand lanes (RMF routes),
  so their bays are set with `bay` in `robots.yaml`.

The generator warns about any robot whose spawn pose is more than 1 m from the graph (the fleet adapter's
`max_merge_lane_distance`): RMF could not place it when it joins.

When the scene or `robots.yaml` changes, edit `config/airside_layout.yaml` and regenerate:

```bash
ros2 run amr_rmf_maps generate_nav_graph.py     # from the workspace root: writes src/amr_rmf_maps/nav_graphs/0.yaml
cbs
```

**Fleet size: 10 AMRs (decided 7 Dec).** The fleet that is run and tested is iw_hub_1–10: iw_hub_1–6 in the north
lot (the painted charging area) and iw_hub_7–10 in the west lot. `fleet_bringup.launch.py` starts these by
default (`robots:=all` starts all 40). The scene, `robots.yaml` and the nav graph keep all 40 robots and bays; the
east depot (iw_hub_11–40) is not used.

### Run the fleet

```bash
tools/run_isaac_bridge.sh --cmd-vel-topic cmd_vel_iw_1                          # terminal 1: Isaac Sim
ros2 launch amr_fleet_bringup fleet_bringup.launch.py robots:=iw_hub_1           # terminal 2: everything else
```

Robots join RMF as soon as their AMCL pose arrives, so robots listed in `robots.yaml` but missing from the scene are
simply not used. Then send work (terminal 3):

```bash
ros2 run amr_fleet_tasks dispatch_bag_run --type departure --stand B2               # makeup dock -> B2
ros2 run amr_fleet_tasks dispatch_bag_run --type arrival --stand C3 --dock reclaim_1   # C3 -> reclaim_1
ros2 run amr_fleet_tasks flight_scheduler --dry_run                                   # show the sample timetable
ros2 run amr_fleet_tasks flight_scheduler                                             # send it (config/flights.yaml)
```

A bag run is an RMF compose task: go to the pick-up place → `load`, go to the drop-off → `unload`. The adapter
simulates the crew (`action_durations` in `amr_fleet_adapter/config/fleet_config.yaml`) and moves the robot's
lift on `/iwhub_lift_N` (up after loading, down after unloading). Idle robots return to their bay (RMF finishing
request `park`). The Isaac Sim robot has no battery, so the adapter simulates one (drains with distance and time,
charges on the bay) and RMF sends robots to charge at 20 %.

Monitor: `ros2 topic echo /fleet_states` (robot positions, battery, task) and `/task_api_responses`.

**Record a run.** `fleet_monitor` is a minimal stand-in for the RMF API server: the adapter and the dispatcher stream
task and fleet state to it over a websocket, and it writes `results.json` and a report `index.html` (every bag run with
its robot, phases and times, every robot's track on the nav graph, distance, battery, closest approach while working):

```bash
ros2 run amr_fleet_tasks fleet_monitor --out docs/results/t13_rmf --tasks 2      # start first; stops when 2 runs are done
ros2 launch amr_fleet_bringup fleet_bringup.launch.py robots:=iw_hub_1,iw_hub_2 rviz:=false keepout:=false \
  server_uri:=ws://localhost:7878
ros2 run amr_fleet_tasks fleet_monitor --out docs/results/t13_rmf --rebuild      # redo the report from results.json
```

### Open-RMF end to end (task T13)

Two robots in their north-lot bays (iw_hub_1, iw_hub_2), one departure and one arrival sent at the same time
(`tools/run_isaac_bridge.sh --headless --robots 1,2 --no-avatars`, the commands above, then
`dispatch_bag_run --type departure --stand B2 --dock makeup_1` and `--type arrival --stand C3 --dock reclaim_1`).
Results in [docs/results/t13_rmf](docs/results/t13_rmf/index.html):

| Bag run | Robot (RMF bid) | Phases | Run |
|---|---|---|---|
| Departure DEP101: makeup_1 (point 1) → B2 | iw_hub_2 | to makeup_1 + load 128 s; to B2_load + unload 275 s | 404 s |
| Arrival ARR202: C3 → reclaim_1 (point 2, via Connect_East) | iw_hub_1 | to C3_load + load 194 s; to reclaim_1 + unload 442 s | 636 s |

Both completed (621 m together, 653 s of simulation, 31 min wall). iw_hub_2 then drove back to its bay; the recording
stopped as iw_hub_1 set off home from reclaim_1 (the monitor now also waits until every robot has stood still for
`--still` 30 s). Closest approach while working: 3.3 m, as both left the lot. No Nav2 goal had to be retried. Every leg followed the lanes
(tracks in the report). `iw_hub_1_arrival_run.mp4` there follows iw_hub_1 (165 s, 4× simulation speed).

The simulated battery fell to 50 % (iw_hub_1, 323 m) and 58 % (iw_hub_2, 299 m) after one bag run:
`drain_per_metre` 0.0015 empties it in about 670 m, so with the 20 % threshold a robot must charge after roughly
one and a half bag runs. That is a tuning question for T16 (`battery_sim` in `fleet_config.yaml`).

### Problem scenarios (task T14)

Five tough situations, each one YAML file in
[src/amr_fleet_tasks/scenarios](src/amr_fleet_tasks/scenarios), run end to end with one command:

```bash
tools/run_scenario.sh blocked_aisle        # or avatar_in_path, belt_stopped, robot_breakdown, two_robots_meeting
ros2 run amr_fleet_tasks scenario_runner --list
```

`run_scenario.sh` starts Isaac Sim headless (the scenario's robots and avatars only, recording), `fleet_monitor`,
Nav2 + Open-RMF for the robots (relaunched if a bringup aborts or hangs), then `scenario_runner`, which sends the
scenario's bag runs to Open-RMF (RMF still picks the robots). It stops when the bag runs are done and every robot has
stood still for 30 s, and writes `docs/results/t14_scenarios/<name>/`: the report (`index.html`, `results.json`) with
the scenario's events on the map, the event logs, and a 4× video. The chase camera follows the robot at work
(`--record-robot 0`); the second view is a fixed camera on the scene of the problem (`record_view`). Each process group
it starts is stopped at the end; it refuses to start while another Isaac Sim bridge or fleet bringup is running.

| Scenario | What happens | Where / when |
|---|---|---|
| `blocked_aisle` | A baggage container (2.4 × 2.4 m) appears across Lane 1 for 3 min | Lane 1 at x 45, when a loaded robot heading west passes x 58 (13 m ahead) |
| `avatar_in_path` | Ramp crew member ramp_crew_1a walks into the stand lane, stands there 40 s, walks on | C3 stand lane at y 62.5, as a robot turns into the lane (8 m ahead) |
| `belt_stopped` | The make-up belt stops for 2 min: loading waits | makeup_1, as the robot docks |
| `robot_breakdown` | The first robot to pass x 50 on Lane 1 breaks down (drive dead, sensors on) for 5 min; a second robot comes along later | Lane 1 at x 50; an arrival (C3) and a departure (B2) sent together |
| `two_robots_meeting` | Two departures from makeup_1 at once: both robots need the one dock at the end of the 25 m two-way loading lane | loading lane x 63.5, y 25..50 |

How the events are made:

* **World events** (obstacle, walk, breakdown) run inside Isaac Sim: `tools/isaac_sim_ros2_bridge.py --scenario FILE`
  checks each trigger against the robots' poses in the stage (PhysX), every 0.1 s of simulation time. An obstacle is
  a box with a collider (the LiDARs see it); an avatar is moved along its path (`--avatars` keeps only the avatars a
  scenario needs); a breakdown cuts the Twist input of the robot's `differential_drive` graph and commands zero, and
  reconnects it at the repair. The bridge also logs the closest any robot came to the obstacle, the avatar or another
  robot (ground truth, robot centre).
* **Fleet events** (belt) run in `scenario_runner`: it publishes `/belts/<dock>/running` (std_msgs/Bool, latched). The
  fleet adapter pauses a load / unload within `dock_radius` (1.5 m) of a stopped dock and tells Open-RMF the work left;
  it resumes when the belt runs again.
* Triggers: `near` + `within` (any robot, or a named one), `at` (s after start) or `after` (another event); `delay`
  and `duration` (undo after N s). The file format is described in
  [scenarios.py](src/amr_fleet_tasks/amr_fleet_tasks/scenarios.py).

Each scenario was run once with iw_hub_1 and iw_hub_2 in their bays (Open-RMF gave the first job to iw_hub_2 every
time). Results, reports and videos in [docs/results/t14_scenarios](docs/results/t14_scenarios); distances are robot
centre, ground truth from Isaac Sim (the body reaches 0.33 m to each side):

| Scenario | Bag runs | What the fleet did |
|---|---|---|
| [blocked_aisle](docs/results/t14_scenarios/blocked_aisle/index.html) | 1/1, 343 s | Did not wait: Nav2 steered round the container, 2.1 m off Lane 1 towards the oncoming Lane 2 (y 52.1), 0.79 m from its edge, at full speed. Open-RMF never knew the lane was blocked. |
| [avatar_in_path](docs/results/t14_scenarios/avatar_in_path/index.html) | 1/1, 336 s | Did not stop or slow down for the person standing in the stand lane: passed at 0.97 m (about 0.4 m clear), 0.65 m/s. |
| [belt_stopped](docs/results/t14_scenarios/belt_stopped/index.html) | 1/1, 521 s | Load paused 118 s and resumed; Open-RMF kept the task (the same run took 404 s in T13). |
| [robot_breakdown](docs/results/t14_scenarios/robot_breakdown/index.html) | 2/2 | iw_hub_2 (arrival) broke down on Lane 1 at x 51.4 (t 51 s). Open-RMF held iw_hub_1 (departure) 6 m behind it for 151 s, until it had been repaired and moved on; no re-route or re-assignment, no alarm. iw_hub_2 then finished its run (903 s; one Nav2 retry while broken), iw_hub_1 its run (587 s). |
| [two_robots_meeting](docs/results/t14_scenarios/two_robots_meeting/index.html) | 2/2 | No head-on: iw_hub_2 loaded first (404 s run); Open-RMF stopped iw_hub_1 twice at the top of the loading lane, then sent it once round the block (Lane 2, spine x 67) before letting it down to the dock: 695 s to reach makeup_1 and load instead of 128 s. Closest 2.09 m, back at the lot. |

So the Open-RMF rules hold where Open-RMF knows about the problem (the other robot, the busy dock, a stopped robot it
still tracks), and the fleet takes no notice of what only the LiDARs see: Nav2 drives round a blocked lane or a person
at full speed and close, off the lanes, and Open-RMF is not told. These are the starting points for T15 / T16.

### Tests on the problem scenarios (task T15)

Every scenario was run a second time, plus two new runs: `belt_stopped_queue` (the belt stops while a second robot
queues for the same dock, the open question of belt_stopped) and `baseline_departure_c3` (the C3 departure with no
event, so delays can be measured against an undisturbed run of the same route, as T13 gives for the B2 departure and
the C3 arrival). `scenario_check` then checks every run against fixed criteria and writes the report
[docs/results/t15_tests](docs/results/t15_tests/index.html) (failure list, pass / fail per run, notes, videos):

```bash
tools/run_scenario.sh belt_stopped_queue --out docs/results/t15_tests/belt_stopped_queue
ros2 run amr_fleet_tasks scenario_check --extract-log /tmp/run_scenario_belt_stopped_queue/fleet.log \
  docs/results/t15_tests/belt_stopped_queue          # keep the run's Open-RMF / adapter decisions (rmf_log.jsonl)
ros2 run amr_fleet_tasks scenario_check docs/results/t15_tests/runs.yaml    # check every run listed there
```

| Criterion | Limit |
|---|---|
| Bag runs done | every bag run completes: no deadlock, no give-up (T03) |
| No collision | body clearance > 0 to obstacles, people and robots (T03) |
| People | body clearance ≥ 0.5 m and ≤ 0.3 m/s at the closest point (proposed) |
| Obstacles | body clearance ≥ 0.3 m (proposed) |
| Lanes | never more than 0.6 m off a lane, never against a one-way lane (T12) |
| Robots apart | centres ≥ 1.5 m, Open-RMF's `vicinity` (T12) |
| Open-RMF told | a robot that cannot move shows in Open-RMF as an error / issue |

Distances come from Isaac Sim (ground truth); the bridge now also logs every robot's true track (`track` lines in
`sim_events.jsonl`), and older runs fall back to the poses reported to Open-RMF, which are within 0.02–0.04 m of the
truth across the lane (they lag about 0.2 m along it). Run times are compared with the undisturbed run of the same
route.

| Scenario | Runs | Fails | Run time vs undisturbed |
|---|---|---|---|
| blocked_aisle | 2 | Lanes | +9 s, +3 s |
| avatar_in_path | 2 | People, Lanes | +2 s, +2 s |
| belt_stopped | 2 | – | +118 s, +118 s (the belt stop) |
| belt_stopped_queue | 1 | Bag runs done, Lanes, Robots apart, Open-RMF told | B2 +159 s; C3 never finished |
| robot_breakdown | 2 | Open-RMF told (and Lanes in run 1) | departure +183 / +178 s, arrival +266 / +267 s |
| two_robots_meeting | 2 | Lanes | B2 0 / +4 s, C3 +568 / +193 s |
| baselines (T13, C3 departure) | 2 | Lanes (T13 run) | – |

Where the fleet rules fail (details, causes and leads for T16 in the report):

1. **A second robot is sent into an occupied dock** (belt_stopped_queue). While the first robot's load was paused by
   the stopped belt, Open-RMF sent the second down the dead-end loading lane into the dock box: centres 0.87 m apart.
   Open-RMF negotiated only once it was already there; the LiDARs do not see robots (T26).
2. **A task stays stuck for good after Nav2 says "reached"** (belt_stopped_queue). The AMCL pose was 0.62 m from the
   dock (tolerance 0.5 m), and the adapter neither finished the step nor re-sent the goal: the robot stood 'working'
   until the timeout, 1 of 2 bag runs done (`navigation_completed()` in `robot_client_api.py`).
3. **A robot that cannot move stays 'working' in Open-RMF** (robot_breakdown, both runs). No error or issue for 300 s;
   the next robot was held 6 m behind for 152 s, as Lane 1 is the only way west; no re-assignment.
4. **Drives round a blocked lane, off the lanes, at full speed** (blocked_aisle, both runs): 1.97 m off Lane 1,
   0.46–0.54 m from the container at 0.6 m/s; Open-RMF never told.
5. **No slow-down near a person** (avatar_in_path, both runs): 0.39–0.40 m clear at 0.6 m/s, then about 1 m off the
   stand lane's centre line to the stand.
6. **A robot waiting for the dock stands on Lane 1, and the outcome varies** (two_robots_meeting): it waited on the only
   westbound lane both times; run 1 had two failed negotiations and a trip round the block (+568 s), run 2 not (+193 s).
7. **Robots leave the lanes in normal driving** (every run on Lane 2 between x 61 and 67, the T13 run included): up to
   1.7 m off, corners cut and doubled back; Nav2 plans its own path between nav-graph vertices.
8. **Open-RMF's time estimates are a third short**: undisturbed runs take 36–46 % longer than estimated (B2 departure
   404 s vs 297 s), so plans run late and are re-planned.

Held: no head-on meeting or deadlock between moving robots; Open-RMF kept every task and paused / resumed the load at a
stopped belt (belt_stopped). Not measured: decision time under 10 ms (Open-RMF does not log its planning time) and bags
per hour (needs a timetable run, T25 / T27). Test bench: a Nav2 bringup hung or aborted at start in 4 of the runs and
was relaunched (once three times in a row, so that run was repeated); the fleet adapter exits with an error when
stopped; the simulation runs at about 0.34× real time.

### Fleet rules tuned (task T16)

The T15 failures were fixed where the fleet rules allow, and the failing scenarios were run again. The report
[docs/results/t16_tuning](docs/results/t16_tuning/index.html) compares each T15 run ("before") with the T16 run
("after"), using the same checks:

```bash
tools/run_scenario.sh belt_stopped_queue --out docs/results/t16_tuning/belt_stopped_queue
ros2 run amr_fleet_tasks scenario_check docs/results/t16_tuning/runs.yaml
python3 -m pytest src/amr_fleet_adapter/test        # F2 goal check, no simulation needed
```

| # | Change | Before (T15) | After (T16) | Result |
|---|---|---|---|---|
| F1 | makeup_1 is an Open-RMF **mutex group** (`dock_hatch`: loading lane, dock, Lane 1 junction) run by `mutex_group_supervisor`; the next robot waits at x 67 | second robot drove into the occupied dock, 0.87 m apart; 1 of 2 runs done | waited at x 67 through the 118 s belt stop, docked after the first left; 2 of 2 done, closest 2.04 m | fixed |
| F2 | a Nav2 "reached" more than 0.5 m off by AMCL is re-sent, then accepted within 1.0 m, else failed | task waited for good, 0.62 m off | not hit in a run; unit test: re-sent, then accepted; far off → failed | fixed (unit test) |
| F3 | adapter watchdog: no 0.3 m progress in 45 s → `robot_stuck` issue, status error | broken robot "working" in Open-RMF for 300 s | error + issue 45 s after the breakdown, cleared on repair; the next robot still waited 153 s (only way west) | partly |
| F4 | `off_lane` issue (> 0.8 m off for 2 s); collision-monitor slow zone; inflation 1.2 m | 1.97 m off, 0.54 m from the container at 0.6 m/s, Open-RMF not told | issue raised and resolved; 1.24 m from the container; still 1.96 m off (no other way west) | partly |
| F5 | 0.3 m/s on the stand lanes (nav graph `speed_limit`, sent to Nav2); slow zone | 0.39–0.40 m from the person at 0.6 m/s | 0.84 m from the person at 0.3 m/s; went round 1.44 m off the lane, `off_lane` issue raised | fixed |
| F6 | the F1 mutex group also holds the Lane 1 junction, so a waiting robot always stops at x 67 | waited on Lane 1, +568 / +193 s | waited 135 s at x 67, one negotiation, +168 s; still on the only westbound lane | partly |
| F7 | `inf_is_valid` on the costmaps (stale marks of other robots cleared); global inflation 1.2 m | up to 1.7 m off Lane 2 in normal driving | ≤ 0.56 m, one 0.74 m corner into the loading lane | partly |
| F8 | fleet limits 0.42 m/s, 0.3 rad/s | runs 36–47 % over the plan | 8–19 % over | fixed |

Across the six re-run scenarios, the "after" runs fail 3 checks where the T15 runs failed 9. All 3 are Lanes:
- In blocked_aisle and avatar_in_path the robot goes round the container or the person, now with an `off_lane`
  issue in Open-RMF.
- In two_robots_meeting a robot cuts the corner into the loading lane by 0.74 m (limit 0.6 m).

What didn't work and was replaced:
- **Re-booking the dock in the traffic schedule** while a load is paused (`override_schedule`). It caused 3,513
  negotiations, and the closest approach was 1.44 m.
- **A mutex over the dock spur only.** The waiting robot stood on the junction the leaving robot had to cross, so
  the two deadlocked.

Still open:
- **A waiting bay off Lane 1 for makeup_1 (F6).** While the dock zone is busy, westbound Lane 1 traffic past x 63.5
  waits.
- **A second westbound route.** There is no way round a robot that has broken down on Lane 1 or a blocked Lane 1
  (F3, F4).
- **Re-assigning the task of a broken robot.** Open-RMF doesn't do this.

### Replay in Omniverse (task T21)

A recorded run can be played back in the Isaac Sim scene, with all its robots, the aircraft, the terminal and the
scenario's people and obstacles. There is no physics, Nav2 or Open-RMF, so it can run faster than the original:
the live runs reached only 0.14–0.36× real time.

```bash
tools/run_isaac_bridge.sh --replay docs/results/t16_tuning/avatar_in_path                 # Isaac Sim window, 4x
tools/run_isaac_bridge.sh --replay docs/results/t16_tuning/belt_stopped_queue --replay-speed 10 --replay-from 200
tools/run_isaac_bridge.sh --headless --replay docs/results/t16_tuning/avatar_in_path --record replay.mp4
```

How it works:
- **Tracks:** each robot follows its Isaac Sim ground-truth track (`sim_events.jsonl`; older runs use the poses
  Open-RMF got). It faces its direction of travel and turns on the spot where it stopped.
- **Scenario events:** the obstacle and the walking person fire again when the robots reach them, as in the run.
  In the T16 avatar_in_path replay, the closest approach to the person came out at 1.43 m; the run itself measured
  1.42 m.
- **Watching:** in the window, use the viewport camera. With `--record` you get the same three views as the runs
  (chase, overhead, the whole airport from above).

Not shown: the lift going up and down, and fleet-side events such as a stopped belt.

### Nav graph against the lane paint (task T23)

`tools/check_nav_graph_paint.py` checks the nav graph against the lanes painted in the scene (`/World/AMR_Lanes`).
Run it with Isaac Sim's Python, which has USD; it writes
[docs/results/t23_paint_check/report.md](docs/results/t23_paint_check/report.md).

```bash
~/isaacsim/python.sh tools/check_nav_graph_paint.py
```

What it checks and finds:
- **Direction:** every one-way graph lane that has painted chevrons beside it runs their way (0 against).
- **Coverage:** how much of each painted lane the graph uses. Lane 1/2, Forecourt L1/L2, Connect_East/West and
  the loading lane are 98–100 %.
- **Unpainted stretches** of graph lanes.
- **Stand names** in the scene against the graph's. They match since 7 Dec, after swapping the scene prims Stand_A1
  and Stand_C3.

Accepted as graph-only areas (no paint in the scene; T23 completed 7 Dec):
- the west lot (4 bays, iw_hub_7–10);
- the reclaim_1 spur;
- the 1.2 m steps between two painted lanes at the lot spines and at the stands' load points.

The east depot has no paint either, but the fleet of 10 does not use it.

## Fleet dashboard (task T19)

[src/amr-fleet-dashboard](src/amr-fleet-dashboard/README.md) is a React + Vite web dashboard (Node 18+, not a ROS
package). It draws the real airport: the Open-RMF nav graph over the SLAM map, with Lane 1 running west and Lane 2
east, makeup_1 at the hatch, reclaim_1, and the 40 bays with chargers. It shows two sources:

- **Planned fleet:** a simulation of the fleet of 10 robots on the nav graph. It uses Nav2's speeds, 20 s loads, the
  adapter's battery model, one robot at a time in a dock zone, and "too close" = centres under 1.5 m.
- **Recorded runs:** a replay of every Open-RMF run under `docs/results` (T13–T16). Positions are Isaac Sim ground
  truth, states come from Open-RMF statuses and issues, and a timeline lets you move through the run.

```bash
cd src/amr-fleet-dashboard
npm install
npm run dev        # http://localhost:5173; exports the nav graph, map and runs first (scripts/export_data.py)
npm run test:sim   # headless 2-hour runs of the planned fleet: throughput, robots too close, stalls
```

`?run=t16_tuning__robot_breakdown&t=150&view=east` opens a recorded run at 150 s, zoomed on the dock and depot.

**Live view (T19).** fleet_monitor also serves the fleet's state on `ws://localhost:7879` (`--live-port`, 0 = off).
Source "Live", or `?live=1`, shows the running fleet: Open-RMF's poses, statuses and issues, and the bag runs.

**Performance and speed test (T20).** Two more screens:
- **Performance:** every recorded run with its checks. The T16 pairs fail 9 → 3 checks, plus run time against the
  plan, closest approaches and links to the replays.
- **Speed test:** the planned fleet of 10 under 4 to 36 bag runs an hour. It delivers about 20 an hour at most;
  above about 16 an hour, runs wait for a free robot. The dispatcher's decision time stays under 1 ms, against the
  T03 target of 10 ms (the dashboard's planning model; Open-RMF does not log its own).

**Recordings: third view.** `tools/run_scenario.sh` videos (`--record` of the Isaac Sim bridge) now have a third
view under the chase and overhead cameras: straight down on the whole airport (every robot, the aircraft and the
terminal, north up), from a 60 mm lens about 780 m up, so tall objects barely lean. Frames are 1920 × 1620.
`--record-top none` leaves it out.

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
