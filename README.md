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

### Nav graph

The graph follows the lane markings of `scene/airport_scene_v5.usd`. One-way loop: Lane 1 west (y 50, by the
terminal's north face) and Lane 2 east (y 54, by the stands), joined at x −85 and x 105, plus cross-overs
Lane 2 → Lane 1 at x −35, −5 and 61. A south ring follows the painted lanes round the terminal: Connect_East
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
