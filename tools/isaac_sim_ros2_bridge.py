#!/usr/bin/env python3
"""Open the AMR stage in Isaac Sim, drive it from a ROS 2 Twist topic, and add clock/joint-state publishers.

The robot USD already contains a `differential_drive` OmniGraph (Twist subscriber -> DifferentialController ->
ArticulationController, evaluated every tick). This script points that graph at --cmd-vel-topic instead of
adding a second drive chain: two controllers writing the same wheel joints every tick cancel each other out.

--fleet N adds robots 2..N of src/amr_navigation/config/robots.yaml at their spawn poses, at runtime: each is another
copy of the scene's robot (/World/amr, payload amr.usd) with its topics, frame IDs, TF frame names and lift topic
renamed from robot 1's (_iw_1, iw_hub_1/) to its own (_iw_N, iw_hub_N/). Scene files are not modified.

Scenes prepared by tools/make_scene_ros_ready.py (they contain /World/ROS2_Bridge, e.g. the default
scene/airport_scene_v5.usd with 40 robots) are only opened and played: their robots already listen on /cmd_vel_iw_<N>
and the scene publishes /clock itself. In such a scene --robots keeps only some robots (e.g. --robots 1,7,11,27 or
1-4) and --no-avatars leaves out the passengers and staff (/World/Avatars): both open the scene through a temporary
wrapper layer that deactivates the rest, so they are never loaded. The scene files are not modified.

--record out.mp4 (ROS-ready scenes) records the run as a video: a chase camera behind --record-robot and a camera
high above it (or a fixed overview camera, --record-overview), side by side, and under them a third view straight down
on the whole airport (--record-top: every robot, the aircraft and the terminal), one frame per 1/--record-fps of simulation time (so the video plays at simulation
speed, however slowly Isaac Sim runs). Recording stops when --record-stop-file appears or after --record-max-seconds
of simulation time, and Isaac Sim then exits (tools/record_lane_drive.sh drives a robot along the lanes meanwhile).

--scenario FILE (ROS-ready scenes; task T14, src/amr_fleet_tasks/scenarios/*.yaml) runs a problem scenario's world
events while the simulation plays: an obstacle appears on a lane, an avatar walks into a robot's path, a robot breaks
down (its drive stops; sensors keep running). Each fires when a robot reaches a spot (poses read from the stage) or at
a time, and can be undone after a while. --avatars keeps only the named avatars of /World/Avatars. Events, and the
closest any robot came to an obstacle, avatar or other robot, and each robot's ground-truth track (a point every
0.5 m) go to stdout and --scenario-log (JSON lines). The
fleet-side events (belt stopped) and the scenario's bag runs are run by `ros2 run amr_fleet_tasks scenario_runner`;
tools/run_scenario.sh starts everything.

--replay RUN_DIR (task T21) plays a recorded run back in the scene, without physics, Nav2 or Open-RMF: every robot
of the run follows its Isaac Sim ground-truth track (sim_events.jsonl; else the poses Open-RMF got, results.json),
facing its direction of travel and turning on the spot where it stopped, and the run's scenario world events
(obstacle, walking person) fire again as the robots reach them. --replay-speed N plays it N times faster than the
recorded simulation (default 4; the live runs reached 0.14-0.36x real time), --replay-from S starts S seconds in.
In the window, look around with the viewport camera; with --record, the three views are recorded:

  tools/run_isaac_bridge.sh --replay docs/results/t16_tuning/belt_stopped_queue                 # Isaac Sim window
  tools/run_isaac_bridge.sh --headless --replay docs/results/t16_tuning/avatar_in_path --record replay.mp4
"""

import argparse
import json
import math
import os
import re
import sys
from pathlib import Path

import yaml
from isaacsim import SimulationApp


WORKSPACE_ROOT = Path(__file__).resolve().parents[1]
ROS_READY_GRAPH = "/World/ROS2_Bridge"   # added by tools/make_scene_ros_ready.py


def rename_for_robot(text, n):
    """Robot 1's names -> robot n's: iw_hub_1 -> iw_hub_n, *_iw_1 -> *_iw_n, iwhub_lift_1 -> iwhub_lift_n."""
    text = re.sub(r"iw_hub_1(?![0-9])", f"iw_hub_{n}", text)
    text = re.sub(r"_iw_1(?![0-9])", f"_iw_{n}", text)
    return re.sub(r"iwhub_lift_1(?![0-9])", f"iwhub_lift_{n}", text)


def spawn_fleet(stage, simulation_app, template_path, robots, stage_utils, og):
    """Add robots[1:] as copies of the template robot prim (same payload), renamed, at their spawn poses."""
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    template = stage.GetPrimAtPath(template_path)
    if not template.IsValid():
        raise RuntimeError(f"--fleet needs the scene's robot at {template_path}")
    payloads = [p for spec in template.GetPrimStack() for p in spec.payloadList.prependedItems]
    if not payloads:
        raise RuntimeError(f"{template_path} has no payload to copy")
    spec_layer = next(spec.layer for spec in template.GetPrimStack() if spec.payloadList.prependedItems)
    asset = spec_layer.ComputeAbsolutePath(payloads[0].assetPath)
    z = (template.GetAttribute("xformOp:translate").Get() or Gf.Vec3d(0, 0, 0))[2]
    parent = template.GetPath().GetParentPath()

    copies = []
    for robot in robots[1:]:
        n, spawn = int(robot["id"]), robot.get("spawn", {})
        path = parent.AppendChild(f"amr_{n}")
        if stage.GetPrimAtPath(path).IsValid():
            raise RuntimeError(f"{path} already exists in the scene")
        prim = stage.DefinePrim(path, "Xform")
        prim.GetPayloads().AddPayload(asset)
        xf = UsdGeom.Xformable(prim)
        yaw = float(spawn.get("yaw", 0.0))
        xf.AddTranslateOp().Set(Gf.Vec3d(float(spawn.get("x", 0.0)), float(spawn.get("y", 0.0)), z))
        xf.AddOrientOp().Set(Gf.Quatf(math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)))
        xf.AddScaleOp().Set(Gf.Vec3f(1.0, 1.0, 1.0))
        stage.Load(path)
        copies.append((n, prim))
    for _ in range(10):
        simulation_app.update()
    while stage_utils.is_stage_loading():
        simulation_app.update()

    pattern = re.compile(r"iw_hub_1(?![0-9])|_iw_1(?![0-9])|iwhub_lift_1(?![0-9])")
    for n, prim in copies:
        renamed = 0
        for p in Usd.PrimRange(prim):
            if p.IsA(UsdPhysics.Scene):          # one physics scene for the whole stage (robot 1's)
                p.SetActive(False)
                continue
            override = p.GetAttribute("isaac:nameOverride")
            if pattern.search(p.GetName()) and override and not override.Get():
                override.Set(rename_for_robot(p.GetName(), n))     # e.g. LiDAR frame front_2d_lidar_iw_N
                renamed += 1
            is_node = p.HasAttribute("node:type")
            for attr in p.GetAttributes():
                if not attr.HasAuthoredValue():
                    continue
                value = attr.Get()
                if isinstance(value, str):
                    if not pattern.search(value):
                        continue
                    new = rename_for_robot(value, n)
                elif value is not None and hasattr(value, "__len__") and len(value) and isinstance(value[0], str):
                    if not any(pattern.search(v) for v in value):
                        continue
                    new = type(value)([rename_for_robot(v, n) for v in value])
                else:
                    continue
                attr.Set(new)
                if is_node and attr.GetName().startswith("inputs:"):
                    try:                          # keep the already-loaded OmniGraph in step with USD
                        og.Controller.set(og.Controller.attribute(f"{p.GetPath()}.{attr.GetName()}"), new)
                    except Exception:  # noqa: BLE001  attribute not exposed by the node: USD value is enough
                        pass
                renamed += 1
        print(f"spawned iw_hub_{n} at {prim.GetPath()} ({renamed} names renamed)", flush=True)
    return [f"{prim.GetPath()}/iw_hub_1" for _, prim in copies]


def parse_ids(text):
    """'1,7,11-14' -> [1, 7, 11, 12, 13, 14]"""
    ids = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        a, _, b = part.partition("-")
        ids += list(range(int(a), int(b or a) + 1))
    return sorted(set(ids))


def wrapper_layer(scene_path, keep_ids, no_avatars, keep_avatars=None):
    """Write a temporary .usda that sub-layers the scene and deactivates the robots not in keep_ids (None = keep all)
    and, with no_avatars, /World/Avatars, or with keep_avatars (a list of names) every other avatar; return its path
    and the list of robots it keeps."""
    import tempfile

    from pxr import Sdf, Usd

    src = Sdf.Layer.FindOrOpen(str(scene_path))
    if src is None:
        raise RuntimeError(f"cannot read {scene_path}")
    # the robots in the scene, read without loading their payloads
    probe = Usd.Stage.Open(src, load=Usd.Stage.LoadNone)
    amrs = probe.GetPrimAtPath("/World/AMRs")
    if not amrs.IsValid():
        raise RuntimeError(f"--robots needs the robots under /World/AMRs in {scene_path}")
    present = {}
    for p in amrs.GetChildren():
        m = re.fullmatch(r"iw_hub_(\d+)", p.GetName())
        if m:
            present[int(m.group(1))] = p.GetName()
    keep = sorted(present) if keep_ids is None else keep_ids
    missing = [i for i in keep if i not in present]
    if missing:
        raise RuntimeError(f"--robots: iw_hub_{missing} not in {scene_path} (it has {sorted(present)})")

    fd, path = tempfile.mkstemp(prefix=f"{scene_path.stem}_subset_", suffix=".usda")
    os.close(fd)
    layer = Sdf.Layer.CreateNew(path)
    for key in ("defaultPrim", "metersPerUnit", "upAxis", "timeCodesPerSecond", "framesPerSecond",
                "startTimeCode", "endTimeCode", "customLayerData"):
        if src.pseudoRoot.HasInfo(key):
            layer.pseudoRoot.SetInfo(key, src.pseudoRoot.GetInfo(key))
    layer.subLayerPaths.append(str(scene_path))
    bridge = probe.GetPrimAtPath(ROS_READY_GRAPH)
    for n, name in present.items():
        if n in keep:
            continue
        Sdf.CreatePrimInLayer(layer, f"/World/AMRs/{name}").SetInfo("active", False)
        # the scene's joint-state nodes for this robot would read a prim that is no longer there
        for node in (f"ReadJointState_{name}", f"PublishJointState_{name}"):
            if bridge.IsValid() and bridge.GetChild(node).IsValid():
                Sdf.CreatePrimInLayer(layer, f"{ROS_READY_GRAPH}/{node}").SetInfo("active", False)
    avatars = probe.GetPrimAtPath("/World/Avatars")
    if keep_avatars is not None and avatars.IsValid():
        names = [p.GetName() for p in avatars.GetChildren()]
        unknown = [a for a in keep_avatars if a not in names]
        if unknown:
            raise RuntimeError(f"--avatars: {unknown} not in /World/Avatars (it has {names})")
        for name in names:
            if name not in keep_avatars:
                Sdf.CreatePrimInLayer(layer, f"/World/Avatars/{name}").SetInfo("active", False)
    elif no_avatars and avatars.IsValid():
        Sdf.CreatePrimInLayer(layer, "/World/Avatars").SetInfo("active", False)
    layer.Save()
    return Path(path), [present[i] for i in keep]


USE_PHYSX = True        # False while replaying (--replay): physics is off and the stage holds the poses


def chassis_xy(stage, physx, path):
    """World (x, y) of a robot's chassis: from PhysX (live), else from USD."""
    from pxr import UsdGeom

    if physx is not None and USE_PHYSX:
        try:
            tf = physx.get_rigidbody_transformation(path)
            if tf and tf.get("ret_val"):
                return float(tf["position"][0]), float(tf["position"][1])
        except Exception:  # noqa: BLE001
            pass
    m = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(0)
    return m[3][0], m[3][1]


class FollowCamera:
    """--record-robot 0: cameras that follow the robot at work, not one fixed robot (RMF picks the robots).

    Follows the first robot to leave its bay; switches to another robot only once the current one has stood still
    for 30 s while the other is moving. Heading = direction of travel (the robots never reverse), smoothed."""

    def __init__(self, stage, chassis):
        try:
            import omni.physx
            self.physx = omni.physx.get_physx_interface()
        except Exception:  # noqa: BLE001
            self.physx = None
        self.stage, self.chassis = stage, chassis            # name -> chassis prim path
        self.home, self.last, self.yaw, self.moved_at = {}, {}, {}, {}
        self.target = sorted(chassis)[0]
        self.locked = False
        self.ops = []                                         # (transform op, eye offset, target offset)

    def add(self, op, eye, target):
        self.ops.append((op, eye, target))

    def update(self, t):
        from pxr import Gf

        for name, path in self.chassis.items():
            xy = chassis_xy(self.stage, self.physx, path)
            self.home.setdefault(name, xy)
            self.moved_at.setdefault(name, -1e9)
            prev = self.last.get(name)
            if prev is not None and math.dist(xy, prev) > 0.05:
                heading = math.atan2(xy[1] - prev[1], xy[0] - prev[0])
                old = self.yaw.get(name, heading)
                d = math.atan2(math.sin(heading - old), math.cos(heading - old))
                self.yaw[name] = old + 0.15 * d                 # smooth the camera's turn
                self.moved_at[name] = t
                self.last[name] = xy
            elif prev is None:
                self.last[name] = xy
        if not self.locked:
            away = [n for n in sorted(self.chassis) if math.dist(self.last[n], self.home[n]) > 1.0]
            if away:
                self.target, self.locked = away[0], True
        elif t - self.moved_at[self.target] > 30.0:
            moving = [n for n in sorted(self.chassis) if n != self.target and t - self.moved_at[n] < 1.0]
            if moving:
                self.target = moving[0]
        x, y = self.last[self.target]
        yaw = self.yaw.get(self.target, math.pi / 2)          # robots start facing north
        c, s = math.cos(yaw), math.sin(yaw)
        for op, (ex, ey, ez), (tx, ty, tz) in self.ops:
            eye = Gf.Vec3d(x + c * ex - s * ey, y + s * ex + c * ey, ez)
            look = Gf.Vec3d(x + c * tx - s * ty, y + s * tx + c * ty, tz)
            op.Set(Gf.Matrix4d().SetLookAt(eye, look, Gf.Vec3d(0, 0, 1)).GetInverse())


class StageScenario:
    """World events of a problem scenario (obstacle, walk, breakdown), driven from the main loop: update(t)."""

    POSE_PERIOD = 0.1   # s of simulation time between pose checks
    TRACK_STEP = 0.5    # m between logged ground-truth track points

    def __init__(self, stage, path, log_path):
        sys.path.insert(0, str(WORKSPACE_ROOT / "src" / "amr_fleet_tasks"))
        from amr_fleet_tasks import scenarios        # plain Python, shared with scenario_runner

        self.stage, self.scenarios = stage, scenarios
        self.sc = scenarios.load(path)
        self.clock = scenarios.EventClock(self.sc["events"], scenarios.SIM_EVENTS)
        self.log_file = open(log_path, "a", encoding="utf-8") if log_path else None
        self.chassis = {}
        for prim in stage.GetPrimAtPath("/World/AMRs").GetChildren():
            if prim.IsActive() and stage.GetPrimAtPath(f"{prim.GetPath()}/iw_hub/chassis").IsValid():
                self.chassis[prim.GetName()] = f"{prim.GetPath()}/iw_hub/chassis"
        self.walks, self.obstacles, self.broken = {}, {}, {}
        self.home = {}                 # first pose of each robot (its bay): pairs both at home are not counted
        self.closest = {}              # key -> [distance, t, robot, x, y]
        self.tracks = {}               # robot -> [[t, x, y], ...], a point every TRACK_STEP m (ground truth)
        self.last_t, self.last_pose_t, self.poses = None, -1.0, {}
        self.replay = False            # --replay: robots follow recorded tracks, drive events are skipped
        try:
            import omni.physx
            self.physx = omni.physx.get_physx_interface()
        except Exception:  # noqa: BLE001
            self.physx = None
        self.log("scenario", detail=f"{self.sc['name']}: {len(self.clock.events)} world events, robots "
                 f"{', '.join(sorted(self.chassis))}")

    def log(self, action, t=None, **fields):
        rec = {"t": None if t is None else round(t, 2), "action": action, **fields}
        print("scenario: " + " ".join(f"{k}={v}" for k, v in rec.items() if v is not None), flush=True)
        if self.log_file:
            self.log_file.write(json.dumps(rec) + "\n")
            self.log_file.flush()

    # ------------------------------------------------------------------ poses
    def robot_poses(self):
        return {name: chassis_xy(self.stage, self.physx, path) for name, path in self.chassis.items()}

    def note_closest(self, key, d, t, robot, xy):
        best = self.closest.get(key)
        if best is None or d < best[0]:
            self.closest[key] = [d, t, robot, xy[0], xy[1]]

    # ------------------------------------------------------------------ main loop
    def update(self, t):
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        self.step_walks(t, dt)
        if t - self.last_pose_t < self.POSE_PERIOD:
            return
        self.last_pose_t = t
        self.poses = self.robot_poses()
        for name, xy in self.poses.items():
            self.home.setdefault(name, xy)
            track = self.tracks.setdefault(name, [])
            if not track or math.dist(xy, track[-1][1:]) >= self.TRACK_STEP:
                track.append([round(t, 2), round(xy[0], 2), round(xy[1], 2)])
        for action, ev, who in self.clock.update(t, self.poses):
            if self.replay and ev["do"] == "breakdown":       # no drive to stop: the replayed track stands still
                self.log(action, t, event=ev["name"], do="breakdown", robot=who, detail="replay: track stands still")
                continue
            try:
                getattr(self, f"{action}_{ev['do']}")(t, ev, who)
            except Exception as e:  # noqa: BLE001  a broken event must not stop the simulation
                self.log("error", t, event=ev["name"], detail=f"{action} {ev['do']} failed: {e}")
        self.measure(t)

    def measure(self, t):
        """Closest approach (robot centre) to each active obstacle / walking avatar, and between robots."""
        for name, (x, y, hx, hy, yaw) in self.obstacles.items():
            c, s = math.cos(-yaw), math.sin(-yaw)
            for robot, (px, py) in self.poses.items():
                lx, ly = c * (px - x) - s * (py - y), s * (px - x) + c * (py - y)
                d = math.hypot(max(abs(lx) - hx, 0.0), max(abs(ly) - hy, 0.0))
                self.note_closest(f"{name}: robot centre to obstacle edge", d, t, robot, (px, py))
        for name, w in self.walks.items():
            for robot, (px, py) in self.poses.items():
                d = math.hypot(px - w["pos"][0], py - w["pos"][1])
                self.note_closest(f"{name}: robot centre to avatar", d, t, robot, (px, py))
        names = sorted(self.poses)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                at_home = [math.dist(self.poses[r], self.home[r]) < 1.0 for r in (a, b)]
                if all(at_home):
                    continue
                d = math.dist(self.poses[a], self.poses[b])
                self.note_closest(f"robots {a} - {b} (centres, not both in their bays)", d, t, f"{a},{b}",
                                  self.poses[a])

    # ------------------------------------------------------------------ obstacle
    def start_obstacle(self, t, ev, who):
        from pxr import Gf, UsdGeom, UsdPhysics

        x, y = (float(v) for v in ev["at"])
        lx, ly, lz = (float(v) for v in ev["size"])
        yaw = float(ev.get("yaw", 0.0))
        path = f"/World/Scenario/{ev['name']}"
        cube = UsdGeom.Cube.Define(self.stage, path)
        cube.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(cube)
        xf.AddTranslateOp().Set(Gf.Vec3d(x, y, lz / 2.0))
        xf.AddRotateZOp().Set(yaw)
        xf.AddScaleOp().Set(Gf.Vec3f(lx, ly, lz))
        cube.CreateDisplayColorAttr([Gf.Vec3f(*ev.get("color", [0.85, 0.45, 0.1]))])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        self.obstacles[ev["name"]] = (x, y, lx / 2.0, ly / 2.0, math.radians(yaw))
        self.log("start", t, event=ev["name"], do="obstacle", robot=who, at=[x, y], size=[lx, ly, lz],
                 detail=self.scenarios.describe(ev))

    def end_obstacle(self, t, ev, who):
        self.stage.RemovePrim(f"/World/Scenario/{ev['name']}")
        self.obstacles.pop(ev["name"], None)
        self.log("end", t, event=ev["name"], do="obstacle", detail="obstacle removed")

    # ------------------------------------------------------------------ walk
    def start_walk(self, t, ev, who):
        from pxr import Gf, UsdGeom

        prim = self.stage.GetPrimAtPath(ev["prim"])
        if not prim.IsValid() or not prim.IsActive():
            self.log("error", t, event=ev["name"], detail=f"{ev['prim']} is not in the stage (see --avatars)")
            return
        xf = UsdGeom.Xformable(prim)
        ops = {op.GetOpName(): op for op in xf.GetOrderedXformOps()}
        translate = ops.get("xformOp:translate") or xf.AddTranslateOp()
        rotate = ops.get("xformOp:rotateZ")
        start = translate.Get() or Gf.Vec3d(0, 0, 0)
        points = [(float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 else 0.0) for p in ev["path"]]
        self.walks[ev["name"]] = {"ev": ev, "translate": translate, "rotate": rotate, "z": start[2],
                                  "pos": [start[0], start[1]], "points": points, "i": 0, "wait_until": None,
                                  "speed": float(ev.get("speed", 1.0)), "yaw_offset": float(ev.get("yaw_offset", -90.0))}
        self.log("start", t, event=ev["name"], do="walk", robot=who, at=[round(start[0], 2), round(start[1], 2)],
                 detail=self.scenarios.describe(ev))

    def step_walks(self, t, dt):
        from pxr import Gf

        for name in list(self.walks):
            w = self.walks[name]
            if w["i"] >= len(w["points"]):
                continue
            if w["wait_until"] is not None:
                if t < w["wait_until"]:
                    continue
                w["wait_until"] = None
                w["i"] += 1
                continue
            tx, ty, wait = w["points"][w["i"]]
            dx, dy = tx - w["pos"][0], ty - w["pos"][1]
            dist = math.hypot(dx, dy)
            step = w["speed"] * dt
            if w["rotate"] is not None and dist > 1e-3:
                w["rotate"].Set(math.degrees(math.atan2(dy, dx)) + w["yaw_offset"])
            if dist <= step:
                w["pos"] = [tx, ty]
                self.log("arrive", t, event=name, do="walk", at=[tx, ty],
                         detail=f"waits {wait:g} s" if wait > 0 else "")
                if wait > 0:
                    w["wait_until"] = t + wait
                else:
                    w["i"] += 1
            else:
                w["pos"] = [w["pos"][0] + dx / dist * step, w["pos"][1] + dy / dist * step]
            w["translate"].Set(Gf.Vec3d(w["pos"][0], w["pos"][1], w["z"]))

    def end_walk(self, t, ev, who):
        self.log("end", t, event=ev["name"], do="walk")

    # ------------------------------------------------------------------ breakdown
    # the robot's differential_drive graph: Twist subscriber -> BreakVector3 nodes -> these controller inputs
    DRIVE_LINKS = (("break_3_vector_01.outputs:x", "differential_controller_01.inputs:linearVelocity"),
                   ("break_3_vector.outputs:z", "differential_controller_01.inputs:angularVelocity"))

    def _drive(self, robot):
        return f"/World/AMRs/{robot}/iw_hub/differential_drive"

    def start_breakdown(self, t, ev, who):
        import omni.graph.core as og

        robot = who if ev.get("robot", "trigger") == "trigger" else ev["robot"]
        if robot not in self.chassis:
            self.log("error", t, event=ev["name"], detail=f"breakdown: no robot {robot!r} in the stage")
            return
        g = self._drive(robot)
        for src, dst in self.DRIVE_LINKS:     # cut the Twist from the controller, command 0 (it ramps down)
            og.Controller.disconnect(f"{g}/{src}", f"{g}/{dst}")
            og.Controller.set(og.Controller.attribute(f"{g}/{dst}"), 0.0)
        self.broken[ev["name"]] = robot
        self.log("start", t, event=ev["name"], do="breakdown", robot=robot,
                 at=[round(v, 2) for v in self.poses.get(robot, (0, 0))],
                 detail=f"{robot} breaks down: drive stopped, ignores /cmd_vel")

    def end_breakdown(self, t, ev, who):
        import omni.graph.core as og

        robot = self.broken.pop(ev["name"], None)
        if robot is None:
            return
        g = self._drive(robot)
        for src, dst in self.DRIVE_LINKS:
            og.Controller.connect(f"{g}/{src}", f"{g}/{dst}")
        self.log("end", t, event=ev["name"], do="breakdown", robot=robot,
                 at=[round(v, 2) for v in self.poses.get(robot, (0, 0))], detail=f"{robot} repaired")

    # ------------------------------------------------------------------ end of run
    def finish(self):
        for key, (d, t, robot, x, y) in sorted(self.closest.items()):
            self.log("closest", t, what=key, metres=round(d, 2), robot=robot, at=[round(x, 2), round(y, 2)])
        for robot, points in sorted(self.tracks.items()):
            self.log("track", self.last_t, robot=robot, step_m=self.TRACK_STEP, points=points)
        left = self.clock.pending()
        self.log("finish", self.last_t, detail=f"events not finished: {', '.join(left)}" if left else
                 "all world events finished")
        if self.log_file:
            self.log_file.close()
            self.log_file = None


def read_run(run_dir):
    """(tracks, scenario name) of a recorded run: robot -> [[t, x, y], ...] (Isaac Sim ground truth from
    sim_events.jsonl, else the poses Open-RMF got, results.json), and the scenario it ran, if any."""
    run_dir = Path(run_dir)
    tracks, name = {}, None
    sim = run_dir / "sim_events.jsonl"
    if sim.is_file():
        for line in sim.read_text(encoding="utf-8").splitlines():
            try:
                e = json.loads(line)
            except ValueError:
                continue
            if e.get("action") == "track" and e.get("points"):
                tracks[e["robot"]] = [p for p in e["points"] if p[0] is not None]
            elif e.get("action") == "scenario" and name is None and ":" in str(e.get("detail", "")):
                name = e["detail"].split(":")[0].strip()
    res = run_dir / "results.json"
    if res.is_file():
        d = json.loads(res.read_text(encoding="utf-8"))
        for robot, r in (d.get("robots") or {}).items():
            if robot not in tracks and r.get("track"):
                tracks[robot] = [p for p in r["track"] if p[0] is not None]
    if not tracks:
        raise RuntimeError(f"--replay: no robot tracks in {run_dir} (sim_events.jsonl or results.json)")
    return tracks, name


class Replayer:
    """--replay: moves each robot of a recorded run along its track (physics off), once per update.

    A track has a point every 0.5 m. Where two points are far apart in time the robot stood still: it holds the
    first point and drives the last stretch at about 0.6 m/s. Heading = direction of travel, turned at most 0.8 rad/s
    (the robots turn on the spot), so it turns where it stopped, as the real robot did."""

    SPEED, TURN = 0.6, 0.8

    def __init__(self, stage, tracks):
        from pxr import Gf, Usd, UsdGeom

        self.robots = {}
        for name, pts in tracks.items():
            root = stage.GetPrimAtPath(f"/World/AMRs/{name}")
            chassis = stage.GetPrimAtPath(f"/World/AMRs/{name}/iw_hub/chassis")
            if not root.IsValid() or not chassis.IsValid() or len(pts) < 1:
                print(f"replay: {name} is not in the stage, skipped", flush=True)
                continue
            t0 = Usd.TimeCode.Default()
            root_w = UsdGeom.Xformable(root).ComputeLocalToWorldTransform(t0)
            parent_w = UsdGeom.Xformable(root.GetParent()).ComputeLocalToWorldTransform(t0)
            chassis_w = UsdGeom.Xformable(chassis).ComputeLocalToWorldTransform(t0)
            local = chassis_w * root_w.GetInverse()           # chassis relative to the robot's root prim
            op = UsdGeom.Xformable(root).MakeMatrixXform()    # one matrix op, set every update
            op.Set(root_w * parent_w.GetInverse())
            self.robots[name] = {"pts": pts, "op": op, "local_inv": local.GetInverse(), "parent_inv": parent_w.GetInverse(),
                                 "z": chassis_w.ExtractTranslation()[2], "yaw": None, "t": None, "i": 0}
        self.duration = max((r["pts"][-1][0] for r in self.robots.values()), default=0.0)
        self.Gf = Gf

    def position(self, r, t):
        pts, i = r["pts"], r["i"]
        if t <= pts[0][0]:
            return pts[0][1], pts[0][2], None
        while i < len(pts) - 2 and pts[i + 1][0] <= t:
            i += 1
        while i > 0 and pts[i][0] > t:
            i -= 1
        r["i"] = i
        if i >= len(pts) - 1 or t >= pts[-1][0]:
            return pts[-1][1], pts[-1][2], None
        (ta, xa, ya), (tb, xb, yb) = pts[i], pts[i + 1]
        d = math.hypot(xb - xa, yb - ya)
        move = min(tb - ta, max(d / self.SPEED, 1e-3))      # drive the stretch, stand still the rest
        f = 0.0 if t < tb - move else (t - (tb - move)) / move
        heading = math.atan2(yb - ya, xb - xa) if d > 0.05 else None
        return xa + (xb - xa) * f, ya + (yb - ya) * f, heading

    def update(self, t):
        Gf = self.Gf
        for r in self.robots.values():
            x, y, want = self.position(r, t)
            dt = 0.0 if r["t"] is None else max(0.0, t - r["t"])
            r["t"] = t
            if r["yaw"] is None:
                r["yaw"] = want if want is not None else math.pi / 2
            elif want is not None:
                d = math.atan2(math.sin(want - r["yaw"]), math.cos(want - r["yaw"]))
                step = self.TURN * dt
                r["yaw"] += d if abs(d) <= step else math.copysign(step, d)
            world = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(r["yaw"])))
            world.SetTranslateOnly(Gf.Vec3d(x, y, r["z"]))
            r["op"].Set(r["local_inv"] * world * r["parent_inv"])  # root so that the chassis lands on (x, y, yaw)


def stop_physics_and_sensors(stage):
    """For a replay: deactivate the physics scene (the stage then keeps the poses set) and the robots' and the
    bridge's OmniGraphs (drive, odometry, LiDARs, ROS 2 topics), which a replay does not need."""
    off = []
    for prim in list(stage.Traverse()):
        path = str(prim.GetPath())
        if prim.GetTypeName() == "PhysicsScene" or (prim.GetTypeName() == "OmniGraph" and (
                path.startswith("/World/AMRs/") or path.startswith(ROS_READY_GRAPH))):
            off.append(path)
    for path in off:
        p = stage.GetPrimAtPath(path)
        if p.IsValid():
            p.SetActive(False)
    print(f"replay: physics and {len(off) - 1 if off else 0} robot / bridge graphs off", flush=True)


# x0, x1, y0, y1 in world metres: the apron, stands, terminal, lots and forecourt (the SLAM map's extent)
AIRPORT_EXTENT = (-95.0, 110.0, -35.0, 102.0)


def record(stage, args, simulation_app, on_update=None):
    """Play and record the chase and overview views into args.record until the stop file or the time limit."""
    import shutil
    import subprocess

    import numpy as np
    import omni.replicator.core as rep
    import omni.timeline
    from pxr import Gf, UsdGeom

    if shutil.which("ffmpeg") is None:
        raise RuntimeError("--record needs ffmpeg (sudo apt install ffmpeg)")
    follow = None
    if args.record_robot == 0:            # follow whichever robot is at work
        chassis_paths = {p.GetName(): f"{p.GetPath()}/iw_hub/chassis"
                         for p in stage.GetPrimAtPath("/World/AMRs").GetChildren()
                         if p.IsActive() and stage.GetPrimAtPath(f"{p.GetPath()}/iw_hub/chassis").IsValid()}
        if not chassis_paths:
            raise RuntimeError("--record-robot 0: no robots under /World/AMRs")
        follow = FollowCamera(stage, chassis_paths)
        chassis = None
    else:
        chassis = f"/World/AMRs/iw_hub_{args.record_robot}/iw_hub/chassis"
        if not stage.GetPrimAtPath(chassis).IsValid():
            raise RuntimeError(f"--record-robot {args.record_robot}: {chassis} is not in the stage (see --robots)")
    w, h = (int(v) for v in args.record_size.lower().split("x"))

    def camera(path, eye, target, focal_length):
        cam = UsdGeom.Camera.Define(stage, path)
        cam.CreateFocalLengthAttr(focal_length)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 2000.0))
        look = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
        op = UsdGeom.Xformable(cam).AddTransformOp()
        op.Set(look.GetInverse())      # USD cameras look down -Z
        return path, op

    def robot_camera(name, eye, target, focal_length):
        """Riding on the chassis (x forward, z up), or following the robot at work (--record-robot 0)."""
        if follow is None:
            return camera(f"{chassis}/{name}", eye, target, focal_length)[0]
        path, op = camera(f"/World/{name}", eye, target, focal_length)
        follow.add(op, eye, target)
        return path

    # 6 m behind and 3 m up, looking just ahead of the robot; and 18 m up, looking down at it (forward = up)
    cameras = [robot_camera("record_chase_camera", (-6.0, 0.0, 3.0), (3.0, 0.0, 0.3), 16.0)]
    if args.record_overview == "above":
        cameras.append(robot_camera("record_above_camera", (-3.0, 0.0, 18.0), (1.5, 0.0, 0.0), 18.0))
    else:
        view = [float(v) for v in args.record_overview.split(",")]
        cameras.append(camera("/World/record_overview_camera", view[:3], view[3:], 18.0)[0])
    # third view, a full-width row under the two: straight down on the whole airport, north up. A USD camera with
    # no rotation looks down its -Z with +Y up in the image, i.e. straight down with world north at the top.
    top = None
    if args.record_top != "none":
        tw = 2 * w
        th = int(round(tw * 9 / 16 / 2)) * 2
        if args.record_top == "airport":
            x0, x1, y0, y1 = AIRPORT_EXTENT
            span = max(x1 - x0, (y1 - y0) * tw / th) * 1.08          # metres across the image, with a small border
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            ap = 20.955                                             # mm, USD's default horizontal aperture
            focal = 60.0                                            # long lens from high up: little lean on the
            height = span / 2 / (ap / 2 / focal)                    # tails and boarding bridges (about 780 m)
            cam = UsdGeom.Camera.Define(stage, "/World/record_top_camera")
            cam.CreateFocalLengthAttr(focal)
            cam.CreateHorizontalApertureAttr(ap)
            cam.CreateVerticalApertureAttr(ap * th / tw)
            cam.CreateClippingRangeAttr(Gf.Vec2f(1.0, 5000.0))
            UsdGeom.Xformable(cam).AddTransformOp().Set(Gf.Matrix4d().SetTranslate(Gf.Vec3d(cx, cy, height)))
            top = ("/World/record_top_camera", (tw, th))
        else:
            view = [float(v) for v in args.record_top.split(",")]
            top = (camera("/World/record_top_camera", view[:3], view[3:], 18.0)[0], (tw, th))
    annotators = []
    for path, size in [(p, (w, h)) for p in cameras] + ([top] if top else []):
        product = rep.create.render_product(path, size)
        annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        annotator.attach([product])
        annotators.append(annotator)
    frame_w, frame_h = w * len(cameras), h + (top[1][1] if top else 0)
    out = Path(args.record).expanduser().resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    ffmpeg = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{frame_w}x{frame_h}",
         "-r", f"{args.record_fps:g}", "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "20",
         "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)],
        stdin=subprocess.PIPE)
    stop_file = Path(args.record_stop_file).expanduser() if args.record_stop_file else None
    if stop_file and stop_file.exists():
        stop_file.unlink()
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    t0, frames, next_t, reason = None, 0, 0.0, "time limit"
    who = "the robot at work" if follow is not None else f"iw_hub_{args.record_robot}"
    print(f"recording {out} (chase camera on {who} + {args.record_overview} view"
          f"{' + ' + args.record_top + ' view from the top' if top else ''}, {frame_w}x{frame_h}, {args.record_fps:g} fps of "
          "simulation time)", flush=True)
    try:
        while simulation_app.is_running():
            simulation_app.update()
            t = timeline.get_current_time()
            t0 = t if t0 is None else t0
            if on_update is not None:
                on_update(t)
            if follow is not None:
                try:
                    follow.update(t)
                except Exception as e:  # noqa: BLE001  keep recording with the cameras where they are
                    print(f"follow camera stopped: {e}", flush=True)
                    follow = None
            if t - t0 + 1e-9 >= next_t:
                images = [a.get_data() for a in annotators]
                if all(getattr(im, "size", 0) for im in images):
                    views = [np.asarray(im)[:, :, :3] for im in images]
                    frame = np.concatenate(views[:len(cameras)], axis=1)
                    if top:                                         # the airport view under the two
                        frame = np.concatenate([frame, views[len(cameras)]], axis=0)
                    ffmpeg.stdin.write(np.ascontiguousarray(frame, dtype=np.uint8).tobytes())
                    frames += 1
                    next_t += 1.0 / args.record_fps
                    if frames % int(args.record_fps * 10) == 0:
                        print(f"  {frames} frames, {t - t0:.0f} s of simulation time", flush=True)
            if stop_file and stop_file.exists():
                reason = f"{stop_file} appeared"
                break
            if t - t0 >= args.record_max_seconds:
                break
    finally:
        ffmpeg.stdin.close()
        ffmpeg.wait()
    print(f"recorded {out}: {frames} frames, {frames / args.record_fps:.1f} s (stopped: {reason})", flush=True)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scene",
        default=str(WORKSPACE_ROOT / "scene" / "airport_scene_v5.usd"),
        help="USD stage to open (default: scene/airport_scene_v5.usd; the robot alone: scene/archive/amr.usd "
        "with --robot-prim /Root/iw_hub_1)",
    )
    parser.add_argument(
        "--robot-prim",
        default="/World/amr/iw_hub_1",
        help="Articulation root prim in the USD stage (default: /World/amr/iw_hub_1, the robot in "
        "airport_scene_v5.usd)",
    )
    parser.add_argument(
        "--cmd-vel-topic",
        default="cmd_vel",
        help="geometry_msgs/Twist topic that drives the robot (the USD's own default is cmd_vel_iw_1)",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Run Isaac Sim without its graphical interface",
    )
    parser.add_argument(
        "--fleet",
        type=int,
        default=1,
        help="number of robots to simulate: the first N of robots.yaml (robot 1 is the scene's own; 2..N are "
        "added at runtime). With N > 1 every robot is driven on /cmd_vel_iw_<id>",
    )
    parser.add_argument(
        "--robots-file",
        default=str(WORKSPACE_ROOT / "src" / "amr_navigation" / "config" / "robots.yaml"),
        help="fleet list with spawn poses (default: src/amr_navigation/config/robots.yaml)",
    )
    parser.add_argument(
        "--robots",
        default=None,
        help="ROS-ready scenes only: robot ids to simulate, e.g. 1,7,11,27 or 1-4 (default: all in the scene); "
        "the others are deactivated, so they are not loaded",
    )
    parser.add_argument(
        "--no-avatars",
        action="store_true",
        help="ROS-ready scenes only: leave out /World/Avatars (passengers and staff), which load slowly",
    )
    parser.add_argument(
        "--avatars",
        default=None,
        help="ROS-ready scenes only: keep only these avatars of /World/Avatars (comma-separated names, e.g. "
        "ramp_crew_1a); the others are left out",
    )
    scen = parser.add_argument_group("problem scenarios (ROS-ready scenes, task T14)")
    scen.add_argument("--scenario", default=None, metavar="FILE.yaml",
                      help="run this scenario's world events (src/amr_fleet_tasks/scenarios/*.yaml)")
    scen.add_argument("--scenario-log", default=None, metavar="FILE.jsonl",
                      help="append the scenario's events and closest approaches here (JSON lines)")
    rec = parser.add_argument_group("recording (ROS-ready scenes)")
    rec.add_argument("--record", default=None, metavar="OUT.mp4", help="record a video of the run (needs ffmpeg)")
    rec.add_argument("--record-robot", type=int, default=1,
                     help="robot id the chase camera follows (default 1); 0 = follow the robot at work (the first to "
                     "leave its bay, then whichever is moving)")
    rec.add_argument("--record-size", default="960x540",
                     help="size of each of the two views (default 960x540); the top view is twice as wide")
    rec.add_argument("--record-fps", type=float, default=30.0, help="frames per second of simulation time")
    rec.add_argument("--record-overview", default="above", metavar="above|EX,EY,EZ,TX,TY,TZ",
                     help="second view: 'above' (default) follows the robot from 18 m up; or a fixed camera at "
                     "EX,EY,EZ looking at TX,TY,TZ (world metres), e.g. 45,28,40,44,68,0 over the terminal")
    rec.add_argument("--record-top", default="airport", metavar="airport|none|EX,EY,EZ,TX,TY,TZ",
                     help="third view, a full-width row under the two: 'airport' (default) looks straight down on "
                     "the whole airport (all robots, aircraft and terminal, north up); 'none' leaves it out; or a fixed "
                     "camera at EX,EY,EZ looking at TX,TY,TZ")
    rec.add_argument("--record-stop-file", default=None, help="stop recording when this file exists")
    rec.add_argument("--record-max-seconds", type=float, default=600.0, help="stop after this much simulation time")
    rep = parser.add_argument_group("replay of a recorded run (ROS-ready scenes, task T21)")
    rep.add_argument("--replay", default=None, metavar="RUN_DIR",
                     help="play a recorded run back (docs/results/<task>/<scenario>): robots follow their tracks, "
                     "physics off; with --record, records the three views")
    rep.add_argument("--replay-speed", type=float, default=4.0, help="times faster than the recorded simulation (4)")
    rep.add_argument("--replay-from", type=float, default=0.0, help="start this many seconds into the run")
    rep.add_argument("--replay-no-events", action="store_true", help="leave out the scenario's world events")
    args, _ = parser.parse_known_args()
    if args.replay:
        # the run's robots and the scenario's avatars, as the run had them
        tracks, name = read_run(args.replay)
        args._replay_tracks, args._replay_name = tracks, name
        if args.robots is None:
            args.robots = ",".join(str(int(n.rsplit("_", 1)[-1])) for n in sorted(tracks))
        scen_file = WORKSPACE_ROOT / "src" / "amr_fleet_tasks" / "scenarios" / f"{name}.yaml" if name else None
        if scen_file is not None and scen_file.is_file():
            sc = yaml.safe_load(scen_file.read_text(encoding="utf-8"))
            if args.avatars is None and not args.no_avatars:
                if sc.get("avatars"):
                    args.avatars = ",".join(sc["avatars"])
                else:
                    args.no_avatars = True
            if not args.replay_no_events and args.scenario is None:
                args.scenario = str(scen_file)
        elif args.avatars is None:
            args.no_avatars = True
        if args.record and args.record_robot == 1 and "--record-robot" not in sys.argv:
            args.record_robot = 0                           # follow the robot at work
    scene_path = Path(args.scene).expanduser().resolve()
    if not scene_path.is_file():
        parser.error(f"USD stage does not exist: {scene_path}")
    return args, scene_path


def replay(stage, args, simulation_app, app_utils):
    """--replay: play a recorded run back (see the module docstring)."""
    global USE_PHYSX
    import omni.timeline

    USE_PHYSX = False
    stop_physics_and_sensors(stage)
    player = Replayer(stage, args._replay_tracks)
    scenario = None
    if args.scenario:
        scenario = StageScenario(stage, args.scenario, args.scenario_log)
        scenario.replay = True
    speed, start = max(0.05, args.replay_speed), max(0.0, args.replay_from)
    left = max(1.0, player.duration - start)
    print(f"replay: {args.replay}: {len(player.robots)} robots ({', '.join(sorted(player.robots))}), "
          f"{player.duration:.0f} s of simulation from {start:.0f} s at {speed:g}x"
          f"{', scenario ' + args._replay_name if scenario else ''}", flush=True)

    def on_update(t):                                   # t: seconds of the replay's own timeline
        run_t = start + t * speed
        player.update(run_t)
        if scenario is not None:
            scenario.update(run_t)

    try:
        if args.record:
            args.record_max_seconds = left / speed
            record(stage, args, simulation_app, on_update)
            return
        timeline = omni.timeline.get_timeline_interface()
        app_utils.play()
        t0 = None
        while simulation_app.is_running():
            simulation_app.update()
            t = timeline.get_current_time()
            t0 = t if t0 is None else t0
            on_update(t - t0)
            if start + (t - t0) * speed > player.duration + 5.0:
                print("replay: end of the run (close the window, or keep looking around)", flush=True)
                while simulation_app.is_running():
                    simulation_app.update()
                return
    finally:
        if scenario is not None:
            scenario.finish()


def main():
    args, scene_path = parse_args()
    simulation_app = SimulationApp({"headless": args.headless})

    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    import omni
    import omni.graph.core as og
    import usdrt.Sdf

    scenario = None
    try:
        app_utils.enable_extension("isaacsim.ros2.bridge")
        app_utils.enable_extension("isaacsim.sensors.physics.nodes")
        app_utils.enable_extension("isaacsim.robot.wheeled_robots.nodes")
        if args.record:
            app_utils.enable_extension("omni.replicator.core")
        simulation_app.update()

        open_path = scene_path
        keep_avatars = [a.strip() for a in args.avatars.split(",") if a.strip()] if args.avatars else None
        if args.robots is not None or args.no_avatars or keep_avatars is not None:
            keep = parse_ids(args.robots) if args.robots is not None else None
            open_path, kept = wrapper_layer(scene_path, keep, args.no_avatars, keep_avatars)
            avatars_note = (f", avatars {', '.join(keep_avatars)} only" if keep_avatars is not None else
                            ", without avatars" if args.no_avatars else "")
            print(f"opening {scene_path.name} with {len(kept)} robots ({', '.join(kept)})"
                  f"{avatars_note} via {open_path}", flush=True)
        omni.usd.get_context().open_stage(str(open_path))
        while stage_utils.is_stage_loading():
            simulation_app.update()

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            raise RuntimeError(f"Isaac Sim failed to open stage: {scene_path}")

        if stage.GetPrimAtPath(ROS_READY_GRAPH).IsValid():
            # Scene prepared by tools/make_scene_ros_ready.py: its robots already have their own topics and the
            # scene publishes /clock itself, so nothing is retargeted, added or spawned.
            robots = sorted(str(p.GetParent().GetPath()) for p in stage.Traverse()
                            if p.GetName() == "differential_drive" and p.GetTypeName() == "OmniGraph")
            if args.fleet > 1:
                print(f"--fleet ignored: this scene already contains its robots ({len(robots)})", flush=True)
            for path in robots:
                twist = stage.GetPrimAtPath(f"{path}/differential_drive/ros2_subscribe_twist")
                odom = stage.GetPrimAtPath(f"{path}/transform_tree_odometry/ros2_publish_odometry")
                topic = lambda prim, a="inputs:topicName": (prim.GetAttribute(a).Get() if prim else None) or "?"
                print(f"  {path}: /{topic(twist).lstrip('/')} drives it, odometry on /{topic(odom).lstrip('/')}",
                      flush=True)
            print(f"Isaac Sim ROS 2 bridge ready: {len(robots)} robots; {ROS_READY_GRAPH} publishes /clock and "
                  "/<robot>/joint_states; each robot's graphs publish its LiDARs, odometry and /tf.", flush=True)
            if args.replay:
                return replay(stage, args, simulation_app, app_utils)
            if args.scenario:
                scenario = StageScenario(stage, args.scenario, args.scenario_log)
            on_update = scenario.update if scenario is not None else None
            if args.record:
                record(stage, args, simulation_app, on_update)
                return
            import omni.timeline
            timeline = omni.timeline.get_timeline_interface()
            app_utils.play()
            while simulation_app.is_running():
                simulation_app.update()
                if on_update is not None:
                    on_update(timeline.get_current_time())
            return

        robot = stage.GetPrimAtPath(args.robot_prim)
        if not robot.IsValid():
            raise RuntimeError(
                f"Robot articulation prim {args.robot_prim!r} is missing from {scene_path}"
            )

        if args.fleet > 1:
            with open(args.robots_file, "r", encoding="utf-8") as f:
                fleet = yaml.safe_load(f)["robots"][: args.fleet]
            if len(fleet) < args.fleet:
                raise RuntimeError(f"--fleet {args.fleet}: {args.robots_file} lists only {len(fleet)} robots")
            if int(fleet[0]["id"]) != 1:
                raise RuntimeError("--fleet expects iw_hub_1 (the scene's own robot) first in robots.yaml")
            template = str(Path(args.robot_prim).parent)
            spawn_fleet(stage, simulation_app, template, fleet, stage_utils, og)
            if args.cmd_vel_topic != "cmd_vel_iw_1":
                print(f"--fleet: robot 1 is driven on cmd_vel_iw_1 like the others (ignoring "
                      f"--cmd-vel-topic {args.cmd_vel_topic})", flush=True)
                args.cmd_vel_topic = "cmd_vel_iw_1"

        # Drive: reuse the robot's own differential_drive graph, listening on the requested topic.
        twist_subscriber = f"{args.robot_prim}/differential_drive/ros2_subscribe_twist"
        if not stage.GetPrimAtPath(twist_subscriber).IsValid():
            raise RuntimeError(
                f"Drive graph node {twist_subscriber} is missing from {scene_path}; "
                "this script expects the iw_hub differential_drive OmniGraph"
            )
        og.Controller.set(
            og.Controller.attribute(f"{twist_subscriber}.inputs:topicName"), args.cmd_vel_topic
        )

        graph_path = f"{args.robot_prim}/ros2_bridge"
        if stage.GetPrimAtPath(graph_path).IsValid():
            raise RuntimeError(
                f"Bridge graph already exists at {graph_path}; choose a different robot prim "
                "or remove the duplicate graph from the stage"
            )

        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ROS2Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("ReadJointState", "isaacsim.sensors.physics.IsaacReadJointState"),
                    ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                    ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ReadJointState.inputs:execIn"),
                    ("ReadJointState.outputs:execOut", "PublishJointState.inputs:execIn"),
                    ("ReadJointState.outputs:jointNames", "PublishJointState.inputs:jointNames"),
                    (
                        "ReadJointState.outputs:jointPositions",
                        "PublishJointState.inputs:jointPositions",
                    ),
                    (
                        "ReadJointState.outputs:jointVelocities",
                        "PublishJointState.inputs:jointVelocities",
                    ),
                    (
                        "ReadJointState.outputs:jointEfforts",
                        "PublishJointState.inputs:jointEfforts",
                    ),
                    (
                        "ReadJointState.outputs:jointDofTypes",
                        "PublishJointState.inputs:jointDofTypes",
                    ),
                    (
                        "ReadJointState.outputs:stageMetersPerUnit",
                        "PublishJointState.inputs:stageMetersPerUnit",
                    ),
                    (
                        "ReadJointState.outputs:sensorTime",
                        "PublishJointState.inputs:sensorTime",
                    ),
                    ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                    ("ROS2Context.outputs:context", "PublishClock.inputs:context"),
                    ("ROS2Context.outputs:context", "PublishJointState.inputs:context"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("ReadJointState.inputs:prim", [usdrt.Sdf.Path(args.robot_prim)]),
                    ("PublishClock.inputs:topicName", "clock"),
                    ("PublishJointState.inputs:topicName", "joint_states"),
                ],
            },
        )

        print(
            f"Isaac Sim ROS 2 bridge ready: /{args.cmd_vel_topic.lstrip('/')} drives the AMR "
            "(the stage's differential_drive graph); /clock and /joint_states are published by "
            "this graph; the stage's other graphs provide /chassis/odom_iw_1, /tf and LiDAR topics.",
            flush=True,  # visible immediately even when output is redirected to a file
        )
        app_utils.play()
        while simulation_app.is_running():
            simulation_app.update()
    except KeyboardInterrupt:
        pass
    finally:
        if scenario is not None:
            scenario.finish()
        app_utils.stop()
        simulation_app.close()


if __name__ == "__main__":
    main()
