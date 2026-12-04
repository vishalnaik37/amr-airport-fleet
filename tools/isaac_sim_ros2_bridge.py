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
high above it (or a fixed overview camera, --record-overview), side by side, one frame per 1/--record-fps of simulation time (so the video plays at simulation
speed, however slowly Isaac Sim runs). Recording stops when --record-stop-file appears or after --record-max-seconds
of simulation time, and Isaac Sim then exits (tools/record_lane_drive.sh drives a robot along the lanes meanwhile).
"""

import argparse
import math
import os
import re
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


def wrapper_layer(scene_path, keep_ids, no_avatars):
    """Write a temporary .usda that sub-layers the scene and deactivates the robots not in keep_ids (None = keep all)
    and, with no_avatars, /World/Avatars; return its path and the list of robots it keeps."""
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
    if no_avatars and probe.GetPrimAtPath("/World/Avatars").IsValid():
        Sdf.CreatePrimInLayer(layer, "/World/Avatars").SetInfo("active", False)
    layer.Save()
    return Path(path), [present[i] for i in keep]


def record(stage, args, simulation_app):
    """Play and record the chase and overview views into args.record until the stop file or the time limit."""
    import shutil
    import subprocess

    import numpy as np
    import omni.replicator.core as rep
    import omni.timeline
    from pxr import Gf, UsdGeom

    if shutil.which("ffmpeg") is None:
        raise RuntimeError("--record needs ffmpeg (sudo apt install ffmpeg)")
    chassis = f"/World/AMRs/iw_hub_{args.record_robot}/iw_hub/chassis"
    if not stage.GetPrimAtPath(chassis).IsValid():
        raise RuntimeError(f"--record-robot {args.record_robot}: {chassis} is not in the stage (see --robots)")
    w, h = (int(v) for v in args.record_size.lower().split("x"))

    def camera(path, eye, target, focal_length):
        cam = UsdGeom.Camera.Define(stage, path)
        cam.CreateFocalLengthAttr(focal_length)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 2000.0))
        look = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
        UsdGeom.Xformable(cam).AddTransformOp().Set(look.GetInverse())      # USD cameras look down -Z
        return path

    # cameras riding on the chassis (x forward, z up): 6 m behind and 3 m up, looking just ahead of the robot; and
    # 18 m up, looking down at it (forward = up in the image)
    cameras = [camera(f"{chassis}/record_chase_camera", (-6.0, 0.0, 3.0), (3.0, 0.0, 0.3), 16.0)]
    if args.record_overview == "above":
        cameras.append(camera(f"{chassis}/record_above_camera", (-3.0, 0.0, 18.0), (1.5, 0.0, 0.0), 18.0))
    else:
        view = [float(v) for v in args.record_overview.split(",")]
        cameras.append(camera("/World/record_overview_camera", view[:3], view[3:], 18.0))
    annotators = []
    for path in cameras:
        product = rep.create.render_product(path, (w, h))
        annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        annotator.attach([product])
        annotators.append(annotator)
    out = Path(args.record).expanduser().resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    ffmpeg = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w * len(cameras)}x{h}",
         "-r", f"{args.record_fps:g}", "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "20",
         "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)],
        stdin=subprocess.PIPE)
    stop_file = Path(args.record_stop_file).expanduser() if args.record_stop_file else None
    if stop_file and stop_file.exists():
        stop_file.unlink()
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    t0, frames, next_t, reason = None, 0, 0.0, "time limit"
    print(f"recording {out} (chase camera on iw_hub_{args.record_robot} + {args.record_overview} view, {args.record_fps:g} fps of "
          "simulation time)", flush=True)
    try:
        while simulation_app.is_running():
            simulation_app.update()
            t = timeline.get_current_time()
            t0 = t if t0 is None else t0
            if t - t0 + 1e-9 >= next_t:
                images = [a.get_data() for a in annotators]
                if all(getattr(im, "size", 0) for im in images):
                    frame = np.concatenate([np.asarray(im)[:, :, :3] for im in images], axis=1)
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
    rec = parser.add_argument_group("recording (ROS-ready scenes)")
    rec.add_argument("--record", default=None, metavar="OUT.mp4", help="record a video of the run (needs ffmpeg)")
    rec.add_argument("--record-robot", type=int, default=1, help="robot id the chase camera follows (default 1)")
    rec.add_argument("--record-size", default="960x540", help="size of each of the two views (default 960x540)")
    rec.add_argument("--record-fps", type=float, default=30.0, help="frames per second of simulation time")
    rec.add_argument("--record-overview", default="above", metavar="above|EX,EY,EZ,TX,TY,TZ",
                     help="second view: 'above' (default) follows the robot from 18 m up; or a fixed camera at "
                     "EX,EY,EZ looking at TX,TY,TZ (world metres), e.g. 45,28,40,44,68,0 over the terminal")
    rec.add_argument("--record-stop-file", default=None, help="stop recording when this file exists")
    rec.add_argument("--record-max-seconds", type=float, default=600.0, help="stop after this much simulation time")
    args, _ = parser.parse_known_args()
    scene_path = Path(args.scene).expanduser().resolve()
    if not scene_path.is_file():
        parser.error(f"USD stage does not exist: {scene_path}")
    return args, scene_path


def main():
    args, scene_path = parse_args()
    simulation_app = SimulationApp({"headless": args.headless})

    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    import omni
    import omni.graph.core as og
    import usdrt.Sdf

    try:
        app_utils.enable_extension("isaacsim.ros2.bridge")
        app_utils.enable_extension("isaacsim.sensors.physics.nodes")
        app_utils.enable_extension("isaacsim.robot.wheeled_robots.nodes")
        if args.record:
            app_utils.enable_extension("omni.replicator.core")
        simulation_app.update()

        open_path = scene_path
        if args.robots is not None or args.no_avatars:
            keep = parse_ids(args.robots) if args.robots is not None else None
            open_path, kept = wrapper_layer(scene_path, keep, args.no_avatars)
            print(f"opening {scene_path.name} with {len(kept)} robots ({', '.join(kept)})"
                  f"{', without avatars' if args.no_avatars else ''} via {open_path}", flush=True)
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
            if args.record:
                record(stage, args, simulation_app)
                return
            app_utils.play()
            while simulation_app.is_running():
                simulation_app.update()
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
        app_utils.stop()
        simulation_app.close()


if __name__ == "__main__":
    main()
