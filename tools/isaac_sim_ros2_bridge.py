#!/usr/bin/env python3
"""Open the AMR stage in Isaac Sim, drive it from a ROS 2 Twist topic, and add clock/joint-state publishers.

The robot USD already contains a `differential_drive` OmniGraph (Twist subscriber -> DifferentialController ->
ArticulationController, evaluated every tick). This script points that graph at --cmd-vel-topic instead of
adding a second drive chain: two controllers writing the same wheel joints every tick cancel each other out.

--fleet N adds robots 2..N of src/amr_navigation/config/robots.yaml at their spawn poses, at runtime: each is another
copy of the scene's robot (/World/amr, payload amr.usd) with its topics, frame IDs, TF frame names and lift topic
renamed from robot 1's (_iw_1, iw_hub_1/) to its own (_iw_N, iw_hub_N/). Scene files are not modified.

Scenes prepared by tools/make_scene_ros_ready.py (they contain /World/ROS2_Bridge, e.g.
scene/airport_scene_5amr_v3/airport_scene_5amr_v3.usda with 5 robots) are only opened and played: their robots already
listen on /cmd_vel_iw_<N> and the scene publishes /clock itself.
"""

import argparse
import math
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


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scene",
        default=str(WORKSPACE_ROOT / "scene" / "airport_scene_copy.usd"),
        help="USD stage to open (default: scene/airport_scene_copy.usd; the robot alone: scene/amr.usd "
        "with --robot-prim /Root/iw_hub_1)",
    )
    parser.add_argument(
        "--robot-prim",
        default="/World/amr/iw_hub_1",
        help="Articulation root prim in the USD stage (default: /World/amr/iw_hub_1, the robot in "
        "merge_airport.usd)",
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
        simulation_app.update()

        omni.usd.get_context().open_stage(str(scene_path))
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
