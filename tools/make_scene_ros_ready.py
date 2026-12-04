#!/usr/bin/env python3
"""Make an Isaac Sim airport scene ROS 2 ready: one command per new scene export.

  ~/isaacsim/python.sh tools/make_scene_ros_ready.py scene/archive/airport_scene_5amr_v3.usdz
  ~/isaacsim/python.sh tools/make_scene_ros_ready.py scene/my_scene.usd

What it does
  1. A .usdz is extracted to a folder next to it (scene/<name>/). Exports larger than 2 GiB are cut off by the exporter
     (no zip directory, so Isaac Sim cannot open them); every complete file before the cut is recovered and the lost
     ones are listed (usually only a few textures at the end of the archive).
  2. A small wrapper layer <name>.usda is written next to the scene's root layer. It sub-layers the scene unchanged and
     adds one OmniGraph, /World/ROS2_Bridge, that publishes
        /clock                      simulation time (Nav2, AMCL and RMF run on use_sim_time)
        /iw_hub_N/joint_states      wheel, caster, swivel and lift joints of every robot
  3. It checks every robot's ROS names (cmd_vel, odometry, LiDAR topics and frames, lift topic, TF frames) and reports
     any name two robots share: shared names mean robots answer each other's commands.

Open the .usda (not the original .usd) in Isaac Sim and press Play, or run it with tools/run_isaac_bridge.sh --scene.
Saving in Isaac Sim then writes your edits to the small .usda; the scene layers stay as exported.
"""

import argparse
import os
import struct
import sys
import zlib
from pathlib import Path

GRAPH_PATH = "/World/ROS2_Bridge"
ROBOTS_ROOT = "/World"          # where to look for robots (population mask: only this subtree is loaded)


# --------------------------------------------------------------------------------------------------------------------
# 1. salvage a (possibly truncated) .usdz
# --------------------------------------------------------------------------------------------------------------------
def extract_usdz(src: Path, out_dir: Path):
    """Extract a usdz by walking its local file headers (works when the central directory is missing).

    Returns (root layer path, number of files extracted, names of files lost at the cut)."""
    size = src.stat().st_size
    first, extracted, lost = None, 0, []
    with open(src, "rb") as f:
        offset = 0
        while True:
            f.seek(offset)
            header = f.read(30)
            if len(header) < 30 or header[:4] != b"PK\x03\x04":
                break
            _, _, flags, method, _, _, crc, csize, _, name_len, extra_len = struct.unpack("<IHHHHHIIIHH", header)
            name = f.read(name_len).decode("utf-8")
            extra = f.read(extra_len)
            if csize == 0xFFFFFFFF:  # zip64 sizes live in the extra field
                i = 0
                while i + 4 <= len(extra):
                    hid, hsize = struct.unpack("<HH", extra[i:i + 4])
                    if hid == 1:
                        _, csize = struct.unpack("<QQ", extra[i + 4:i + 20])
                    i += 4 + hsize
            if flags & 0x08:
                raise RuntimeError(f"{src}: entry {name} uses data descriptors; extract it with a zip tool instead")
            data_at = offset + 30 + name_len + extra_len
            if data_at + csize > size:
                lost.append(name)
                break
            f.seek(data_at)
            data = f.read(csize)
            if method == 8:
                data = zlib.decompress(data, -15)
            elif method != 0:
                raise RuntimeError(f"{src}: entry {name} uses unsupported compression {method}")
            if zlib.crc32(data) & 0xFFFFFFFF != crc:
                raise RuntimeError(f"{src}: entry {name} is corrupt (CRC mismatch)")
            target = (out_dir / name).resolve()
            if out_dir.resolve() not in target.parents:
                raise RuntimeError(f"{src}: entry {name} points outside {out_dir}")
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
            first = first or target
            extracted += 1
            offset = data_at + csize
    if first is None:
        raise RuntimeError(f"{src} contains no readable files")
    return first, extracted, lost


# --------------------------------------------------------------------------------------------------------------------
# 3. robot name check
# --------------------------------------------------------------------------------------------------------------------
def robot_names(stage, robot):
    """ROS names one robot uses, as {what: value}."""
    from pxr import Usd

    names = {}

    def node_input(rel, attr):
        prim = stage.GetPrimAtPath(f"{robot}/{rel}")
        value = prim.GetAttribute(attr).Get() if prim else None
        return str(value).lstrip("/") if value else None

    names["cmd_vel"] = node_input("differential_drive/ros2_subscribe_twist", "inputs:topicName")
    names["odom topic"] = node_input("transform_tree_odometry/ros2_publish_odometry", "inputs:topicName")
    names["odom frame"] = node_input("transform_tree_odometry/ros2_publish_odometry", "inputs:odomFrameId")
    names["base frame"] = node_input("transform_tree_odometry/ros2_publish_odometry", "inputs:chassisFrameId")
    names["lift topic"] = node_input("iw_hub_lift/ros2_subscriber", "inputs:topicName")
    for side in ("front", "back"):
        names[f"{side} lidar topic"] = node_input(f"ros_lidars/publish_{side}_2d_lidar_scan", "inputs:topicName")
        names[f"{side} lidar frame"] = node_input(f"ros_lidars/publish_{side}_2d_lidar_scan", "inputs:frameId")
    # TF frames published by the transform-tree nodes: a prim's frame is its isaac:nameOverride, else its name
    for p in Usd.PrimRange(stage.GetPrimAtPath(robot)):
        rel = p.GetRelationship("inputs:targetPrims")
        if p.GetName().startswith("tf_tree") and rel:
            for target in rel.GetTargets() + p.GetRelationship("inputs:parentPrim").GetTargets():
                t = stage.GetPrimAtPath(target)
                override = t.GetAttribute("isaac:nameOverride").Get() if t else None
                names[f"tf {target.name}"] = override or target.name
    return {k: v for k, v in names.items() if v}


def find_robots(stage):
    """Articulation prims that carry the iw_hub differential_drive graph."""
    return sorted(str(p.GetParent().GetPath()) for p in stage.Traverse()
                  if p.GetName() == "differential_drive" and p.GetTypeName() == "OmniGraph" and p.IsActive())


# --------------------------------------------------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scene", help="scene export: .usdz (extracted first) or .usd/.usda/.usdc root layer")
    ap.add_argument("--out", help="wrapper layer to write (default: <scene folder>/<name>.usda)")
    ap.add_argument("--force", action="store_true", help="overwrite an existing wrapper layer")
    ap.add_argument("--extract-again", action="store_true", help="re-extract a .usdz that was extracted before")
    args, _ = ap.parse_known_args()

    src = Path(args.scene).expanduser().resolve()
    if not src.is_file():
        ap.error(f"{src} does not exist")

    if src.suffix.lower() == ".usdz":
        out_dir = src.with_suffix("")
        with open(src, "rb") as f:                       # the usdz's first file is its root layer
            header = f.read(30)
            root = out_dir / f.read(struct.unpack("<H", header[26:28])[0]).decode("utf-8")
        lost = []
        if root.is_file() and not args.extract_again:
            print(f"using the earlier extraction {out_dir}/ (pass --extract-again to redo it)", flush=True)
        else:
            print(f"extracting {src.name} -> {out_dir}/ ...", flush=True)
            root, count, lost = extract_usdz(src, out_dir)
            print(f"  {count} files extracted; root layer {root.name}", flush=True)
        if lost:
            print(f"  WARNING: {src.name} is truncated ({src.stat().st_size / 2**30:.2f} GiB); lost at the cut: "
                  f"{', '.join(lost)} (and anything after it). Only those assets are missing.", flush=True)
        wrapper = Path(args.out) if args.out else out_dir / f"{src.stem}.usda"
    else:
        root = src
        wrapper = Path(args.out) if args.out else src.with_name(f"{src.stem}_ros.usda")
    wrapper = wrapper.expanduser().resolve()
    if wrapper.exists() and not args.force:
        ap.error(f"{wrapper} already exists (pass --force to rewrite it)")

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    try:
        import isaacsim.core.experimental.utils.app as app_utils
        import omni.graph.core as og
        import omni.usd
        import usdrt.Sdf
        from pxr import Sdf, Usd

        for ext in ("isaacsim.ros2.bridge", "isaacsim.sensors.physics.nodes", "isaacsim.core.nodes"):
            app_utils.enable_extension(ext)
        app.update()

        # read the robots with plain USD (no renderer: loading the whole airport in Kit takes many minutes)
        scene_layer = Sdf.Layer.FindOrOpen(str(root))
        if scene_layer is None:
            raise RuntimeError(f"cannot open {root}")
        stage = Usd.Stage.OpenMasked(scene_layer, Usd.StagePopulationMask([ROBOTS_ROOT]))
        robots = find_robots(stage)
        if not robots:
            raise RuntimeError(f"no robot with a differential_drive graph found under {ROBOTS_ROOT}")
        if stage.GetPrimAtPath(GRAPH_PATH):
            raise RuntimeError(f"{GRAPH_PATH} already exists in the scene")

        nodes = [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                 ("ROS2Context", "isaacsim.ros2.bridge.ROS2Context"),
                 ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                 ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock")]
        connect = [("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                   ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                   ("ROS2Context.outputs:context", "PublishClock.inputs:context")]
        values = [("PublishClock.inputs:topicName", "clock")]
        report = []
        for robot in robots:
            names = robot_names(stage, robot)
            ns = (names.get("base frame") or "").split("/")[0] or Path(robot).parent.name
            read, pub = f"ReadJointState_{ns}", f"PublishJointState_{ns}"
            nodes += [(read, "isaacsim.sensors.physics.IsaacReadJointState"),
                      (pub, "isaacsim.ros2.bridge.ROS2PublishJointState")]
            connect += [("OnPlaybackTick.outputs:tick", f"{read}.inputs:execIn"),
                        (f"{read}.outputs:execOut", f"{pub}.inputs:execIn"),
                        ("ROS2Context.outputs:context", f"{pub}.inputs:context")]
            connect += [(f"{read}.outputs:{o}", f"{pub}.inputs:{o}")
                        for o in ("jointNames", "jointPositions", "jointVelocities", "jointEfforts",
                                  "jointDofTypes", "stageMetersPerUnit", "sensorTime")]
            values += [(f"{read}.inputs:prim", [usdrt.Sdf.Path(robot)]),
                       (f"{pub}.inputs:topicName", f"{ns}/joint_states")]
            names["joint_states"] = f"{ns}/joint_states"
            report.append((robot, names))

        # 2. build the graph on an empty stage, save it, and copy it into the wrapper layer
        ctx = omni.usd.get_context()
        ctx.new_stage()
        app.update()
        ctx.get_stage().DefinePrim("/World", "Xform")
        og.Controller.edit({"graph_path": GRAPH_PATH, "evaluator_name": "execution"},
                           {og.Controller.Keys.CREATE_NODES: nodes, og.Controller.Keys.CONNECT: connect,
                            og.Controller.Keys.SET_VALUES: values})
        for _ in range(5):
            app.update()
        scratch = wrapper.with_name(f".{wrapper.stem}_graph.usda")
        result = ctx.save_as_stage(str(scratch))
        if not (result[0] if isinstance(result, tuple) else result):
            raise RuntimeError(f"saving the graph failed: {result}")
        graph_layer = Sdf.Layer.FindOrOpen(str(scratch))

        layer = Sdf.Layer.CreateAnonymous(".usda")
        layer.subLayerPaths.append(os.path.relpath(root, wrapper.parent))
        for key in ("defaultPrim", "upAxis", "metersPerUnit", "timeCodesPerSecond", "startTimeCode", "endTimeCode"):
            if scene_layer.pseudoRoot.HasInfo(key):
                layer.pseudoRoot.SetInfo(key, scene_layer.pseudoRoot.GetInfo(key))
        data = dict(scene_layer.customLayerData)
        data.pop("omni_layer", None)       # the export's authoring layer: edits must go to this wrapper
        layer.customLayerData = data
        layer.comment = ("ROS 2 wrapper made by tools/make_scene_ros_ready.py: the scene is the sub-layer below; "
                         f"{GRAPH_PATH} publishes /clock and /iw_hub_N/joint_states")
        Sdf.CreatePrimInLayer(layer, "/World").specifier = Sdf.SpecifierOver
        if not Sdf.CopySpec(graph_layer, GRAPH_PATH, layer, GRAPH_PATH):
            raise RuntimeError("copying the graph into the wrapper failed")
        layer.Export(str(wrapper))
        scratch.unlink(missing_ok=True)

        # 3. report and check for names two robots share
        print(f"\nwrote {wrapper}\n  {GRAPH_PATH}: /clock + joint_states for {len(robots)} robots\n", flush=True)
        seen, clashes = {}, []
        for robot, names in report:
            print(f"  {robot}", flush=True)
            for what in ("cmd_vel", "odom topic", "front lidar topic", "back lidar topic", "lift topic",
                         "joint_states", "odom frame", "base frame"):
                print(f"      {what:18} {names.get(what, '-')}", flush=True)
            for what, value in names.items():
                if value in seen and seen[value][0] != robot:
                    clashes.append(f"{value!r}: {seen[value][0]} ({seen[value][1]}) and {robot} ({what})")
                seen.setdefault(value, (robot, what))
        if clashes:
            print("\nWARNING: names shared by two robots (rename them per robot):\n  " + "\n  ".join(clashes),
                  flush=True)
        else:
            print(f"\nall {len(robots)} robots use their own topics and TF frames", flush=True)
    finally:
        app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
