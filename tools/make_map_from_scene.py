#!/usr/bin/env python3
"""Build the Nav2 occupancy map of the airport straight from the Isaac Sim scene geometry, in world coordinates.

  ~/isaacsim/python.sh tools/make_map_from_scene.py                                   # scene/airport_scene_v5.usd
  ~/isaacsim/python.sh tools/make_map_from_scene.py --scene scene/x.usd --out src/amr_navigation/maps/x

Every face of the static scene that crosses the robots' height band (--z-min..--z-max: the 2D LiDARs at 0.163 m,
the chassis and the lift) is drawn as occupied; everything else inside --bounds is free. --z-min sits just above
the LiDARs and the terminal's raised floors (forecourt slab 0.15 m, hall floor 0.16 m): the LiDARs look over those
edges and the terminal has no colliders, so robots drive across them (the hatch and the loading lane's dock box lie on
the forecourt slab). The map frame is the Isaac Sim world frame, so no alignment is needed (unlike a SLAM map, see
prepare_map.py). Left out: the AMRs themselves, lane paint and ground markings, the ground plane, and, unless
--with-avatars, the passengers and staff (/World/Avatars), which the bridge can leave out (--no-avatars) and which
move in later scenarios. Writes <out>.pgm and <out>.yaml (trinary, Nav2 map_server format).

It only reads the stage. When pxr, numpy and PIL can be imported it uses them directly; otherwise it starts a headless
SimulationApp for them (python.sh, as above). To run it beside another Isaac Sim, with Isaac Sim's own USD libraries:

  L=~/isaacsim/extscache/omni.usd.libs-*; P=~/isaacsim/extscache/omni.kit.pip_archive-*/pip_prebundle
  LD_LIBRARY_PATH=$(echo $L)/bin PYTHONPATH=$(echo $L):$(echo $P) ~/isaacsim/kit/python/bin/python3 \
    tools/make_map_from_scene.py
"""
import argparse
import os
import sys
from pathlib import Path

WORKSPACE_ROOT = Path(__file__).resolve().parents[1]
SKIP = ("/World/AMRs", "/World/AMR_Lanes", "/World/ApronMarkings", "/World/GroundPlane", "/World/ROS2_Bridge",
        "/World/PhysicsScene")


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scene", default=str(WORKSPACE_ROOT / "scene" / "airport_scene_v5.usd"))
    ap.add_argument("--out", default=str(WORKSPACE_ROOT / "src" / "amr_navigation" / "maps" / "airport_v5"),
                    help="output path without extension (default: src/amr_navigation/maps/airport_v5)")
    ap.add_argument("--resolution", type=float, default=0.1, help="metres per cell (default 0.1)")
    ap.add_argument("--bounds", type=float, nargs=4, metavar=("XMIN", "YMIN", "XMAX", "YMAX"),
                    default=[-95.0, -35.0, 112.0, 102.0],
                    help="world rectangle of the map (default: the painted lanes, stands and the east depot)")
    ap.add_argument("--z-min", type=float, default=0.17,
                    help="faces must reach above this height to count (m; default 0.17, above the LiDARs at 0.163 m "
                         "and the 0.15 m forecourt slab)")
    ap.add_argument("--z-max", type=float, default=1.2, help="highest obstacle height that matters (m)")
    ap.add_argument("--with-avatars", action="store_true", help="draw /World/Avatars as obstacles too")
    return ap.parse_args()


def rasterize(stage, args, np):
    """Occupancy grid (rows = y from ymin, cols = x from xmin), True = occupied."""
    from pxr import Usd, UsdGeom

    xmin, ymin, xmax, ymax = args.bounds
    res = args.resolution
    w, h = int(round((xmax - xmin) / res)), int(round((ymax - ymin) / res))
    grid = np.zeros((h, w), dtype=bool)
    step = res / 2.0                              # sample edges at half a cell so lines stay unbroken
    skip = SKIP + (() if args.with_avatars else ("/World/Avatars",))
    bbox = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)

    def mark(xy):
        c = np.floor((xy[:, 0] - xmin) / res).astype(int)
        r = np.floor((xy[:, 1] - ymin) / res).astype(int)
        ok = (c >= 0) & (c < w) & (r >= 0) & (r < h)
        grid[r[ok], c[ok]] = True

    def edges(a, b):
        """Points every `step` along the segments a[i] -> b[i] (N x 2 each)."""
        n = np.maximum(1, np.ceil(np.hypot(*(b - a).T) / step).astype(int))
        t = np.concatenate([np.linspace(0.0, 1.0, k + 1) for k in n])
        rep = np.repeat(np.arange(len(a)), n + 1)
        return a[rep] + (b[rep] - a[rep]) * t[:, None]

    meshes = boxes = 0
    it = iter(Usd.PrimRange(stage.GetPseudoRoot()))
    for prim in it:
        path = str(prim.GetPath())
        if path.startswith(skip) or not prim.IsActive():
            it.PruneChildren()
            continue
        if not prim.IsA(UsdGeom.Gprim) or UsdGeom.Imageable(prim).ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        if prim.IsA(UsdGeom.Mesh):
            mesh = UsdGeom.Mesh(prim)
            pts, counts = mesh.GetPointsAttr().Get(), mesh.GetFaceVertexCountsAttr().Get()
            if not pts or not counts:
                continue
            m = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0))
            P = (np.c_[np.array(pts, dtype=float), np.ones(len(pts))] @ m)[:, :3]
            if P[:, 2].min() > args.z_max or P[:, 2].max() < args.z_min:
                continue
            idx = np.array(mesh.GetFaceVertexIndicesAttr().Get())
            counts = np.array(counts)
            starts = np.r_[0, np.cumsum(counts)[:-1]]
            # faces crossing the height band
            zs = P[idx, 2]
            fmin = np.minimum.reduceat(zs, starts)
            fmax = np.maximum.reduceat(zs, starts)
            keep = (fmin < args.z_max) & (fmax > args.z_min)
            if not keep.any():
                continue
            a_list, b_list = [], []
            for s0, c in zip(starts[keep], counts[keep]):
                f = idx[s0:s0 + c]
                a_list.append(P[f, :2])
                b_list.append(P[np.roll(f, -1), :2])
            mark(edges(np.concatenate(a_list), np.concatenate(b_list)))
            meshes += 1
        else:                                     # cubes, cylinders...: their world bounding box
            rng = bbox.ComputeWorldBound(prim).ComputeAlignedRange()
            if rng.IsEmpty():
                continue
            lo, hi = rng.GetMin(), rng.GetMax()
            if hi[2] < args.z_min or lo[2] > args.z_max:
                continue
            c0, c1 = int(np.floor((lo[0] - xmin) / res)), int(np.floor((hi[0] - xmin) / res))
            r0, r1 = int(np.floor((lo[1] - ymin) / res)), int(np.floor((hi[1] - ymin) / res))
            grid[max(r0, 0):max(min(r1, h - 1) + 1, 0), max(c0, 0):max(min(c1, w - 1) + 1, 0)] = True
            boxes += 1
    return grid, meshes, boxes


def main():
    args = parse_args()
    scene = Path(args.scene).expanduser().resolve()
    if not scene.is_file():
        sys.exit(f"scene does not exist: {scene}")

    try:
        import numpy  # noqa: F401
        import PIL  # noqa: F401
        from pxr import Usd  # noqa: F401
        app = None                                # plain USD is enough: the stage is read, not rendered
    except ImportError:
        from isaacsim import SimulationApp

        app = SimulationApp({"headless": True})   # provides pxr, numpy and PIL
    try:
        import numpy as np
        from PIL import Image
        from pxr import Usd

        stage = Usd.Stage.Open(str(scene))
        if stage is None:
            sys.exit(f"cannot open {scene}")
        grid, meshes, boxes = rasterize(stage, args, np)
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        # map_server image: row 0 is the top (max y); 0 = occupied, 254 = free
        img = np.where(grid[::-1], 0, 254).astype(np.uint8)
        Image.fromarray(img, mode="L").save(out.with_suffix(".pgm"))
        xmin, ymin = args.bounds[0], args.bounds[1]
        with open(out.with_suffix(".yaml"), "w", encoding="utf-8") as f:
            f.write(f"# Generated by tools/make_map_from_scene.py from {os.path.relpath(scene, WORKSPACE_ROOT)}: "
                    f"geometry at z {args.z_min}..{args.z_max} m\n"
                    f"# {'with' if args.with_avatars else 'without'} /World/Avatars; map frame = Isaac Sim world\n"
                    f"image: {out.with_suffix('.pgm').name}\nmode: trinary\nresolution: {args.resolution}\n"
                    f"origin: [{xmin}, {ymin}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
        print(f"{out.with_suffix('.yaml')}: {grid.shape[1]} x {grid.shape[0]} cells at {args.resolution} m, "
              f"{grid.mean() * 100:.1f} % occupied ({meshes} meshes, {boxes} boxes)", flush=True)
    finally:
        if app is not None:
            app.close()


if __name__ == "__main__":
    main()
