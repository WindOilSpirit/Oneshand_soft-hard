#!/usr/bin/env python3
"""Render theta2 gate frames for the corrected single-finger silicone bend."""

from __future__ import annotations

import json
import math
import os
import shutil
from pathlib import Path

import numpy as np

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
USD_PATH = PROJECT / "assets/hybrid_finger/usd/soft_hard_visual.usd"
OUT_DIR = PROJECT / "results/validated/single_finger_bend_torque_with_silicone/render_gate_corrected_visual"
FRAME_DIR = OUT_DIR / "frames"
ROOT = "/World/soft_hard_geometry"
PART_PATHS = {
    "part3": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part31_f9",
    "part2": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part21_f9",
    "part1": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part1_A1_eC",
}
SILICONE_MESH = f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__silicone_sheath1_aO/Mesh"


def gf_to_col_np(matrix):
    return np.array([[matrix[i][j] for j in range(4)] for i in range(4)], dtype=float).T


def col_np_to_gf(matrix):
    from pxr import Gf

    row_major = matrix.T
    out = Gf.Matrix4d(1.0)
    for i in range(4):
        for j in range(4):
            out[i, j] = float(row_major[i, j])
    return out


def rotation_z_about(point, degrees):
    radians = math.radians(degrees)
    c, s = math.cos(radians), math.sin(radians)
    matrix = np.eye(4)
    matrix[:3, :3] = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    t1 = np.eye(4)
    t1[:3, 3] = -point
    t2 = np.eye(4)
    t2[:3, 3] = point
    return t2 @ matrix @ t1


def transform_points(matrix: np.ndarray, points: np.ndarray) -> np.ndarray:
    hom = np.concatenate([points, np.ones((points.shape[0], 1), dtype=np.float64)], axis=1)
    return (hom @ matrix.T)[:, :3]


def add_camera(stage, eye, target):
    from pxr import Gf, UsdGeom

    cam = UsdGeom.Camera.Define(stage, "/World/SiliconeGateCamera")
    direction = Gf.Vec3d(target) - Gf.Vec3d(eye)
    up = Gf.Vec3d(0, 1, 0)
    if abs(direction.GetNormalized().GetDot(up)) > 0.98:
        up = Gf.Vec3d(0, 0, 1)
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(eye), Gf.Vec3d(target), up)
    cam.AddTransformOp().Set(view.GetInverse())
    cam.GetFocalLengthAttr().Set(38.0)
    cam.GetClippingRangeAttr().Set((0.001, 1000000.0))
    return cam.GetPath().pathString


def compute_center(stage, path):
    from pxr import Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
    return np.array((rng.GetMin() + rng.GetMax()) * 0.5, dtype=float)


def compute_camera(stage):
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(ROOT)).ComputeAlignedRange()
    center = (rng.GetMin() + rng.GetMax()) * 0.5
    size = rng.GetMax() - rng.GetMin()
    radius = max(float(size[0]), float(size[1]), float(size[2]), 1.0) * 1.25
    eye = center + Gf.Vec3d(radius * 2.1, radius * 1.65, radius * 1.25)
    return eye, center


def set_pose(stage, initial_world, parent_world_inv, silicone_points, silicone_world, silicone_world_inv, pivot, theta2_deg):
    from pxr import Gf, UsdGeom, Vt

    r2 = rotation_z_about(pivot, theta2_deg)
    for name in ("part3", "part2", "part1"):
        xform = UsdGeom.Xformable(stage.GetPrimAtPath(PART_PATHS[name]))
        xform.ClearXformOpOrder()
        op = xform.AddTransformOp()
        local = parent_world_inv[name] @ (r2 if name in ("part2", "part1") else np.eye(4)) @ initial_world[name]
        op.Set(col_np_to_gf(local))

    world_points = transform_points(silicone_world, silicone_points)
    y = world_points[:, 1]
    blend = np.clip((y - (pivot[1] - 5.0)) / 10.0, 0.0, 1.0)
    rotated = transform_points(r2, world_points)
    corrected_world = world_points * (1.0 - blend[:, None]) + rotated * blend[:, None]
    corrected_local = transform_points(silicone_world_inv, corrected_world)
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(SILICONE_MESH))
    mesh.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in corrected_local]))


def main() -> None:
    if FRAME_DIR.exists():
        shutil.rmtree(FRAME_DIR)
    FRAME_DIR.mkdir(parents=True, exist_ok=True)
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        import omni.replicator.core as rep
        import omni.usd
        from pxr import UsdGeom

        ctx = omni.usd.get_context()
        ctx.open_stage(str(USD_PATH))
        for _ in range(30):
            app.update()
        stage = ctx.get_stage()
        xcache = UsdGeom.XformCache()
        initial_world = {}
        parent_world_inv = {}
        for name in PART_PATHS:
            prim = stage.GetPrimAtPath(PART_PATHS[name])
            initial_world[name] = gf_to_col_np(xcache.GetLocalToWorldTransform(prim))
            parent_world_inv[name] = np.linalg.inv(gf_to_col_np(xcache.GetLocalToWorldTransform(prim.GetParent())))
        p2 = compute_center(stage, PART_PATHS["part2"])
        p3 = compute_center(stage, PART_PATHS["part3"])
        pivot = (p2 + p3) * 0.5
        silicone_prim = stage.GetPrimAtPath(SILICONE_MESH)
        silicone_mesh = UsdGeom.Mesh(silicone_prim)
        silicone_points = np.array([[float(p[0]), float(p[1]), float(p[2])] for p in silicone_mesh.GetPointsAttr().Get()], dtype=float)
        silicone_world = gf_to_col_np(xcache.GetLocalToWorldTransform(silicone_prim))
        silicone_world_inv = np.linalg.inv(silicone_world)

        cam_path = add_camera(stage, *compute_camera(stage))
        render_product = rep.create.render_product(cam_path, (1600, 1200))
        writer = rep.WriterRegistry.get("BasicWriter")
        writer.initialize(output_dir=str(FRAME_DIR), rgb=True)
        writer.attach([render_product])
        frames = []
        for theta in (0.0, -30.0):
            set_pose(stage, initial_world, parent_world_inv, silicone_points, silicone_world, silicone_world_inv, pivot, theta)
            for _ in range(4):
                app.update()
            rep.orchestrator.step()
            frames.append({"theta2_deg": theta})
        if hasattr(rep.orchestrator, "wait_until_complete"):
            rep.orchestrator.wait_until_complete()
        writer.detach()
        raw = sorted(FRAME_DIR.glob("rgb_*.png"))
        initial = OUT_DIR / "theta2_000_initial.png"
        final = OUT_DIR / "theta2_minus30_final.png"
        shutil.copy2(raw[0], initial)
        shutil.copy2(raw[-1], final)
        metadata = {
            "source_usd": str(USD_PATH),
            "render_mode": "gate_corrected_visual_single_hardware_single_silicone",
            "camera_path": cam_path,
            "initial_frame": str(initial),
            "final_frame": str(final),
            "raw_frame_dir": str(FRAME_DIR),
            "frames": frames,
        }
        (OUT_DIR / "render_gate_metadata.json").write_text(json.dumps(metadata, indent=2))
        print(json.dumps(metadata, indent=2))
    finally:
        app.close()


if __name__ == "__main__":
    main()
