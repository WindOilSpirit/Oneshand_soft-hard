#!/usr/bin/env python3
"""Render 1/10 sampled initial-hold frames using the corrected visual finger setup."""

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
OUT_DIR = PROJECT / "results/validated/single_finger_bend_torque_with_silicone/render_initial_hold_corrected_visual_1_of_10_frames"
RAW_FRAME_DIR = OUT_DIR / "frames"
SAMPLED_FRAME_DIR = OUT_DIR / "sampled_frames"
WARMUP_FRAME_DIR = OUT_DIR / "_warmup_frames"

ROOT = "/World/soft_hard_geometry"
PART_PATHS = {
    "base": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part51_f9",
    "part4": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part41_f9",
    "part3": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part31_f9",
    "part2": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part21_f9",
    "part1": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part1_A1_eC",
}
SILICONE_MESH = f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__silicone_sheath1_aO/Mesh"

DT = 0.002
HOLD_S = 3.5
STRIDE = 10
TARGET_THETA2_DEG = 0.0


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
    matrix[:3, :3] = np.array(
        [
            [c, -s, 0.0],
            [s, c, 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    t1 = np.eye(4)
    t1[:3, 3] = -point
    t2 = np.eye(4)
    t2[:3, 3] = point
    return t2 @ matrix @ t1


def transform_points(matrix: np.ndarray, points: np.ndarray) -> np.ndarray:
    hom = np.concatenate([points, np.ones((points.shape[0], 1), dtype=np.float64)], axis=1)
    return (hom @ matrix.T)[:, :3]


def add_camera(stage, name, eye, target):
    from pxr import Gf, UsdGeom

    cam = UsdGeom.Camera.Define(stage, f"/World/{name}")
    direction = Gf.Vec3d(target) - Gf.Vec3d(eye)
    up = Gf.Vec3d(0, 1, 0)
    if abs(direction.GetNormalized().GetDot(up)) > 0.98:
        up = Gf.Vec3d(0, 0, 1)
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(eye), Gf.Vec3d(target), up)
    cam.AddTransformOp().Set(view.GetInverse())
    cam.GetFocalLengthAttr().Set(38.0)
    cam.GetClippingRangeAttr().Set((0.001, 1000000.0))
    return cam.GetPath().pathString


def compute_centers(stage):
    from pxr import Usd, UsdGeom

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    centers = {}
    for name, path in PART_PATHS.items():
        rng = cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
        centers[name] = np.array((rng.GetMin() + rng.GetMax()) * 0.5, dtype=float)
    return centers


def compute_camera(stage):
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(ROOT)).ComputeAlignedRange()
    center = (rng.GetMin() + rng.GetMax()) * 0.5
    size = rng.GetMax() - rng.GetMin()
    radius = max(float(size[0]), float(size[1]), float(size[2]), 1.0) * 1.25
    eye = center + Gf.Vec3d(radius * 2.1, radius * 1.65, radius * 1.25)
    return eye, center


def set_part_world_matrices(stage, initial_world, parent_world_inv, r2):
    from pxr import UsdGeom

    transforms = {
        "part3": np.eye(4),
        "part2": r2,
        "part1": r2,
    }
    for name in ("part3", "part2", "part1"):
        prim = stage.GetPrimAtPath(PART_PATHS[name])
        xform = UsdGeom.Xformable(prim)
        xform.ClearXformOpOrder()
        op = xform.AddTransformOp()
        local = parent_world_inv[name] @ transforms[name] @ initial_world[name]
        op.Set(col_np_to_gf(local))


def set_silicone_points(stage, initial_mesh_points, mesh_world, mesh_world_inv, pivot, angle_deg):
    from pxr import Gf, UsdGeom, Vt

    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(SILICONE_MESH))
    r2 = rotation_z_about(pivot, angle_deg)
    world_points = transform_points(mesh_world, initial_mesh_points)
    y = world_points[:, 1]
    blend = np.clip((y - (pivot[1] - 5.0)) / 10.0, 0.0, 1.0)
    rotated = transform_points(r2, world_points)
    corrected_world = world_points * (1.0 - blend[:, None]) + rotated * blend[:, None]
    corrected_local = transform_points(mesh_world_inv, corrected_world)
    mesh.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in corrected_local]))


def export_sampled_frames(raw_frames: list[Path], expected_count: int) -> list[dict[str, str | int]]:
    if SAMPLED_FRAME_DIR.exists():
        shutil.rmtree(SAMPLED_FRAME_DIR)
    SAMPLED_FRAME_DIR.mkdir(parents=True, exist_ok=True)

    selected = raw_frames[-expected_count:] if len(raw_frames) >= expected_count else raw_frames
    manifest = []
    for i, src in enumerate(selected):
        dst = SAMPLED_FRAME_DIR / f"frame_{i:04d}.png"
        shutil.copy2(src, dst)
        manifest.append({"sample_index": i, "filename": dst.name, "source_raw_filename": src.name})
    return manifest


def main() -> None:
    if RAW_FRAME_DIR.exists():
        shutil.rmtree(RAW_FRAME_DIR)
    RAW_FRAME_DIR.mkdir(parents=True, exist_ok=True)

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

        centers = compute_centers(stage)
        pivot_theta2 = (centers["part3"] + centers["part2"]) * 0.5

        xcache = UsdGeom.XformCache()
        initial_world = {}
        parent_world_inv = {}
        for name in ("part3", "part2", "part1"):
            prim = stage.GetPrimAtPath(PART_PATHS[name])
            initial_world[name] = gf_to_col_np(xcache.GetLocalToWorldTransform(prim))
            parent_world_inv[name] = np.linalg.inv(gf_to_col_np(xcache.GetLocalToWorldTransform(prim.GetParent())))

        silicone_prim = stage.GetPrimAtPath(SILICONE_MESH)
        silicone_mesh = UsdGeom.Mesh(silicone_prim)
        initial_mesh_points = np.array([[float(p[0]), float(p[1]), float(p[2])] for p in silicone_mesh.GetPointsAttr().Get()], dtype=float)
        mesh_world = gf_to_col_np(xcache.GetLocalToWorldTransform(silicone_prim))
        mesh_world_inv = np.linalg.inv(mesh_world)

        r2 = rotation_z_about(pivot_theta2, TARGET_THETA2_DEG)
        set_part_world_matrices(stage, initial_world, parent_world_inv, r2)
        set_silicone_points(stage, initial_mesh_points, mesh_world, mesh_world_inv, pivot_theta2, TARGET_THETA2_DEG)

        eye, target = compute_camera(stage)
        cam_path = add_camera(stage, "CorrectedInitialHoldCamera", eye, target)
        render_product = rep.create.render_product(cam_path, (1600, 1200))
        warmup_writer = rep.WriterRegistry.get("BasicWriter")
        if WARMUP_FRAME_DIR.exists():
            shutil.rmtree(WARMUP_FRAME_DIR)
        WARMUP_FRAME_DIR.mkdir(parents=True, exist_ok=True)
        warmup_writer.initialize(output_dir=str(WARMUP_FRAME_DIR), rgb=True)
        warmup_writer.attach([render_product])
        for _ in range(4):
            app.update()
            rep.orchestrator.step()
        if hasattr(rep.orchestrator, "wait_until_complete"):
            rep.orchestrator.wait_until_complete()
        warmup_writer.detach()
        if hasattr(rep.orchestrator, "wait_until_complete"):
            rep.orchestrator.wait_until_complete()
        for _ in range(10):
            app.update()
        shutil.rmtree(WARMUP_FRAME_DIR)

        writer = rep.WriterRegistry.get("BasicWriter")
        writer.initialize(output_dir=str(RAW_FRAME_DIR), rgb=True)
        writer.attach([render_product])

        total_steps = int(round(HOLD_S / DT))
        captured = []
        for local_step in range(total_steps + 1):
            if local_step % STRIDE == 0:
                app.update()
                rep.orchestrator.step()
                captured.append(
                    {
                        "sample_index": len(captured),
                        "local_physics_step_equivalent": local_step,
                        "time_s": local_step * DT,
                        "target_theta2_deg": TARGET_THETA2_DEG,
                        "actual_theta2_deg": TARGET_THETA2_DEG,
                    }
                )

        if hasattr(rep.orchestrator, "wait_until_complete"):
            rep.orchestrator.wait_until_complete()
        for _ in range(30):
            app.update()
        writer.detach()
        if hasattr(rep.orchestrator, "wait_until_complete"):
            rep.orchestrator.wait_until_complete()
        for _ in range(30):
            app.update()
        raw_frames = sorted(RAW_FRAME_DIR.glob("rgb_*.png"))
        sampled_manifest = export_sampled_frames(raw_frames, len(captured))
        metadata = {
            "source_usd": str(USD_PATH),
            "reference_render": str(PROJECT / "renders/contact_mode_sweep_theta2_30deg/contact_only_part1/frames/rgb_0000.png"),
            "reference_settings_source_script": str(PROJECT / "scripts/experiments/render_theta2_30deg_corrected_sparse_frames.py"),
            "render_mode": "corrected_visual_initial_hold_no_theta2_rotation",
            "raw_frame_dir": str(RAW_FRAME_DIR),
            "sampled_frame_dir": str(SAMPLED_FRAME_DIR),
            "sample_stride_physics_steps": STRIDE,
            "physics_dt_s_equivalent": DT,
            "hold_time_s": HOLD_S,
            "target_theta2_deg": TARGET_THETA2_DEG,
            "expected_frame_count": len(captured),
            "raw_written_png_count": len(raw_frames),
            "sampled_written_frame_count": len(sampled_manifest),
            "camera_path": cam_path,
            "resolution": [1600, 1200],
            "theta2_pivot_world_stage_units": [float(x) for x in pivot_theta2],
            "sampled_frames": sampled_manifest,
            "frames": captured,
        }
        (OUT_DIR / "render_metadata.json").write_text(json.dumps(metadata, indent=2))
        print(json.dumps(metadata, indent=2))
    finally:
        app.close()


if __name__ == "__main__":
    main()
