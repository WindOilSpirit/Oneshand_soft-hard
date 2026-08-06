#!/usr/bin/env python3
"""Render sparse corrected theta2 30 deg frames from the validated simulation trajectory."""

from __future__ import annotations

import csv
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
DEFAULT_TRAJECTORY_CSV = PROJECT / "results/bending_with_silicone_real_torque_v1/completed_theta2_30deg_kinematic_boundary_part3_part2/joint_torque_measured.csv"
DEFAULT_OUT_DIR = PROJECT / "renders/corrected_visual_theta2_30deg_sparse/frames"

ROOT = "/World/soft_hard_geometry"
PART_PATHS = {
    "base": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part51_f9",
    "part4": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part41_f9",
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


def env_path(name: str, default: Path) -> Path:
    raw = os.environ.get(name)
    if not raw:
        return default
    path = Path(raw)
    return path if path.is_absolute() else PROJECT / path


def load_theta2_samples(trajectory_csv: Path, frame_count: int):
    rows = [r for r in csv.DictReader(trajectory_csv.open()) if r["joint_name"] == "theta2_part2_to_part3"]
    indices = np.linspace(0, len(rows) - 1, frame_count).round().astype(int).tolist()
    samples = []
    for idx in indices:
        row = rows[idx]
        samples.append(
            {
                "source_index": idx,
                "time_s": float(row["time_s"]),
                "actual_theta2_deg": math.degrees(float(row["actual_position_rad"])),
                "commanded_theta2_deg": math.degrees(float(row["commanded_position_rad"])),
            }
        )
    return samples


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


def main():
    frame_count = int(os.environ.get("CORRECTED_THETA2_RENDER_FRAMES", "8"))
    trajectory_csv = env_path("CORRECTED_THETA2_TRAJECTORY_CSV", DEFAULT_TRAJECTORY_CSV)
    out_dir = env_path("CORRECTED_THETA2_OUT_DIR", DEFAULT_OUT_DIR)
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        import omni.replicator.core as rep
        import omni.usd
        from pxr import UsdGeom

        if out_dir.exists():
            shutil.rmtree(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)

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

        eye, target = compute_camera(stage)
        cam_path = add_camera(stage, "CorrectedTheta2Camera", eye, target)
        render_product = rep.create.render_product(cam_path, (1600, 1200))
        writer = rep.WriterRegistry.get("BasicWriter")
        writer.initialize(output_dir=str(out_dir), rgb=True)
        writer.attach([render_product])

        metadata = {
            "source_trajectory": str(trajectory_csv),
            "render_mode": "single_visual_hardware_plus_single_silicone_mesh_kinematically_skinned_from_validated_theta2_trajectory",
            "frame_count": frame_count,
            "theta2_pivot_world_stage_units": [float(x) for x in pivot_theta2],
            "frames": [],
        }
        for sample in load_theta2_samples(trajectory_csv, frame_count):
            r2 = rotation_z_about(pivot_theta2, sample["actual_theta2_deg"])
            set_part_world_matrices(stage, initial_world, parent_world_inv, r2)
            set_silicone_points(stage, initial_mesh_points, mesh_world, mesh_world_inv, pivot_theta2, sample["actual_theta2_deg"])
            app.update()
            rep.orchestrator.step()
            metadata["frames"].append(sample)

        writer.detach()
        (out_dir / "corrected_render_metadata.json").write_text(__import__("json").dumps(metadata, indent=2))
        print(out_dir)
        print(__import__("json").dumps(metadata, indent=2))
    finally:
        app.close()


if __name__ == "__main__":
    main()
