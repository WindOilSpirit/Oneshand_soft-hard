#!/usr/bin/env python3
"""Render three static joint poses without physics simulation.

The USD/world +Z sign was opposite to the requested positive joint direction,
so the rendered positive direction is implemented as -20 degrees around +Z.
"""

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
OUT = PROJECT / "results/static_joint_plus20_render"
FRAME_DIR = OUT / "_raw_frames"
ROOT = "/World/soft_hard_geometry"

PART_PATHS = {
    "base": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part51_f9",
    "part4": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part41_f9",
    "part3": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part31_f9",
    "part2": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part21_f9",
    "part1": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part1_A1_eC",
}

SILICONE_PATH = f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__silicone_sheath1_aO"

SCENARIOS = [
    {
        "name": "theta1_part3_to_part4_plus20_corrected_direction",
        "joint": "theta1_part3_to_part4",
        "angle_deg": -20.0,
        "requested_joint_angle_deg": 20.0,
        "downstream_parts": ("part3", "part2", "part1"),
        "pivot_parts": ("part4", "part3"),
        "output": OUT / "theta1_part3_to_part4_plus20_corrected_direction.png",
    },
    {
        "name": "theta2_part2_to_part3_plus20_corrected_direction",
        "joint": "theta2_part2_to_part3",
        "angle_deg": -20.0,
        "requested_joint_angle_deg": 20.0,
        "downstream_parts": ("part2", "part1"),
        "pivot_parts": ("part3", "part2"),
        "output": OUT / "theta2_part2_to_part3_plus20_corrected_direction.png",
    },
    {
        "name": "theta3_part1_to_part2_plus20_corrected_direction",
        "joint": "theta3_part1_to_part2",
        "angle_deg": -20.0,
        "requested_joint_angle_deg": 20.0,
        "downstream_parts": ("part1",),
        "pivot_parts": ("part2", "part1"),
        "output": OUT / "theta3_part1_to_part2_plus20_corrected_direction.png",
    },
]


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


def rotation_z_about(point: np.ndarray, degrees: float) -> np.ndarray:
    radians = math.radians(degrees)
    c, s = math.cos(radians), math.sin(radians)
    rot = np.eye(4)
    rot[:3, :3] = np.array(
        [
            [c, -s, 0.0],
            [s, c, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
    t1 = np.eye(4)
    t1[:3, 3] = -point
    t2 = np.eye(4)
    t2[:3, 3] = point
    return t2 @ rot @ t1


def add_camera(stage):
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(ROOT)).ComputeAlignedRange()
    center = (rng.GetMin() + rng.GetMax()) * 0.5
    size = rng.GetMax() - rng.GetMin()
    radius = max(float(size[0]), float(size[1]), float(size[2]), 1.0) * 1.35
    eye = center + Gf.Vec3d(radius * 2.1, radius * 1.65, radius * 1.25)
    direction = Gf.Vec3d(center) - Gf.Vec3d(eye)
    up = Gf.Vec3d(0, 1, 0)
    if abs(direction.GetNormalized().GetDot(up)) > 0.98:
        up = Gf.Vec3d(0, 0, 1)
    cam = UsdGeom.Camera.Define(stage, "/World/StaticJointPlus20Camera")
    cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(eye), Gf.Vec3d(center), up).GetInverse())
    cam.GetFocalLengthAttr().Set(38.0)
    cam.GetClippingRangeAttr().Set((0.001, 1000000.0))
    return cam.GetPath().pathString


def hide_unneeded_prims(stage) -> list[str]:
    from pxr import UsdGeom

    hidden = []
    for path in (
        SILICONE_PATH,
        "/World/FixedPingPongBall",
        "/World/Materials/FixedPingPongBallOrange",
    ):
        prim = stage.GetPrimAtPath(path)
        if prim:
            imageable = UsdGeom.Imageable(prim)
            if imageable:
                imageable.MakeInvisible()
            hidden.append(path)
    return hidden


def compute_centers(stage) -> dict[str, np.ndarray]:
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


def capture_initial_transforms(stage):
    from pxr import UsdGeom

    xcache = UsdGeom.XformCache()
    initial_world = {}
    initial_local = {}
    parent_world_inv = {}
    for name, path in PART_PATHS.items():
        prim = stage.GetPrimAtPath(path)
        initial_world[name] = gf_to_col_np(xcache.GetLocalToWorldTransform(prim))
        initial_local[name] = gf_to_col_np(UsdGeom.Xformable(prim).GetLocalTransformation())
        parent_world_inv[name] = np.linalg.inv(gf_to_col_np(xcache.GetLocalToWorldTransform(prim.GetParent())))
    return initial_world, initial_local, parent_world_inv


def restore_transforms(stage, initial_local):
    from pxr import UsdGeom

    for name, matrix in initial_local.items():
        xform = UsdGeom.Xformable(stage.GetPrimAtPath(PART_PATHS[name]))
        xform.ClearXformOpOrder()
        xform.AddTransformOp().Set(col_np_to_gf(matrix))


def apply_scenario(stage, scenario, centers, initial_world, parent_world_inv):
    from pxr import UsdGeom

    a, b = scenario["pivot_parts"]
    pivot = (centers[a] + centers[b]) * 0.5
    transform = rotation_z_about(pivot, scenario["angle_deg"])
    for name in scenario["downstream_parts"]:
        xform = UsdGeom.Xformable(stage.GetPrimAtPath(PART_PATHS[name]))
        xform.ClearXformOpOrder()
        local = parent_world_inv[name] @ transform @ initial_world[name]
        xform.AddTransformOp().Set(col_np_to_gf(local))
    return pivot


def render_current(rep, render_product, output_path: Path):
    raw_dir = FRAME_DIR / output_path.stem
    if raw_dir.exists():
        shutil.rmtree(raw_dir)
    raw_dir.mkdir(parents=True, exist_ok=True)
    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(output_dir=str(raw_dir), rgb=True)
    writer.attach([render_product])
    rep.orchestrator.step()
    if hasattr(rep.orchestrator, "wait_until_complete"):
        rep.orchestrator.wait_until_complete()
    writer.detach()
    frames = sorted(raw_dir.glob("rgb_*.png"))
    if not frames:
        raise RuntimeError(f"No rendered frame written for {output_path}")
    shutil.copy2(frames[-1], output_path)


def main() -> None:
    if OUT.exists():
        for item in OUT.iterdir():
            if item.is_file() and item.suffix in {".png", ".json"}:
                item.unlink()
            elif item.is_dir() and item.name.startswith("_raw"):
                shutil.rmtree(item)
    OUT.mkdir(parents=True, exist_ok=True)
    FRAME_DIR.mkdir(parents=True, exist_ok=True)

    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        import omni.replicator.core as rep
        import omni.usd

        ctx = omni.usd.get_context()
        ctx.open_stage(str(USD_PATH))
        for _ in range(30):
            app.update()
        stage = ctx.get_stage()

        hidden = hide_unneeded_prims(stage)
        initial_world, initial_local, parent_world_inv = capture_initial_transforms(stage)
        centers = compute_centers(stage)
        cam_path = add_camera(stage)
        render_product = rep.create.render_product(cam_path, (1600, 1200))

        rendered = []
        for scenario in SCENARIOS:
            restore_transforms(stage, initial_local)
            pivot = apply_scenario(stage, scenario, centers, initial_world, parent_world_inv)
            for _ in range(5):
                app.update()
            render_current(rep, render_product, scenario["output"])
            rendered.append(
                {
                    "joint": scenario["joint"],
                    "requested_joint_angle_deg": scenario["requested_joint_angle_deg"],
                    "applied_static_rotation_deg": scenario["angle_deg"],
                    "axis": "USD/world +Z",
                    "direction_note": "Requested positive joint direction is opposite to USD/world +Z rotation in this static renderer.",
                    "downstream_parts": list(scenario["downstream_parts"]),
                    "pivot_parts": list(scenario["pivot_parts"]),
                    "pivot_stage_units": [float(v) for v in pivot],
                    "output": str(scenario["output"]),
                }
            )

        metadata = {
            "source_usd": str(USD_PATH),
            "physics_simulation_used": False,
            "simulation_manager_step_used": False,
            "manual_static_kinematic_pose": True,
            "hidden_prims": hidden,
            "camera_path": cam_path,
            "resolution": [1600, 1200],
            "renders": rendered,
        }
        (OUT / "metadata.json").write_text(json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8")
        print(json.dumps(metadata, indent=2, ensure_ascii=False))
    finally:
        app.close()


if __name__ == "__main__":
    main()
