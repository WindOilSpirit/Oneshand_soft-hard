#!/usr/bin/env python3
import math
import os
import shutil
from pathlib import Path

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()

import numpy as np

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")

from isaacsim import SimulationApp

USD_PATH = str(PROJECT / "assets/hybrid_finger/usd/soft_hard_visual.usd")
OUT_ROOT = PROJECT / "renders/hybrid_finger_bending"

ROOT = "/World/soft_hard_geometry"
PART_PATHS = {
    "base": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part51_f9",
    "part4": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part41_f9",
    "part3": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part31_f9",
    "part2": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part21_f9",
    "part1": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part1_A1_eC",
}
SILICONE_PATH = f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__silicone_sheath1_aO"
SHOW_SILICONE = False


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


def set_silicone_visibility(stage):
    from pxr import UsdGeom

    prim = stage.GetPrimAtPath(SILICONE_PATH)
    if not prim:
        raise RuntimeError(f"Missing silicone prim: {SILICONE_PATH}")
    imageable = UsdGeom.Imageable(prim)
    if SHOW_SILICONE:
        imageable.MakeVisible()
    else:
        imageable.MakeInvisible()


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


def compute_camera(stage, extra_radius=1.25):
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(ROOT)).ComputeAlignedRange()
    center = (rng.GetMin() + rng.GetMax()) * 0.5
    size = rng.GetMax() - rng.GetMin()
    radius = max(float(size[0]), float(size[1]), float(size[2]), 1.0) * extra_radius
    eye = center + Gf.Vec3d(radius * 2.1, radius * 1.65, radius * 1.25)
    return eye, center


def set_part_world_matrices(stage, initial_world, parent_world_inv, transforms):
    from pxr import UsdGeom

    for name in ("part3", "part2", "part1"):
        prim = stage.GetPrimAtPath(PART_PATHS[name])
        xform = UsdGeom.Xformable(prim)
        xform.ClearXformOpOrder()
        op = xform.AddTransformOp()
        local = parent_world_inv[name] @ transforms[name] @ initial_world[name]
        op.Set(col_np_to_gf(local))


def restore_initial_part_matrices(stage, initial_local):
    from pxr import UsdGeom

    for name in ("part3", "part2", "part1"):
        prim = stage.GetPrimAtPath(PART_PATHS[name])
        xform = UsdGeom.Xformable(prim)
        xform.ClearXformOpOrder()
        op = xform.AddTransformOp()
        op.Set(col_np_to_gf(initial_local[name]))


def make_video(frame_dir, output_video, fps=24):
    import cv2

    frame_paths = sorted(frame_dir.glob("rgb_*.png"))
    if not frame_paths:
        raise RuntimeError(f"No rendered frames found in {frame_dir}")

    first = cv2.imread(str(frame_paths[0]))
    height, width = first.shape[:2]
    writer = cv2.VideoWriter(
        str(output_video),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (width, height),
    )
    if not writer.isOpened():
        raise RuntimeError(f"Could not open video writer: {output_video}")
    for path in frame_paths:
        frame = cv2.imread(str(path))
        writer.write(frame)
    writer.release()


def render_scenario(app, rep, stage, scenario_name, final_angles, frames=72):
    from pxr import UsdGeom

    out_dir = OUT_ROOT / scenario_name / "frames"
    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    xcache = UsdGeom.XformCache()
    initial_world = {}
    initial_local = {}
    parent_world_inv = {}
    for name in ("part3", "part2", "part1"):
        prim = stage.GetPrimAtPath(PART_PATHS[name])
        parent = prim.GetParent()
        initial_world[name] = gf_to_col_np(xcache.GetLocalToWorldTransform(prim))
        initial_local[name] = gf_to_col_np(UsdGeom.Xformable(prim).GetLocalTransformation())
        parent_world_inv[name] = np.linalg.inv(gf_to_col_np(xcache.GetLocalToWorldTransform(parent)))

    centers = compute_centers(stage)
    pivots = {
        "theta1": (centers["part4"] + centers["part3"]) * 0.5,
        "theta2": (centers["part3"] + centers["part2"]) * 0.5,
        "theta3": (centers["part2"] + centers["part1"]) * 0.5,
    }

    eye, target = compute_camera(stage)
    cam_path = add_camera(stage, f"Camera_{scenario_name}", eye, target)
    render_product = rep.create.render_product(cam_path, (1600, 1200))
    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(output_dir=str(out_dir), rgb=True)
    writer.attach([render_product])

    for idx in range(frames):
        t = idx / max(frames - 1, 1)
        a1 = final_angles.get("theta1", 0.0) * t
        a2 = final_angles.get("theta2", 0.0) * t
        a3 = final_angles.get("theta3", 0.0) * t

        r1 = rotation_z_about(pivots["theta1"], a1)
        r2 = rotation_z_about(pivots["theta2"], a2)
        r3 = rotation_z_about(pivots["theta3"], a3)
        transforms = {
            "part3": r1,
            "part2": r1 @ r2,
            "part1": r1 @ r2 @ r3,
        }
        set_part_world_matrices(stage, initial_world, parent_world_inv, transforms)
        app.update()
        rep.orchestrator.step()

    writer.detach()
    restore_initial_part_matrices(stage, initial_local)
    video_path = OUT_ROOT / scenario_name / f"{scenario_name}.mp4"
    make_video(out_dir, video_path)
    print(f"{scenario_name} pivots:")
    for key, value in pivots.items():
        print(f"  {key}: {value.tolist()}")
    print(video_path)


def main():
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        import omni.replicator.core as rep
        import omni.usd

        ctx = omni.usd.get_context()
        ctx.open_stage(USD_PATH)
        for _ in range(30):
            app.update()
        stage = ctx.get_stage()
        set_silicone_visibility(stage)
        for _ in range(5):
            app.update()

        # Positive user-facing bending means increasing the current clockwise
        # angle away from vertical. In world XY, that is negative rotation about Z.
        render_scenario(app, rep, stage, "theta1_plus_30deg", {"theta1": -30.0})
        render_scenario(app, rep, stage, "theta2_theta3_plus_20deg", {"theta2": -20.0, "theta3": -20.0})
    finally:
        app.close()


if __name__ == "__main__":
    main()
