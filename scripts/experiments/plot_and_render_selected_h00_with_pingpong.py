#!/usr/bin/env python3
"""Plot theta2 torque-angle and render the selected H00 final visual pose."""

from __future__ import annotations

import csv
import json
import math
import os
import shutil
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
CONFIG = PROJECT / "configs/bending_with_silicone_real_torque_v1.yaml"
RUN_DIR = (
    PROJECT
    / "results/contact_exploration/selected_h00_with_pingpong_theta2_30"
    / "H00_selected_root_attachment_part1_contact_with_fixed_pingpong/theta2_minus30"
)
CSV_PATH = RUN_DIR / "joint_torque_measured.csv"
OUT_DIR = PROJECT / "renders/contact_exploration/selected_h00_with_pingpong_theta2_30"
PLOT_PATH = OUT_DIR / "theta2_torque_vs_angle.png"
RENDER_PATH = OUT_DIR / "theta2_minus30_visual_with_pingpong.png"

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


def transform_points(matrix: np.ndarray, points: np.ndarray) -> np.ndarray:
    hom = np.concatenate([points, np.ones((points.shape[0], 1), dtype=np.float64)], axis=1)
    return (hom @ matrix.T)[:, :3]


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


def load_theta2_rows():
    rows = []
    with CSV_PATH.open() as f:
        for row in csv.DictReader(f):
            if row["joint_name"] == "theta2_part2_to_part3":
                rows.append(row)
    if not rows:
        raise RuntimeError(f"no theta2 rows in {CSV_PATH}")
    return rows


def plot_torque(rows):
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    angle_deg = np.array([math.degrees(float(r["actual_position_rad"])) for r in rows], dtype=float)
    torque = np.array([float(r["measured_projected_joint_force_Nm"]) for r in rows], dtype=float)
    target_deg = np.array([math.degrees(float(r["commanded_position_rad"])) for r in rows], dtype=float)
    plt.figure(figsize=(7.5, 4.8), dpi=180)
    plt.plot(angle_deg, torque, linewidth=1.4, label="measured projected theta2 torque")
    plt.plot(target_deg, torque, linewidth=0.8, alpha=0.45, label="target-angle parameterization")
    plt.xlabel("theta2 angle (deg)")
    plt.ylabel("projected joint torque (N m)")
    plt.title("Selected H00 with fixed ping-pong ball: theta2 torque vs angle")
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(PLOT_PATH)
    plt.close()
    return {
        "plot_path": str(PLOT_PATH),
        "final_theta2_deg": float(angle_deg[-1]),
        "max_abs_torque_Nm": float(np.max(np.abs(torque))),
        "hold_mean_torque_Nm": float(np.mean(torque[-max(1, int(0.2 / 0.002)) :])),
    }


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


def bbox_center(stage, prim_path: str):
    from pxr import Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(prim_path)).ComputeAlignedRange()
    return np.array((rng.GetMin() + rng.GetMax()) * 0.5, dtype=float)


def compute_camera(stage):
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(ROOT)).ComputeAlignedRange()
    center = (rng.GetMin() + rng.GetMax()) * 0.5
    size = rng.GetMax() - rng.GetMin()
    radius = max(float(size[0]), float(size[1]), float(size[2]), 1.0) * 1.15
    eye = center + Gf.Vec3d(radius * 2.35, radius * 1.85, radius * 1.2)
    return eye, center


def create_preview_material(stage, material_path: str, color):
    from pxr import Sdf, UsdShade

    material = UsdShade.Material.Define(stage, material_path)
    shader = UsdShade.Shader.Define(stage, f"{material_path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(tuple(float(c) for c in color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.45)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def add_fixed_pingpong_ball(stage, cfg):
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema, UsdShade

    ball_cfg = cfg["pingpong_ball"]
    placement = ball_cfg["placement"]
    reference_center = bbox_center(stage, cfg["parts"][placement.get("reference_part", "base")])
    direction = np.array(placement.get("direction_stage_units", [1.0, 0.0, 0.0]), dtype=float)
    direction = direction / np.linalg.norm(direction)
    additional = np.array(placement.get("additional_offset_mm", [0.0, 0.0, 0.0]), dtype=float)
    center = reference_center + direction * float(placement.get("center_offset_mm", 30.0)) + additional
    sphere = UsdGeom.Sphere.Define(stage, ball_cfg["prim_path"])
    sphere.CreateRadiusAttr(float(ball_cfg["radius_mm"]))
    sphere.AddTranslateOp().Set(Gf.Vec3d(float(center[0]), float(center[1]), float(center[2])))
    sphere.CreateDisplayColorAttr().Set([(1.0, 0.72, 0.18)])
    material = create_preview_material(stage, "/World/Looks/FixedPingPongBallRenderYellow", (1.0, 0.72, 0.18))
    UsdShade.MaterialBindingAPI.Apply(sphere.GetPrim()).Bind(material)
    UsdPhysics.CollisionAPI.Apply(sphere.GetPrim())
    PhysxSchema.PhysxCollisionAPI.Apply(sphere.GetPrim())
    sphere.GetPrim().CreateAttribute("userProperties:fixedPingPongBall", Sdf.ValueTypeNames.Bool).Set(True)
    return [float(v) for v in center]


def apply_visual_theta2_pose(stage, theta2_deg: float):
    from pxr import Gf, UsdGeom, Vt

    centers = {name: bbox_center(stage, path) for name, path in PART_PATHS.items()}
    pivot = (centers["part3"] + centers["part2"]) * 0.5
    r2 = rotation_z_about(pivot, theta2_deg)
    xcache = UsdGeom.XformCache()
    initial_world = {}
    parent_world_inv = {}
    for name in ("part2", "part1"):
        prim = stage.GetPrimAtPath(PART_PATHS[name])
        initial_world[name] = gf_to_col_np(xcache.GetLocalToWorldTransform(prim))
        parent_world_inv[name] = np.linalg.inv(gf_to_col_np(xcache.GetLocalToWorldTransform(prim.GetParent())))
        xform = UsdGeom.Xformable(prim)
        xform.ClearXformOpOrder()
        xform.AddTransformOp().Set(col_np_to_gf(parent_world_inv[name] @ r2 @ initial_world[name]))

    silicone_prim = stage.GetPrimAtPath(SILICONE_MESH)
    silicone_mesh = UsdGeom.Mesh(silicone_prim)
    pts = np.array([[float(p[0]), float(p[1]), float(p[2])] for p in silicone_mesh.GetPointsAttr().Get()], dtype=float)
    mesh_world = gf_to_col_np(xcache.GetLocalToWorldTransform(silicone_prim))
    mesh_world_inv = np.linalg.inv(mesh_world)
    world_pts = transform_points(mesh_world, pts)
    blend = np.clip((world_pts[:, 1] - (pivot[1] - 5.0)) / 10.0, 0.0, 1.0)
    rotated = transform_points(r2, world_pts)
    corrected_world = world_pts * (1.0 - blend[:, None]) + rotated * blend[:, None]
    corrected_local = transform_points(mesh_world_inv, corrected_world)
    silicone_mesh.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in corrected_local]))
    return [float(v) for v in pivot]


def render_final(theta2_deg: float, plot_info: dict):
    cfg = yaml.safe_load(CONFIG.read_text())
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        import omni.replicator.core as rep
        import omni.usd
        from pxr import UsdGeom, UsdLux

        frame_dir = OUT_DIR / "frames"
        if frame_dir.exists():
            shutil.rmtree(frame_dir)
        frame_dir.mkdir(parents=True, exist_ok=True)

        ctx = omni.usd.get_context()
        usd_path = PROJECT / cfg["source"]["visual_usd"]
        ctx.open_stage(str(usd_path))
        for _ in range(60):
            app.update()
        stage = ctx.get_stage()

        ball_center = add_fixed_pingpong_ball(stage, cfg)
        pivot = apply_visual_theta2_pose(stage, theta2_deg)
        dome = UsdLux.DomeLight.Define(stage, "/World/SelectedRenderDomeLight")
        dome.CreateIntensityAttr(650.0)
        key = UsdLux.DistantLight.Define(stage, "/World/SelectedRenderKeyLight")
        key.CreateIntensityAttr(2600.0)
        key.CreateAngleAttr(0.55)

        eye, target = compute_camera(stage)
        cam_path = add_camera(stage, "SelectedH00Theta2Camera", eye, target)
        rp = rep.create.render_product(cam_path, (1600, 1200))
        writer = rep.WriterRegistry.get("BasicWriter")
        writer.initialize(output_dir=str(frame_dir), rgb=True)
        writer.attach([rp])
        for _ in range(4):
            app.update()
            rep.orchestrator.step()
        writer.detach()
        rep.orchestrator.wait_until_complete()
        frames = sorted(frame_dir.glob("rgb_*.png"))
        if not frames:
            raise RuntimeError(f"no render frames in {frame_dir}")
        shutil.copy2(frames[-1], RENDER_PATH)
        metadata = {
            **plot_info,
            "render_path": str(RENDER_PATH),
            "render_mode": "visual theta2 pose from confirmed visual USD; no deformable physics cooking",
            "source_usd": str(usd_path),
            "theta2_visual_pose_deg": theta2_deg,
            "theta2_pivot_stage_units": pivot,
            "fixed_pingpong_center_mm": ball_center,
            "stage_meters_per_unit": float(UsdGeom.GetStageMetersPerUnit(stage)),
            "camera_path": cam_path,
        }
        (OUT_DIR / "selected_h00_plot_render_metadata.json").write_text(json.dumps(metadata, indent=2))
        return metadata
    finally:
        app.close()


def main():
    rows = load_theta2_rows()
    plot_info = plot_torque(rows)
    metadata = render_final(plot_info["final_theta2_deg"], plot_info)
    print(json.dumps(metadata, indent=2))


if __name__ == "__main__":
    main()
