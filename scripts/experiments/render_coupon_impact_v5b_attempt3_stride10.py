#!/usr/bin/env python3
"""Render every 10th frame of the v5b coupon impact attempt 3.

This is a diagnostic render only. It reruns the bounded zero-gravity coupon
attempt and draws GPU-readback simulation nodes as visible markers so the
runtime offset/gap problem can be inspected.
"""

from __future__ import annotations

import json
import os
import traceback
from pathlib import Path

import numpy as np

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp


PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT_ROOT = PROJECT / "results/runtime_validation_v5b/coupon_impact/attempt_3_stride10_render"
FRAME_DIR = OUT_ROOT / "frames"
DT = 0.002
TPS = 500
MPU = 0.001


def make_material(stage, path, color):
    from pxr import Gf, Sdf, UsdShade

    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color[:3]))
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(color[3]))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def to_numpy(value):
    if isinstance(value, (tuple, list)):
        value = value[0]
    if hasattr(value, "numpy"):
        return np.asarray(value.numpy(), dtype=float)
    import warp as wp

    return np.asarray(wp.to_torch(value).cpu().numpy(), dtype=float)


def flat_nodes(value):
    arr = to_numpy(value)
    if arr.ndim == 3:
        arr = arr[0]
    return arr.reshape(-1, 3)


def set_plate_top_y(stage, top_y_mm: float) -> float:
    prim = stage.GetPrimAtPath("/World/bottom_plate")
    center_y = float(top_y_mm) - 1.0
    attr = prim.GetAttribute("xformOp:translate")
    current = attr.Get()
    attr.Set(type(current)(current[0], center_y, current[2]))
    return center_y


def set_xform_translate(stage, path, xyz):
    from pxr import Gf

    prim = stage.GetPrimAtPath(path)
    attr = prim.GetAttribute("xformOp:translate")
    if not attr:
        from pxr import UsdGeom

        UsdGeom.Xformable(prim).AddTranslateOp()
        attr = prim.GetAttribute("xformOp:translate")
    attr.Set(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2])))


def add_debug_visuals(stage, node_count):
    from pxr import Gf, UsdGeom, UsdShade

    node_mat = make_material(stage, "/World/Materials/node_marker_yellow", (1.0, 0.86, 0.05, 1.0))
    plate_mat = make_material(stage, "/World/Materials/plate_blue", (0.05, 0.22, 0.85, 1.0))
    coupon_mat = make_material(stage, "/World/Materials/coupon_green", (0.15, 0.75, 0.35, 1.0))

    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath("/World/bottom_plate")).Bind(plate_mat)
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath("/World/Coupon")).Bind(coupon_mat)

    markers = []
    for i in range(node_count):
        sphere = UsdGeom.Sphere.Define(stage, f"/World/debug_nodes/node_{i:02d}")
        sphere.CreateRadiusAttr(0.45)
        sphere.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0))
        UsdShade.MaterialBindingAPI.Apply(sphere.GetPrim()).Bind(node_mat)
        markers.append(str(sphere.GetPath()))
    return markers


def setup_camera(stage):
    from pxr import Gf, UsdGeom

    cam = UsdGeom.Camera.Define(stage, "/World/Camera")
    # Look along -Z so the image plane is X horizontal and project-vertical Y
    # vertical. The runtime coupon appears near Y=680 mm while the plate is near
    # Y=450 mm, so this intentionally uses a wide debug view.
    eye = Gf.Vec3d(15.0, 575.0, 700.0)
    target = Gf.Vec3d(15.0, 575.0, 5.0)
    view = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 1, 0))
    cam.AddTransformOp().Set(view.GetInverse())
    cam.CreateFocalLengthAttr().Set(24.0)
    cam.CreateClippingRangeAttr().Set(Gf.Vec2f(0.1, 5000.0))
    return str(cam.GetPath())


def main():
    from repair_and_impact_coupon_v5b import Attempt, TETS_ORIGINAL, make_stage, repair_tets, points_stage

    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        import omni.replicator.core as rep
        import omni.timeline
        import omni.usd
        import warp as wp
        from isaacsim.core.experimental.prims import DeformablePrim
        from isaacsim.core.simulation_manager import PhysxScene, SimulationManager
        from pxr import Gf, UsdGeom, UsdLux

        OUT_ROOT.mkdir(parents=True, exist_ok=True)
        FRAME_DIR.mkdir(parents=True, exist_ok=True)
        repaired, inverted = repair_tets(points_stage(), TETS_ORIGINAL)
        attempt = Attempt(3, "contact_offset_retry", repaired, "impact", runtime_plate_reposition=True, contact_offset=1.0)
        usd, ok = make_stage(attempt)

        ctx = omni.usd.get_context()
        ctx.open_stage(str(usd))
        for _ in range(20):
            app.update()
        stage = ctx.get_stage()
        physx_scene = PhysxScene("/World/PhysicsScene")
        if hasattr(physx_scene, "set_steps_per_second"):
            physx_scene.set_steps_per_second(TPS)
        else:
            physx_scene.set_dt(DT)
        SimulationManager.set_backend("warp")
        SimulationManager.set_device("cuda:0")
        SimulationManager.set_default_physics_scene("/World/PhysicsScene")
        runtime_dt = float(SimulationManager.get_physics_dt(physics_scene="/World/PhysicsScene"))

        deformable = DeformablePrim("/World/Coupon", deformable_type="volume")
        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        for _ in range(5):
            app.update()

        pos0 = flat_nodes(deformable.get_nodal_positions())
        plate_top = float(np.min(pos0[:, 1]) - 1.0)
        set_plate_top_y(stage, plate_top)
        for _ in range(3):
            app.update()
        pos0 = flat_nodes(deformable.get_nodal_positions())
        node_count = int(pos0.shape[0])
        markers = add_debug_visuals(stage, node_count)

        velocity = np.zeros_like(pos0)
        velocity[:, 1] = -50.0
        deformable.set_nodal_velocities(wp.array(velocity.reshape(1, node_count, 3), dtype=wp.float32, device="cuda"))

        light = UsdLux.DistantLight.Define(stage, "/World/KeyLight")
        light.CreateIntensityAttr().Set(8000.0)
        light.AddRotateXYZOp().Set(Gf.Vec3f(0.0, 0.0, 0.0))
        dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
        dome.CreateIntensityAttr().Set(500.0)
        cam_path = setup_camera(stage)
        render_product = rep.create.render_product(cam_path, (1280, 900))
        writer = rep.WriterRegistry.get("BasicWriter")
        writer.initialize(output_dir=str(FRAME_DIR), rgb=True)
        writer.attach([render_product])

        rows = []
        for step in range(81):
            if step > 0:
                app.update()
            pos = flat_nodes(deformable.get_nodal_positions())
            vel = flat_nodes(deformable.get_nodal_velocities())
            for path, xyz in zip(markers, pos):
                set_xform_translate(stage, path, xyz)
            min_y = float(np.min(pos[:, 1]))
            max_y = float(np.max(pos[:, 1]))
            gap = min_y - plate_top
            row = {
                "physics_step": step,
                "simulation_time_s": step * runtime_dt,
                "coupon_min_y_mm": min_y,
                "coupon_max_y_mm": max_y,
                "plate_top_y_mm": plate_top,
                "geometric_gap_mm": gap,
                "mean_vy_m_s": float(np.mean(vel[:, 1]) * MPU),
                "max_node_speed_m_s": float(np.max(np.linalg.norm(vel, axis=1)) * MPU),
                "rendered": step % 10 == 0,
            }
            rows.append(row)
            if step % 10 == 0:
                rep.orchestrator.step()

        writer.detach()
        timeline.stop()
        metadata = {
            "status": "completed",
            "source_usd": str(usd),
            "set_physics_volume_deformable_body": ok,
            "original_inverted_tets": inverted,
            "frame_dir": str(FRAME_DIR),
            "render_stride": 10,
            "physics_dt": runtime_dt,
            "node_count": node_count,
            "plate_top_y_mm": plate_top,
            "min_gap_mm": min(r["geometric_gap_mm"] for r in rows),
            "max_gap_mm": max(r["geometric_gap_mm"] for r in rows),
            "note": "Diagnostic node-marker render; not a formal full-finger render.",
        }
        (OUT_ROOT / "metadata.json").write_text(json.dumps(metadata, indent=2))
        import csv

        with (OUT_ROOT / "sampled_state.csv").open("w", newline="") as f:
            writer_csv = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer_csv.writeheader()
            writer_csv.writerows(rows)
        print(json.dumps(metadata, indent=2))
    except Exception as exc:
        OUT_ROOT.mkdir(parents=True, exist_ok=True)
        error = {"status": "failed", "error": str(exc), "traceback": traceback.format_exc()}
        (OUT_ROOT / "render_error.json").write_text(json.dumps(error, indent=2))
        print(json.dumps(error, indent=2), flush=True)
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
