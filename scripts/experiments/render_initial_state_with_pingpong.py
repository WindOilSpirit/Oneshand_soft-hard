#!/usr/bin/env python3
"""Render the confirmed visual initial state with a fixed ping-pong ball.

This is a photo render only. It does not cook or instantiate the deformable
simulation mesh because that path exposes auxiliary/deformed geometry in Hydra.
"""

from __future__ import annotations

import json
import os
import shutil
from pathlib import Path

import yaml

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
CONFIG = PROJECT / "configs/bending_with_silicone_real_torque_v1.yaml"
OUT_DIR = PROJECT / "renders/contact_exploration/initial_with_fixed_pingpong"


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

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(prim_path)).ComputeAlignedRange()
    return (rng.GetMin() + rng.GetMax()) * 0.5


def compute_camera(stage):
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath("/World/soft_hard_geometry")).ComputeAlignedRange()
    center = (rng.GetMin() + rng.GetMax()) * 0.5
    size = rng.GetMax() - rng.GetMin()
    radius = max(float(size[0]), float(size[1]), float(size[2]), 1.0) * 1.1
    eye = center + Gf.Vec3d(radius * 2.25, radius * 1.8, radius * 1.2)
    return eye, center


def add_lights(stage):
    from pxr import UsdLux

    dome = UsdLux.DomeLight.Define(stage, "/World/InitialRenderDomeLight")
    dome.CreateIntensityAttr(650.0)
    key = UsdLux.DistantLight.Define(stage, "/World/InitialRenderKeyLight")
    key.CreateIntensityAttr(2600.0)
    key.CreateAngleAttr(0.55)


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
    reference_part = placement.get("reference_part", "base")
    reference_center = bbox_center(stage, cfg["parts"][reference_part])
    direction = [float(v) for v in placement.get("direction_stage_units", [1.0, 0.0, 0.0])]
    norm = sum(v * v for v in direction) ** 0.5
    direction = [v / norm for v in direction]
    offset_mm = float(placement.get("center_offset_mm", 30.0))
    additional = [float(v) for v in placement.get("additional_offset_mm", [0.0, 0.0, 0.0])]
    center = Gf.Vec3d(
        float(reference_center[0]) + direction[0] * offset_mm + additional[0],
        float(reference_center[1]) + direction[1] * offset_mm + additional[1],
        float(reference_center[2]) + direction[2] * offset_mm + additional[2],
    )

    sphere = UsdGeom.Sphere.Define(stage, ball_cfg["prim_path"])
    sphere.CreateRadiusAttr(float(ball_cfg["radius_mm"]))
    sphere.AddTranslateOp().Set(center)
    sphere.CreateDisplayColorAttr().Set([(1.0, 0.72, 0.18)])
    material = create_preview_material(stage, "/World/Looks/FixedPingPongBallPhotoYellow", (1.0, 0.72, 0.18))
    UsdShade.MaterialBindingAPI.Apply(sphere.GetPrim()).Bind(material)
    UsdPhysics.CollisionAPI.Apply(sphere.GetPrim())
    PhysxSchema.PhysxCollisionAPI.Apply(sphere.GetPrim())
    UsdPhysics.MassAPI.Apply(sphere.GetPrim()).CreateMassAttr().Set(float(ball_cfg.get("mass_kg", 0.0027)))
    sphere.GetPrim().CreateAttribute("userProperties:fixedPingPongBall", Sdf.ValueTypeNames.Bool).Set(True)
    return {
        "path": ball_cfg["prim_path"],
        "center_mm": [float(center[0]), float(center[1]), float(center[2])],
        "radius_mm": float(ball_cfg["radius_mm"]),
        "reference_part": reference_part,
        "center_offset_mm": offset_mm,
        "additional_offset_mm": additional,
        "has_collision_api": True,
        "has_rigid_body_api": False,
    }


def target_inventory(stage, cfg):
    from pxr import UsdGeom

    out = {}
    for name in ("base", "part4", "part3", "part2", "part1", "silicone"):
        prim = stage.GetPrimAtPath(cfg["parts"][name])
        out[name] = {
            "path": cfg["parts"][name],
            "valid": bool(prim.IsValid()),
            "visibility": UsdGeom.Imageable(prim).ComputeVisibility() if prim and prim.IsValid() else "missing",
        }
    return out


def main() -> None:
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        import omni.replicator.core as rep
        import omni.usd
        from PIL import Image
        from pxr import UsdGeom, UsdPhysics

        if OUT_DIR.exists():
            shutil.rmtree(OUT_DIR)
        OUT_DIR.mkdir(parents=True, exist_ok=True)

        cfg = yaml.safe_load(CONFIG.read_text())
        usd_path = PROJECT / cfg["source"]["visual_usd"]

        ctx = omni.usd.get_context()
        ctx.open_stage(str(usd_path))
        for _ in range(60):
            app.update()
        stage = ctx.get_stage()

        ball_info = add_fixed_pingpong_ball(stage, cfg)
        inventory = target_inventory(stage, cfg)
        add_lights(stage)
        eye, target = compute_camera(stage)
        cam_path = add_camera(stage, "InitialStateCamera", eye, target)

        render_product = rep.create.render_product(cam_path, (1600, 1200))
        writer = rep.WriterRegistry.get("BasicWriter")
        writer.initialize(output_dir=str(OUT_DIR), rgb=True)
        writer.attach([render_product])
        for _ in range(4):
            app.update()
            rep.orchestrator.step()
        writer.detach()
        rep.orchestrator.wait_until_complete()

        frames = sorted(OUT_DIR.glob("rgb_*.png"))
        if not frames:
            raise RuntimeError(f"no rendered PNG written to {OUT_DIR}")
        final_path = OUT_DIR / "initial_state_with_fixed_pingpong.png"
        shutil.copy2(frames[-1], final_path)

        image = Image.open(final_path).convert("RGB")
        nonblank = any(lo != hi for lo, hi in image.getextrema())
        ball_prim = stage.GetPrimAtPath(cfg["pingpong_ball"]["prim_path"])
        sphere = UsdGeom.Sphere(ball_prim)
        metadata = {
            "usd_path": str(usd_path),
            "image_path": str(final_path),
            "resolution": list(image.size),
            "nonblank": bool(nonblank),
            "stage_meters_per_unit": float(UsdGeom.GetStageMetersPerUnit(stage)),
            "stage_unit_interpretation": "1 stage unit = 1 mm",
            "photo_mode": "confirmed visual USD plus fixed ping-pong ball; no deformable cooking",
            "camera_path": cam_path,
            "camera_eye_stage_units": [float(x) for x in eye],
            "camera_target_stage_units": [float(x) for x in target],
            "pingpong_ball": {
                "path": cfg["pingpong_ball"]["prim_path"],
                "valid": bool(ball_prim.IsValid()),
                "type": ball_prim.GetTypeName() if ball_prim.IsValid() else None,
                "radius_stage_units_mm": float(sphere.GetRadiusAttr().Get()) if ball_prim.IsValid() else None,
                "has_collision_api": bool(ball_prim.HasAPI(UsdPhysics.CollisionAPI)) if ball_prim.IsValid() else False,
                "has_rigid_body_api": bool(ball_prim.HasAPI(UsdPhysics.RigidBodyAPI)) if ball_prim.IsValid() else False,
            },
            "ball_placement": ball_info,
            "visible_target_inventory": inventory,
        }
        (OUT_DIR / "initial_state_render_metadata.json").write_text(json.dumps(metadata, indent=2))
        print(json.dumps(metadata, indent=2))
    finally:
        app.close()


if __name__ == "__main__":
    main()
