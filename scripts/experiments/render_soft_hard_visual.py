#!/usr/bin/env python3
import os
from pathlib import Path

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")

from isaacsim import SimulationApp

USD_PATH = str(PROJECT / "assets/hybrid_finger/usd/soft_hard_visual.usd")
OUT_DIR = PROJECT / "renders/hybrid_finger_visual/iso"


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


def main():
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        import omni.replicator.core as rep
        import omni.usd
        from pxr import Gf, Usd, UsdGeom

        ctx = omni.usd.get_context()
        ctx.open_stage(USD_PATH)
        for _ in range(30):
            app.update()
        stage = ctx.get_stage()

        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)
        rng = cache.ComputeWorldBound(stage.GetPrimAtPath("/World/soft_hard_geometry")).ComputeAlignedRange()
        center = (rng.GetMin() + rng.GetMax()) * 0.5
        size = rng.GetMax() - rng.GetMin()
        radius = max(float(size[0]), float(size[1]), float(size[2]), 1.0)
        eye = center + Gf.Vec3d(radius * 2.8, radius * 2.4, radius * 1.25)

        cam_path = add_camera(stage, "VisualCamera", eye, center)
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        rp = rep.create.render_product(cam_path, (1600, 1200))
        writer = rep.WriterRegistry.get("BasicWriter")
        writer.initialize(output_dir=str(OUT_DIR), rgb=True)
        writer.attach([rp])
        for _ in range(5):
            rep.orchestrator.step()
            app.update()
        writer.detach()
        print(OUT_DIR)
    finally:
        app.close()


if __name__ == "__main__":
    main()
