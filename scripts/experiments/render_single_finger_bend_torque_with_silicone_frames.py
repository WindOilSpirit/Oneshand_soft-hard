#!/usr/bin/env python3
"""Render every 10th physics step from the silicone-enabled single bend run."""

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
RESULTS = PROJECT / "results/validated/single_finger_bend_torque_with_silicone"
USD_PATH = RESULTS / "single_finger_bend_with_silicone_scene_generated.usd"
OUT_DIR = RESULTS / "render_1_of_10_frames"
FRAME_DIR = OUT_DIR / "frames"
SAMPLED_FRAME_DIR = OUT_DIR / "sampled_frames"
SCENE = "/World/PhysicsScene"
ARTICULATION_ROOT = "/World/soft_hard_geometry"
DT = 0.002
TPS = 500
MOVE_S = 3.0
HOLD_S = 0.5
TARGET_DEG = -30.0
STRIDE = 10


def quintic_target(t: float) -> float:
    if t >= MOVE_S:
        return TARGET_DEG
    u = max(0.0, min(t / MOVE_S, 1.0))
    return TARGET_DEG * (10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5)


def set_targets(art, targets: np.ndarray) -> None:
    import warp as wp

    try:
        art.set_dof_position_targets(wp.array(targets.reshape(1, -1), dtype=wp.float32, device="cuda"))
    except Exception:
        art.set_dof_position_targets(targets.reshape(1, -1))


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


def compute_camera(stage):
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(ARTICULATION_ROOT)).ComputeAlignedRange()
    center = (rng.GetMin() + rng.GetMax()) * 0.5
    size = rng.GetMax() - rng.GetMin()
    radius = max(float(size[0]), float(size[1]), float(size[2]), 1.0) * 1.35
    eye = center + Gf.Vec3d(radius * 2.1, radius * 1.55, radius * 1.25)
    return eye, center


def find_theta2(art) -> tuple[list[str], int]:
    names = [str(v) for v in art.dof_names]
    if "theta2_part2_to_part3" not in names:
        raise RuntimeError(f"theta2_part2_to_part3 not found in DOFs: {names}")
    return names, names.index("theta2_part2_to_part3")


def export_sampled_frames(raw_frames: list[Path], expected_count: int) -> list[dict[str, str | int]]:
    if SAMPLED_FRAME_DIR.exists():
        shutil.rmtree(SAMPLED_FRAME_DIR)
    SAMPLED_FRAME_DIR.mkdir(parents=True, exist_ok=True)

    selected = raw_frames[-expected_count:] if len(raw_frames) >= expected_count else raw_frames
    manifest = []
    for i, src in enumerate(selected):
        dst = SAMPLED_FRAME_DIR / f"frame_{i:04d}.png"
        shutil.copy2(src, dst)
        manifest.append(
            {
                "sample_index": i,
                "filename": dst.name,
                "source_raw_filename": src.name,
            }
        )
    return manifest


def main() -> None:
    if not USD_PATH.exists():
        raise RuntimeError(f"missing silicone-enabled USD: {USD_PATH}")
    if FRAME_DIR.exists():
        shutil.rmtree(FRAME_DIR)
    FRAME_DIR.mkdir(parents=True, exist_ok=True)

    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        import omni.replicator.core as rep
        import omni.timeline
        import omni.usd
        from isaacsim.core.experimental.prims import Articulation, DeformablePrim
        from isaacsim.core.simulation_manager import PhysxScene, SimulationManager

        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        ctx = omni.usd.get_context()
        ctx.open_stage(str(USD_PATH))
        for _ in range(30):
            app.update()
        stage = ctx.get_stage()

        ps = PhysxScene(SCENE)
        if hasattr(ps, "set_steps_per_second"):
            ps.set_steps_per_second(TPS)
        else:
            ps.set_dt(DT)

        cam_path = add_camera(stage, "SingleBendSiliconeRenderCamera", *compute_camera(stage))
        render_product = rep.create.render_product(cam_path, (1600, 1200))
        writer = rep.WriterRegistry.get("BasicWriter")
        writer.initialize(output_dir=str(FRAME_DIR), rgb=True)
        writer.attach([render_product])

        deformable = DeformablePrim("/World/HybridFingerSilicone/SiliconeDeformable", deformable_type="volume")
        art = Articulation(ARTICULATION_ROOT)
        timeline.play()
        for _ in range(30):
            app.update()
        if hasattr(deformable, "is_physics_tensor_entity_valid") and not deformable.is_physics_tensor_entity_valid():
            raise RuntimeError("silicone deformable tensor entity is not valid during render run")

        dof_names, theta2_i = find_theta2(art)
        total_steps = int(round((MOVE_S + HOLD_S) / DT))
        captured = []
        for local_step in range(total_steps + 1):
            t = local_step * DT
            target_deg = quintic_target(t)
            targets = np.zeros(len(dof_names), dtype=np.float32)
            targets[theta2_i] = math.radians(target_deg)
            set_targets(art, targets)
            SimulationManager.step(steps=1, update_fabric=False)
            if local_step % STRIDE == 0:
                pos = np.asarray(art.get_dof_positions().numpy(), dtype=float).reshape(-1)
                rep.orchestrator.step()
                captured.append(
                    {
                        "sample_index": len(captured),
                        "local_physics_step": local_step,
                        "simulation_time_s": float(SimulationManager.get_simulation_time()),
                        "target_angle_deg": float(target_deg),
                        "actual_angle_deg": float(math.degrees(pos[theta2_i])),
                    }
                )

        writer.detach()
        timeline.stop()
        frame_paths = sorted(FRAME_DIR.glob("rgb_*.png"))
        sampled_manifest = export_sampled_frames(frame_paths, len(captured))
        metadata = {
            "source_usd": str(USD_PATH),
            "raw_frame_dir": str(FRAME_DIR),
            "sampled_frame_dir": str(SAMPLED_FRAME_DIR),
            "sample_stride_physics_steps": STRIDE,
            "physics_dt_s": DT,
            "motion_time_s": MOVE_S,
            "hold_time_s": HOLD_S,
            "expected_frame_count": len(captured),
            "raw_written_png_count": len(frame_paths),
            "sampled_written_frame_count": len(sampled_manifest),
            "camera_path": cam_path,
            "resolution": [1600, 1200],
            "dof_names": dof_names,
            "driven_dof_name": "theta2_part2_to_part3",
            "driven_dof_index": theta2_i,
            "sampled_frames": sampled_manifest,
            "frames": captured,
        }
        (OUT_DIR / "render_metadata.json").write_text(json.dumps(metadata, indent=2))
        print(json.dumps(metadata, indent=2))
    finally:
        app.close()


if __name__ == "__main__":
    main()
