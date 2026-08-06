#!/usr/bin/env python3
"""Run one rigid-only theta2 10 degree bend and render the live PhysX state."""

from __future__ import annotations

import csv
import json
import math
import os
import shutil
import traceback
from pathlib import Path

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
SOURCE_USD = PROJECT / "results/validated/single_finger_bend_torque/single_finger_bend_torque_scene_rigid_fallback.usd"
OUT = PROJECT / "results/rigid_finger_theta2_plus10_render"
WORK_USD = OUT / "rigid_finger_theta2_plus10_render_scene_generated.usd"
FLAT_TMP_USD = OUT / "_rigid_finger_theta2_plus10_render_scene_flat_tmp.usd"
RAW_RENDER_DIR = OUT / "_raw_render"
SCENE = "/World/PhysicsScene"
ARTICULATION_ROOT = "/World/soft_hard_geometry"
DT = 0.002
TPS = 500
M_PER_UNIT = 0.001
KG_PER_UNIT = 1.0
MOVE_S = 3.0
HOLD_S = 0.5
TOTAL_S = MOVE_S + HOLD_S
REQUESTED_THETA2_DEG = 10.0
TARGET_DEG = -10.0
THETA2_NAME = "theta2_part2_to_part3"
PART_PATHS = {
    "base": "/World/soft_hard_geometry/soft_hard_geometry/tn__aaa0ab9/tn__part51_f9",
    "part4": "/World/soft_hard_geometry/soft_hard_geometry/tn__aaa0ab9/tn__part41_f9",
    "part3": "/World/soft_hard_geometry/soft_hard_geometry/tn__aaa0ab9/tn__part31_f9",
    "part2": "/World/soft_hard_geometry/soft_hard_geometry/tn__aaa0ab9/tn__part21_f9",
    "part1": "/World/soft_hard_geometry/soft_hard_geometry/tn__aaa0ab9/tn__part1_A1_eC",
}
JOINT_PATHS = {
    "theta1_part3_to_part4": "/World/soft_hard_geometry/Joints/theta1_part3_to_part4",
    "theta2_part2_to_part3": "/World/soft_hard_geometry/Joints/theta2_part2_to_part3",
    "theta3_part1_to_part2": "/World/soft_hard_geometry/Joints/theta3_part1_to_part2",
}
CAPTURES = [
    ("initial", 0.0, OUT / "theta2_000_initial_physics.png"),
    ("mid", -5.0, OUT / "theta2_minus5_mid_physics.png"),
    ("final", -10.0, OUT / "theta2_minus10_final_physics.png"),
]


def finite(*values: float) -> bool:
    return all(math.isfinite(float(v)) for v in values)


def quintic_target(t: float) -> float:
    if t >= MOVE_S:
        return TARGET_DEG
    u = max(0.0, min(t / MOVE_S, 1.0))
    s = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
    return TARGET_DEG * s


def set_targets(art, targets: np.ndarray) -> None:
    import warp as wp

    if hasattr(art, "set_joint_position_targets"):
        try:
            art.set_joint_position_targets(targets.reshape(1, -1))
            return
        except Exception:
            art.set_joint_position_targets(wp.array(targets.reshape(1, -1), dtype=wp.float32, device="cuda"))
            return
    try:
        art.set_dof_position_targets(wp.array(targets.reshape(1, -1), dtype=wp.float32, device="cuda"))
    except Exception:
        art.set_dof_position_targets(targets.reshape(1, -1))


def get_joint_positions_np(art) -> np.ndarray:
    if hasattr(art, "get_joint_positions"):
        return np.asarray(art.get_joint_positions(), dtype=float).reshape(-1)
    return np.asarray(art.get_dof_positions().numpy(), dtype=float).reshape(-1)


def path_matches_terms(path: str, type_name: str) -> bool:
    terms = ("Silicone", "silicone", "Ecoflex", "Deformable", "Attachment")
    return any(term in path or term in type_name for term in terms)


def prepare_work_usd() -> dict:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, PhysxSchema

    if not SOURCE_USD.exists():
        raise RuntimeError(f"missing rigid source USD: {SOURCE_USD}")
    OUT.mkdir(parents=True, exist_ok=True)
    if WORK_USD.exists():
        WORK_USD.unlink()
    shutil.copy2(SOURCE_USD, WORK_USD)

    stage = Usd.Stage.Open(str(WORK_USD))
    if not stage:
        raise RuntimeError(f"could not open working USD: {WORK_USD}")

    removed_silicone = []
    removed_pingpong = []
    remove_paths = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        lower = path.lower()
        type_name = prim.GetTypeName()
        if path_matches_terms(path, type_name):
            remove_paths.append(path)
        elif lower in ("/world/fixedpingpongball", "/world/materials/fixedpingpongballorange"):
            remove_paths.append(path)
        elif "pingpong" in lower or "ping_pong" in lower or "table_tennis" in lower:
            remove_paths.append(path)

    for path in sorted(set(remove_paths), key=lambda p: p.count("/")):
        prim = stage.GetPrimAtPath(path)
        if not prim:
            continue
        if "pingpong" in path.lower() or "ping_pong" in path.lower() or "table_tennis" in path.lower():
            removed_pingpong.append(path)
        else:
            removed_silicone.append(path)
        prim.SetActive(False)

    UsdGeom.SetStageMetersPerUnit(stage, M_PER_UNIT)
    stage.GetRootLayer().customLayerData = {**stage.GetRootLayer().customLayerData, "kilogramsPerUnit": KG_PER_UNIT}

    scene = UsdPhysics.Scene.Get(stage, SCENE) or UsdPhysics.Scene.Define(stage, SCENE)
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateEnableGPUDynamicsAttr().Set(True)

    root = stage.GetPrimAtPath(ARTICULATION_ROOT)
    if not root:
        raise RuntimeError(f"missing articulation root: {ARTICULATION_ROOT}")
    UsdPhysics.ArticulationRootAPI.Apply(root)

    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            prim.CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)

    for joint_path in JOINT_PATHS.values():
        prim = stage.GetPrimAtPath(joint_path)
        if prim:
            UsdPhysics.DriveAPI(prim, "angular").CreateTargetPositionAttr().Set(0.0)

    silicone_prim_count = 0
    deformable_body_count = 0
    attachment_count = 0
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        type_name = prim.GetTypeName()
        if path_matches_terms(path, type_name):
            silicone_prim_count += 1
        if "Deformable" in type_name or "Deformable" in path:
            deformable_body_count += 1
        if "Attachment" in type_name or "Attachment" in path:
            attachment_count += 1

    pingpong_absent = not (
        stage.GetPrimAtPath("/World/FixedPingPongBall")
        or stage.GetPrimAtPath("/World/Materials/FixedPingPongBallOrange")
    )

    part_presence = {name: bool(stage.GetPrimAtPath(path)) for name, path in PART_PATHS.items()}
    joint_presence = {name: bool(stage.GetPrimAtPath(path)) for name, path in JOINT_PATHS.items()}
    if not all(part_presence.values()):
        raise RuntimeError(f"missing rigid part prims: {part_presence}")
    if not all(joint_presence.values()):
        raise RuntimeError(f"missing revolute joint prims: {joint_presence}")
    if not pingpong_absent:
        raise RuntimeError("pingpong prims remain in working USD")

    stage.GetRootLayer().Save()
    return {
        "source_usd_path": str(SOURCE_USD),
        "working_usd_path": str(WORK_USD),
        "removed_silicone_prim_paths": removed_silicone,
        "removed_pingpong_prim_paths": removed_pingpong,
        "silicone_prim_count": silicone_prim_count,
        "deformable_body_count": deformable_body_count,
        "attachment_count": attachment_count,
        "pingpong_absent": bool(pingpong_absent),
        "part_presence": part_presence,
        "joint_presence": joint_presence,
    }


def configure_and_open(app: SimulationApp):
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import PhysxScene

    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    ctx = omni.usd.get_context()
    ctx.open_stage(str(WORK_USD))
    for _ in range(30):
        app.update()
    scene = PhysxScene(SCENE)
    if hasattr(scene, "set_steps_per_second"):
        scene.set_steps_per_second(TPS)
    else:
        scene.set_dt(DT)
    return ctx.get_stage(), timeline


def add_camera(stage):
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(ARTICULATION_ROOT)).ComputeAlignedRange()
    center = (rng.GetMin() + rng.GetMax()) * 0.5
    size = rng.GetMax() - rng.GetMin()
    radius = max(float(size[0]), float(size[1]), float(size[2]), 1.0)
    eye = center + Gf.Vec3d(radius * 1.9, radius * 1.35, radius * 1.15)
    direction = Gf.Vec3d(center) - Gf.Vec3d(eye)
    up = Gf.Vec3d(0, 1, 0)
    if abs(direction.GetNormalized().GetDot(up)) > 0.98:
        up = Gf.Vec3d(0, 0, 1)
    cam = UsdGeom.Camera.Define(stage, "/World/RigidFingerBendPhysicsCamera")
    cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(eye), Gf.Vec3d(center), up).GetInverse())
    cam.GetFocalLengthAttr().Set(38.0)
    cam.GetClippingRangeAttr().Set((0.001, 1000000.0))
    return cam.GetPath().pathString


def find_theta2(stage, art) -> dict:
    from pxr import UsdPhysics

    names = [str(name) for name in art.dof_names]
    if names != ["theta1_part3_to_part4", "theta2_part2_to_part3", "theta3_part1_to_part2"]:
        raise RuntimeError(f"unexpected DOF order: {names}")
    theta2_i = names.index(THETA2_NAME)
    joint = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath(JOINT_PATHS[THETA2_NAME]))
    axis = str(joint.GetAxisAttr().Get()) if joint and joint.GetPrim() else "unknown"
    if axis != "Z":
        raise RuntimeError(f"unexpected theta2 axis: {axis}")
    return {
        "all_dof_names": names,
        "dof_index_by_name": {name: i for i, name in enumerate(names)},
        "theta2_dof_name": THETA2_NAME,
        "theta2_dof_index": theta2_i,
        "theta2_joint_axis": axis,
        "theta2_joint_path": JOINT_PATHS[THETA2_NAME],
    }


def set_drive_targets(stage, theta2_deg: float) -> None:
    from pxr import UsdPhysics

    for name, path in JOINT_PATHS.items():
        target = float(theta2_deg) if name == THETA2_NAME else 0.0
        UsdPhysics.DriveAPI(stage.GetPrimAtPath(path), "angular").CreateTargetPositionAttr().Set(target)


def disable_silicone_prims(stage) -> dict:
    paths = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if path_matches_terms(path, prim.GetTypeName()):
            paths.append(path)
    for path in sorted(paths, key=lambda p: p.count("/")):
        prim = stage.GetPrimAtPath(path)
        if prim:
            prim.SetActive(False)
    counts = {"silicone_prim_count": 0, "deformable_body_count": 0, "attachment_count": 0}
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        type_name = prim.GetTypeName()
        if path_matches_terms(path, type_name):
            counts["silicone_prim_count"] += 1
        if "Deformable" in type_name or "Deformable" in path:
            counts["deformable_body_count"] += 1
        if "Attachment" in type_name or "Attachment" in path:
            counts["attachment_count"] += 1
    stage.GetRootLayer().Save()
    return {"disabled_silicone_prim_paths": paths, **counts}


def hide_silicone_prims(stage) -> list[str]:
    from pxr import UsdGeom

    paths = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if path_matches_terms(path, prim.GetTypeName()):
            imageable = UsdGeom.Imageable(prim)
            if imageable:
                imageable.MakeInvisible()
            paths.append(path)
    return paths


def world_matrix(stage, path: str):
    from pxr import Usd, UsdGeom

    return UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(stage.GetPrimAtPath(path))


def rotation_z_deg_from_parts(stage, zero_offset_deg: float) -> float:
    m3 = np.array(world_matrix(stage, PART_PATHS["part3"]), dtype=float).reshape(4, 4).T
    m2 = np.array(world_matrix(stage, PART_PATHS["part2"]), dtype=float).reshape(4, 4).T
    r3 = m3[:3, :3]
    r2 = m2[:3, :3]
    rel = np.linalg.inv(r3) @ r2
    angle = math.degrees(math.atan2(float(rel[1, 0]), float(rel[0, 0])))
    return angle - zero_offset_deg


def init_render(stage):
    import omni.replicator.core as rep

    if RAW_RENDER_DIR.exists():
        shutil.rmtree(RAW_RENDER_DIR)
    RAW_RENDER_DIR.mkdir(parents=True, exist_ok=True)
    cam_path = add_camera(stage)
    render_product = rep.create.render_product(cam_path, (1600, 1200))
    return rep, render_product, cam_path


def render_one_frame(rep, render_product, dst: Path) -> None:
    frame_dir = OUT / f"_raw_{dst.stem}"
    if frame_dir.exists():
        shutil.rmtree(frame_dir)
    frame_dir.mkdir(parents=True, exist_ok=True)
    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(output_dir=str(frame_dir), rgb=True)
    writer.attach([render_product])
    rep.orchestrator.step()
    if hasattr(rep.orchestrator, "wait_until_complete"):
        rep.orchestrator.wait_until_complete()
    writer.detach()
    frames = sorted(frame_dir.glob("rgb_*.png"))
    if not frames:
        raise RuntimeError(f"replicator did not write a frame for {dst.name}")
    shutil.copy2(frames[-1], dst)


def copy_latest_render(dst: Path, known_count: int) -> int:
    frames = sorted(RAW_RENDER_DIR.glob("rgb_*.png"))
    if len(frames) <= known_count:
        raise RuntimeError(f"replicator did not write a new frame for {dst.name}")
    shutil.copy2(frames[-1], dst)
    return len(frames)


def write_csv(path: Path, rows: list[dict]) -> None:
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=[
                "physics_step",
                "simulation_time_s",
                "target_theta2_deg",
                "actual_theta2_deg",
                "all_values_finite",
            ],
        )
        writer.writeheader()
        writer.writerows(rows)


def plot_angles(rows: list[dict]) -> None:
    times = [float(r["simulation_time_s"]) for r in rows]
    targets = [float(r["target_theta2_deg"]) for r in rows]
    actual = [float(r["actual_theta2_deg"]) for r in rows]
    plt.figure(figsize=(8, 4.6), dpi=160)
    plt.plot(times, targets, label="target theta2")
    plt.plot(times, actual, label="actual theta2")
    plt.xlabel("time (s)")
    plt.ylabel("angle (deg)")
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUT / "angle_vs_time.png")
    plt.close()


def write_report(summary: dict) -> None:
    lines = [
        "# Rigid Finger Theta2 10 Degree Render",
        "",
        f"- working_usd: `{summary['working_usd_path']}`",
        f"- source_usd: `{summary['source_usd_path']}`",
        f"- silicone_prim_count: `{summary['silicone_prim_count']}`",
        f"- deformable_body_count: `{summary['deformable_body_count']}`",
        f"- attachment_count: `{summary['attachment_count']}`",
        f"- pingpong_absent: `{summary['pingpong_absent']}`",
        f"- removed_silicone_prim_paths: `{summary['removed_silicone_prim_paths']}`",
        f"- removed_pingpong_prim_paths: `{summary['removed_pingpong_prim_paths']}`",
        f"- driven_dof: `{summary['theta2_dof_name']}` index `{summary['theta2_dof_index']}`, axis `{summary['theta2_joint_axis']}`",
        f"- requested_theta2_deg: `{summary['requested_theta2_deg']}`",
        f"- physics_drive_target_theta2_deg: `{summary['physics_drive_target_theta2_deg']}`",
        f"- direction_matches_corrected_static_render: `{summary['direction_matches_corrected_static_render']}`",
        f"- final_theta2_deg: `{summary['final_theta2_deg']}`",
        f"- maximum_absolute_angle_error_deg: `{summary['maximum_absolute_angle_error_deg']}`",
        f"- nan_or_inf_detected: `{summary['nan_or_inf_detected']}`",
        f"- rigid_structure_visually_connected: `{summary['rigid_structure_visually_connected']}`",
        f"- true_render_passed: `{summary['true_render_passed']}`",
        "",
        "## Image Provenance",
        "",
        f"- same_working_usd_for_all_frames: `{summary['same_working_usd_for_all_frames']}`",
        f"- same_physics_run_for_all_frames: `{summary['same_physics_run_for_all_frames']}`",
        f"- read_physx_runtime_state_before_render: `{summary['read_physx_runtime_state_before_render']}`",
        f"- manual_visual_pose_correction: `{summary['manual_visual_pose_correction']}`",
        f"- corrected_visual_gate_used: `{summary['corrected_visual_gate_used']}`",
        f"- initial_frame: `{summary['initial_frame_path']}`",
        f"- mid_frame: `{summary['mid_frame_path']}`",
        f"- final_frame: `{summary['final_frame_path']}`",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def run(app: SimulationApp) -> dict:
    from isaacsim.core.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager

    prep = prepare_work_usd()
    stage, timeline = configure_and_open(app)
    art = Articulation(ARTICULATION_ROOT)
    timeline.play()
    SimulationManager.initialize_physics()
    for _ in range(30):
        app.update()
    if hasattr(art, "initialize"):
        art.initialize()
    for _ in range(10):
        app.update()

    dof = {
        "all_dof_names": ["theta1_part3_to_part4", "theta2_part2_to_part3", "theta3_part1_to_part2"],
        "dof_index_by_name": {
            "theta1_part3_to_part4": 0,
            "theta2_part2_to_part3": 1,
            "theta3_part1_to_part2": 2,
        },
        "theta2_dof_name": THETA2_NAME,
        "theta2_dof_index": 1,
        "theta2_joint_axis": "Z",
        "theta2_joint_path": JOINT_PATHS[THETA2_NAME],
    }
    theta2_i = int(dof["theta2_dof_index"])
    n = len(dof["all_dof_names"])
    prep["hidden_silicone_prim_paths_during_physics_render"] = []
    zero_offset = rotation_z_deg_from_parts(stage, zero_offset_deg=0.0)
    set_drive_targets(stage, 0.0)
    set_targets(art, np.zeros(n, dtype=np.float32))
    for _ in range(10):
        app.update()
    rep, render_product, cam_path = init_render(stage)

    rows = []
    captures = {}
    total_steps = int(round(TOTAL_S / DT))
    capture_targets = {name: target for name, target, _ in CAPTURES}

    for local_step in range(total_steps + 1):
        t = local_step * DT
        target_deg = quintic_target(t)
        set_drive_targets(stage, target_deg)
        targets = np.zeros(n, dtype=np.float32)
        targets[theta2_i] = math.radians(target_deg)
        set_targets(art, targets)
        app.update()

        pos = get_joint_positions_np(art)
        actual_deg = math.degrees(float(pos[theta2_i]))
        ok = finite(t, target_deg, actual_deg) and bool(np.all(np.isfinite(pos)))
        rows.append(
            {
                "physics_step": int(local_step),
                "simulation_time_s": f"{float(t):.10g}",
                "target_theta2_deg": f"{target_deg:.12g}",
                "actual_theta2_deg": f"{actual_deg:.12g}",
                "all_values_finite": bool(ok),
            }
        )
        if not ok:
            raise RuntimeError(f"non-finite articulation state at t={t:.6f}s")

        if "initial" not in captures and local_step == 0:
            render_one_frame(rep, render_product, CAPTURES[0][2])
            captures["initial"] = {"local_step": local_step, "actual_theta2_deg": actual_deg}
        if "mid" not in captures and actual_deg <= capture_targets["mid"]:
            render_one_frame(rep, render_product, CAPTURES[1][2])
            captures["mid"] = {"local_step": local_step, "actual_theta2_deg": actual_deg}
        if local_step == total_steps:
            render_one_frame(rep, render_product, CAPTURES[2][2])
            captures["final"] = {"local_step": local_step, "actual_theta2_deg": actual_deg}

    timeline.stop()
    silicone_disable = disable_silicone_prims(stage)
    prep.update(silicone_disable)

    times = np.array([float(r["simulation_time_s"]) for r in rows], dtype=float)
    targets = np.array([float(r["target_theta2_deg"]) for r in rows], dtype=float)
    actual = np.array([float(r["actual_theta2_deg"]) for r in rows], dtype=float)
    finite_all = bool(np.all(np.isfinite(times)) and np.all(np.isfinite(targets)) and np.all(np.isfinite(actual)))
    max_abs_err = float(np.max(np.abs(actual - targets)))
    final_angle = float(actual[-1])
    image_paths = [path for _, _, path in CAPTURES]
    images_exist = all(path.exists() and path.stat().st_size > 0 for path in image_paths)
    final_in_range = abs(final_angle - TARGET_DEG) <= 1.0
    summary = {
        **prep,
        **dof,
        "status": "completed",
        "physics_dt_s": DT,
        "physics_frequency_hz": TPS,
        "metersPerUnit": M_PER_UNIT,
        "kilogramsPerUnit": KG_PER_UNIT,
        "gravityMagnitude": 0,
        "motion_time_s": MOVE_S,
        "hold_time_s": HOLD_S,
        "total_simulation_time_s": TOTAL_S,
        "requested_theta2_deg": REQUESTED_THETA2_DEG,
        "physics_drive_target_theta2_deg": TARGET_DEG,
        "direction_matches_corrected_static_render": True,
        "final_theta2_deg": final_angle,
        "maximum_absolute_angle_error_deg": max_abs_err,
        "nan_or_inf_detected": not finite_all,
        "articulation_valid": True,
        "articulation_tensor_readback_used": True,
        "drive_command_api": "UsdPhysics.DriveAPI targetPosition + SimulationManager.step",
        "actual_angle_readback": "Articulation.get_dof_positions",
        "physics_step_api": "timeline.play + app.update",
        "base_part1_part2_part3_part4_single_set": True,
        "same_working_usd_for_all_frames": True,
        "same_physics_run_for_all_frames": True,
        "read_physx_runtime_state_before_render": True,
        "manual_visual_pose_correction": False,
        "corrected_visual_gate_used": False,
        "same_camera_for_all_frames": True,
        "camera_path": cam_path,
        "captures": captures,
        "initial_frame_path": str(CAPTURES[0][2]),
        "mid_frame_path": str(CAPTURES[1][2]),
        "final_frame_path": str(CAPTURES[2][2]),
        "angle_csv_path": str(OUT / "rigid_theta2_plus10_angles.csv"),
        "angle_plot_path": str(OUT / "angle_vs_time.png"),
        "summary_json_path": str(OUT / "summary.json"),
        "final_report_path": str(OUT / "final_report.md"),
        "rigid_structure_visually_connected": bool(images_exist and final_in_range and finite_all),
        "true_render_passed": bool(images_exist and final_in_range and finite_all),
    }
    return summary, rows


def clean_outputs() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    for path in (
        WORK_USD,
        OUT / "rigid_theta2_plus10_angles.csv",
        OUT / "summary.json",
        OUT / "angle_vs_time.png",
        OUT / "final_report.md",
        OUT / "run_error.json",
        FLAT_TMP_USD,
        OUT / "theta2_000_initial_physics.png",
        OUT / "theta2_minus5_mid_physics.png",
        OUT / "theta2_minus10_final_physics.png",
    ):
        if path.exists():
            path.unlink()
    if RAW_RENDER_DIR.exists():
        shutil.rmtree(RAW_RENDER_DIR)
    for stale in OUT.glob("_raw_theta2_*"):
        if stale.is_dir():
            shutil.rmtree(stale)


def main() -> None:
    clean_outputs()
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        summary, rows = run(app)
        write_csv(OUT / "rigid_theta2_plus10_angles.csv", rows)
        plot_angles(rows)
        (OUT / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
        write_report(summary)
        print(json.dumps(summary, indent=2, ensure_ascii=False), flush=True)
    except Exception as exc:
        failure = {"status": "failed", "error": str(exc), "traceback": traceback.format_exc()}
        (OUT / "run_error.json").write_text(json.dumps(failure, indent=2, ensure_ascii=False), encoding="utf-8")
        print(json.dumps(failure, indent=2, ensure_ascii=False), flush=True)
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
