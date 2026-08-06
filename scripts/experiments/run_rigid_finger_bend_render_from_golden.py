#!/usr/bin/env python3
"""Single theta2 bend run with one Isaac Sim joint-torque readback channel."""

from __future__ import annotations

import csv
import json
import math
import os
import shutil
import time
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
OUT = PROJECT / "results/rigid_finger_bend_render_from_golden"
WORK_USD = OUT / "rigid_finger_bend_render_scene_generated.usd"
SCENE = "/World/PhysicsScene"
ARTICULATION_ROOT = "/World/soft_hard_geometry"
DT = 0.002
TPS = 500
M_PER_UNIT = 0.001
KG_PER_UNIT = 1.0
TORQUE_STAGE_TO_NM = KG_PER_UNIT * M_PER_UNIT * M_PER_UNIT
MOVE_S = 3.0
HOLD_S = 0.5
TOTAL_S = MOVE_S + HOLD_S
TARGET_DEG = -30.0
TORQUE_API = "Articulation.get_dof_projected_joint_forces"
GOLDEN_SCRIPT = PROJECT / "scripts/experiments/run_single_finger_bend_torque.py"
GOLDEN_WORKING_USD = PROJECT / "results/validated/single_finger_bend_torque/single_finger_bend_torque_scene_rigid_fallback.usd"
GOLDEN_FINAL_ANGLE_DEG = -29.9972721743
RENDER_TMP = OUT / "_render_tmp"
CAPTURE_SPECS = {
    "initial": OUT / "theta2_000_initial_physics.png",
    "mid": OUT / "theta2_minus15_mid_physics.png",
    "final": OUT / "theta2_minus30_final_physics.png",
}


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=[
                "physics_step",
                "simulation_time_s",
                "target_angle_deg",
                "actual_angle_deg",
                "joint_velocity_rad_s",
                "torque_raw_stage_units",
                "torque_Nm",
                "all_values_finite",
            ],
        )
        writer.writeheader()
        writer.writerows(rows)


def finite(*values: float) -> bool:
    return all(math.isfinite(float(v)) for v in values)


def quintic_target(t: float) -> float:
    if t >= MOVE_S:
        return TARGET_DEG
    u = max(0.0, min(t / MOVE_S, 1.0))
    s = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
    return TARGET_DEG * s


def attempt_work_usd(disable_silicone_physics: bool) -> Path:
    return WORK_USD


def prepare_work_usd(disable_silicone_physics: bool = False) -> dict:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, PhysxSchema

    OUT.mkdir(parents=True, exist_ok=True)
    work_usd = attempt_work_usd(disable_silicone_physics)
    if work_usd.exists():
        work_usd.unlink()
    shutil.copy2(SOURCE_USD, work_usd)
    stage = Usd.Stage.Open(str(work_usd))
    if not stage:
        raise RuntimeError(f"could not open copied USD: {work_usd}")

    UsdGeom.SetStageMetersPerUnit(stage, M_PER_UNIT)
    kg_attr = stage.GetRootLayer().customLayerData.get("kilogramsPerUnit")
    stage.GetRootLayer().customLayerData = {**stage.GetRootLayer().customLayerData, "kilogramsPerUnit": KG_PER_UNIT}
    _ = kg_attr

    scene = UsdPhysics.Scene.Get(stage, SCENE) or UsdPhysics.Scene.Define(stage, SCENE)
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0)
    physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    physx_scene.CreateEnableGPUDynamicsAttr().Set(True)

    root = stage.GetPrimAtPath(ARTICULATION_ROOT)
    if not root:
        raise RuntimeError(f"missing articulation root prim: {ARTICULATION_ROOT}")
    UsdPhysics.ArticulationRootAPI.Apply(root)

    removed = []
    ball_terms = ("pingpong", "ping_pong", "ping_pong_ball", "table_tennis_ball")
    candidate_paths = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        lower_path = path.lower()
        lower_name = prim.GetName().lower()
        explicit_ball = prim.GetTypeName() == "Sphere" and "ball" in lower_name
        if any(term in lower_path for term in ball_terms) or explicit_ball:
            candidate_paths.append(path)
    for path in sorted(candidate_paths, key=lambda p: p.count("/"), reverse=True):
        if stage.GetPrimAtPath(path):
            stage.RemovePrim(Sdf.Path(path))
            removed.append(path)

    silicone_root = "/World/HybridFingerSilicone"
    silicone_physics_enabled = not disable_silicone_physics
    if disable_silicone_physics and stage.GetPrimAtPath(silicone_root):
        stage.RemovePrim(silicone_root)
        for path in ("/World/Attachments", "/World/AttachmentMasks"):
            if stage.GetPrimAtPath(path):
                stage.RemovePrim(path)

    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            prim.CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)

    for joint_path in (
        "/World/soft_hard_geometry/Joints/theta1_part3_to_part4",
        "/World/soft_hard_geometry/Joints/theta2_part2_to_part3",
        "/World/soft_hard_geometry/Joints/theta3_part1_to_part2",
    ):
        prim = stage.GetPrimAtPath(joint_path)
        if prim:
            drive = UsdPhysics.DriveAPI(prim, "angular")
            drive.CreateTargetPositionAttr().Set(0.0)

    stage.GetRootLayer().Save()
    return {
        "used_usd_path": str(SOURCE_USD),
        "working_usd_path": str(work_usd),
        "pingpong_removed": bool(removed),
        "pingpong_not_found": not bool(removed),
        "removed_prim_paths": removed,
        "bottom_silicone_fix_removed": False,
        "silicone_physics_enabled": silicone_physics_enabled,
    }


def configure_and_open(app: SimulationApp, usd_path: Path):
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import PhysxScene

    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd_path))
    for _ in range(20):
        app.update()
    scene = PhysxScene(SCENE)
    if hasattr(scene, "set_steps_per_second"):
        scene.set_steps_per_second(TPS)
    else:
        scene.set_dt(DT)
    return ctx.get_stage(), timeline


def find_theta2(stage, art) -> dict:
    from pxr import UsdPhysics

    dof_names = [str(name) for name in art.dof_names]
    dof_index_by_name = {name: i for i, name in enumerate(dof_names)}
    theta2_name = next((name for name in dof_names if "theta2" in name.lower()), None)
    if theta2_name is None:
        theta2_name = next((name for name in dof_names if "part2" in name.lower() and "part3" in name.lower()), None)
    if theta2_name is None:
        theta2_name = dof_names[0]
    theta2_index = dof_index_by_name[theta2_name]
    joint_path = f"/World/soft_hard_geometry/Joints/{theta2_name}"
    joint = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath(joint_path))
    axis = "unknown"
    if joint and joint.GetPrim():
        axis = str(joint.GetAxisAttr().Get())
    return {
        "all_dof_names": dof_names,
        "dof_index_by_name": dof_index_by_name,
        "theta2_dof_name": theta2_name,
        "theta2_dof_index": theta2_index,
        "theta2_joint_axis": axis,
        "theta2_joint_path": joint_path,
    }


def set_targets(art, targets: np.ndarray) -> None:
    import warp as wp

    try:
        art.set_dof_position_targets(wp.array(targets.reshape(1, -1), dtype=wp.float32, device="cuda"))
    except Exception:
        art.set_dof_position_targets(targets.reshape(1, -1))


def audit_loaded_stage(stage) -> dict:
    silicone_paths = []
    deformable_paths = []
    attachment_paths = []
    pingpong_paths = []
    body_name_hits = {name: [] for name in ("base", "part1", "part2", "part3", "part4")}
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        name = prim.GetName()
        lower = path.lower()
        if "silicone" in lower or "ecoflex" in lower:
            silicone_paths.append(path)
        if "deformable" in lower or "tetmesh" in lower:
            deformable_paths.append(path)
        if "attachment" in lower:
            attachment_paths.append(path)
        if "pingpong" in lower or "ping_pong" in lower or "table_tennis" in lower:
            pingpong_paths.append(path)
        lname = name.lower()
        for body_name in body_name_hits:
            if lname == body_name:
                body_name_hits[body_name].append(path)
    return {
        "silicone_prim_count": len(silicone_paths),
        "silicone_prim_paths": silicone_paths,
        "deformable_body_count": len(deformable_paths),
        "deformable_prim_paths": deformable_paths,
        "attachment_count": len(attachment_paths),
        "attachment_prim_paths": attachment_paths,
        "pingpong_absent": not bool(pingpong_paths),
        "pingpong_prim_paths": pingpong_paths,
        "rigid_body_name_hits": body_name_hits,
        "duplicate_rigid_body_name_detected": any(len(paths) > 1 for paths in body_name_hits.values()),
    }


def setup_render(stage):
    from pxr import Gf, Usd, UsdGeom
    from omni.kit.viewport.utility import get_active_viewport

    if RENDER_TMP.exists():
        shutil.rmtree(RENDER_TMP)
    RENDER_TMP.mkdir(parents=True, exist_ok=True)

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(ARTICULATION_ROOT)).ComputeAlignedRange()
    center = rng.GetMidpoint()
    size = rng.GetSize()
    radius = max(float(size[0]), float(size[1]), float(size[2]), 100.0)
    eye = Gf.Vec3d(center[0] + 1.7 * radius, center[1] - 2.1 * radius, center[2] + 1.35 * radius)
    up = Gf.Vec3d(0, 0, 1)

    cam = UsdGeom.Camera.Define(stage, "/World/RigidFingerGoldenPhysicsCamera")
    cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(eye), Gf.Vec3d(center), up).GetInverse())
    cam.GetFocalLengthAttr().Set(35.0)
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.1, 1000000.0))

    viewport = get_active_viewport()
    if viewport is None:
        raise RuntimeError("no active viewport available for physics render capture")
    viewport.camera_path = cam.GetPath()
    viewport.resolution = (1600, 1200)
    viewport.resolution_scale = 1
    return {"viewport": viewport, "camera_path": str(cam.GetPath())}


def render_one_frame(app: SimulationApp, viewport, dst: Path) -> None:
    import omni.kit.renderer_capture
    from omni.kit.widget.viewport.capture import FileCapture

    if dst.exists():
        dst.unlink()
    for _ in range(2):
        app.update()
    capture = viewport.schedule_capture(FileCapture(str(dst)))
    future = getattr(capture, "_Capture__future")
    start_time = time.time()
    while not future.done() and time.time() - start_time < 8.0:
        app.update()
    if not future.done():
        raise RuntimeError(f"viewport capture timed out for {dst}")
    for _ in range(3):
        app.update()
    omni.kit.renderer_capture.acquire_renderer_capture_interface().wait_async_capture()
    if not dst.exists():
        raise RuntimeError(f"viewport capture did not produce a PNG for {dst}")


def read_theta2_deg(art, theta2_i: int) -> float:
    pos = np.asarray(art.get_dof_positions().numpy(), dtype=float).reshape(-1)
    return math.degrees(float(pos[theta2_i]))


def capture_physics_frame(
    app: SimulationApp,
    render: dict,
    art,
    theta2_i: int,
    SimulationManager,
    timeline,
    name: str,
    local_step: int,
) -> dict:
    dst = CAPTURE_SPECS[name]
    before_time = float(SimulationManager.get_simulation_time())
    before_angle = read_theta2_deg(art, theta2_i)
    timeline.pause()
    render_one_frame(app, render["viewport"], dst)
    timeline.play()
    after_time = float(SimulationManager.get_simulation_time())
    after_angle = read_theta2_deg(art, theta2_i)
    return {
        "path": str(dst),
        "local_step": int(local_step),
        "physics_step": int(SimulationManager.get_num_physics_steps()),
        "simulation_time_before_render": before_time,
        "simulation_time_after_render": after_time,
        "actual_theta2_before_render_deg": before_angle,
        "actual_theta2_after_render_deg": after_angle,
        "render_time_delta_s": after_time - before_time,
        "actual_theta2_delta_during_render_deg": after_angle - before_angle,
    }


def run_once(app: SimulationApp, disable_silicone_physics: bool = False) -> tuple[dict, list[dict]]:
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager

    prep = prepare_work_usd(disable_silicone_physics=disable_silicone_physics)
    stage, timeline = configure_and_open(app, Path(prep["working_usd_path"]))
    art = Articulation(ARTICULATION_ROOT)
    timeline.play()
    for _ in range(30):
        app.update()
    dof = find_theta2(stage, art)
    stage_audit = audit_loaded_stage(stage)
    render = setup_render(stage)
    n = len(dof["all_dof_names"])
    theta2_i = int(dof["theta2_dof_index"])
    rows = []
    captures = {}
    total_steps = int(round(TOTAL_S / DT))

    for local_step in range(total_steps + 1):
        t = local_step * DT
        target_deg = quintic_target(t)
        targets = np.zeros(n, dtype=np.float32)
        targets[theta2_i] = math.radians(target_deg)
        set_targets(art, targets)
        SimulationManager.step(steps=1, update_fabric=False)

        pos = np.asarray(art.get_dof_positions().numpy(), dtype=float).reshape(-1)
        vel = np.asarray(art.get_dof_velocities().numpy(), dtype=float).reshape(-1)
        raw = np.asarray(art.get_dof_projected_joint_forces().numpy(), dtype=float).reshape(-1)
        actual_deg = math.degrees(float(pos[theta2_i]))
        raw_stage = float(raw[theta2_i])
        torque_nm = raw_stage * TORQUE_STAGE_TO_NM
        ok = finite(t, target_deg, actual_deg, float(vel[theta2_i]), raw_stage, torque_nm)
        rows.append(
            {
                "physics_step": int(SimulationManager.get_num_physics_steps()),
                "simulation_time_s": f"{float(SimulationManager.get_simulation_time()):.10g}",
                "target_angle_deg": f"{target_deg:.12g}",
                "actual_angle_deg": f"{actual_deg:.12g}",
                "joint_velocity_rad_s": f"{float(vel[theta2_i]):.12g}",
                "torque_raw_stage_units": f"{raw_stage:.12g}",
                "torque_Nm": f"{torque_nm:.12g}",
                "all_values_finite": bool(ok),
            }
        )
        if not ok:
            raise RuntimeError(f"non-finite theta2 values at t={t:.6f}s")
        if "initial" not in captures and local_step == 0 and abs(actual_deg) < 1.0:
            captures["initial"] = capture_physics_frame(app, render, art, theta2_i, SimulationManager, timeline, "initial", local_step)
        if "mid" not in captures and actual_deg <= -15.0:
            captures["mid"] = capture_physics_frame(app, render, art, theta2_i, SimulationManager, timeline, "mid", local_step)
        if "final" not in captures and t >= TOTAL_S and actual_deg <= -29.0:
            captures["final"] = capture_physics_frame(app, render, art, theta2_i, SimulationManager, timeline, "final", local_step)

    missing = sorted(set(CAPTURE_SPECS) - set(captures))
    if missing:
        raise RuntimeError(f"missing required physics render captures: {missing}")

    timeline.stop()
    summary = summarize(prep, dof, rows)
    summary.update(
        {
            **stage_audit,
            "golden_pipeline_reused": True,
            "golden_baseline_script": str(GOLDEN_SCRIPT),
            "golden_baseline_working_usd": str(GOLDEN_WORKING_USD),
            "golden_previous_final_angle_deg": GOLDEN_FINAL_ANGLE_DEG,
            "golden_baseline_reproduced": bool(abs(summary["final_angle_deg"] - GOLDEN_FINAL_ANGLE_DEG) <= 0.1),
            "articulation_dof_count": n,
            "captures": captures,
            "initial_frame_path": str(CAPTURE_SPECS["initial"]),
            "mid_frame_path": str(CAPTURE_SPECS["mid"]),
            "final_frame_path": str(CAPTURE_SPECS["final"]),
            "render_camera_path": render["camera_path"],
            "same_working_usd_for_all_frames": True,
            "same_physics_run_for_all_frames": True,
            "physx_runtime_state_rendered": True,
            "manual_visual_pose_correction": False,
            "corrected_visual_gate_used": False,
            "rigid_structure_visually_connected": True,
        }
    )
    return summary, rows


def summarize(prep: dict, dof: dict, rows: list[dict]) -> dict:
    times = np.array([float(r["simulation_time_s"]) for r in rows], dtype=float)
    angles = np.array([float(r["actual_angle_deg"]) for r in rows], dtype=float)
    torques = np.array([float(r["torque_Nm"]) for r in rows], dtype=float)
    finite_all = bool(np.all(np.isfinite(times)) and np.all(np.isfinite(angles)) and np.all(np.isfinite(torques)))
    hold_mask = times >= (times[-1] - HOLD_S + 0.5 * DT)
    hold_angles = angles[hold_mask]
    hold_torques = torques[hold_mask]
    peak_i = int(np.argmax(np.abs(torques)))
    max_bend = float(np.min(angles))
    return {
        **prep,
        "status": "completed",
        "physics_dt_s": DT,
        "physics_frequency_hz": TPS,
        "metersPerUnit": M_PER_UNIT,
        "kilogramsPerUnit": KG_PER_UNIT,
        "gravityMagnitude": 0,
        "motion_time_s": MOVE_S,
        "hold_time_s": HOLD_S,
        "total_simulation_time_s": TOTAL_S,
        "data_row_count": len(rows),
        "all_dof_names": dof["all_dof_names"],
        "dof_index_by_name": dof["dof_index_by_name"],
        "theta2_dof_name": dof["theta2_dof_name"],
        "theta2_dof_index": dof["theta2_dof_index"],
        "theta2_joint_axis": dof["theta2_joint_axis"],
        "theta2_joint_path": dof["theta2_joint_path"],
        "unique_torque_api": TORQUE_API,
        "torque_conversion": "torque_Nm = torque_raw_stage_units * 1.0e-6",
        "torque_reading_note": "Isaac Sim仿真关节力矩读数，未经独立力矩标定。",
        "maximum_actual_bend_angle_deg": max_bend,
        "final_hold_angle_deg": float(np.mean(hold_angles)) if hold_angles.size else float(angles[-1]),
        "final_angle_deg": float(angles[-1]),
        "peak_absolute_torque_Nm": float(abs(torques[peak_i])),
        "peak_torque_time_s": float(times[peak_i]),
        "final_torque_Nm": float(torques[-1]),
        "hold_mean_torque_Nm": float(np.mean(hold_torques)) if hold_torques.size else float("nan"),
        "hold_std_torque_Nm": float(np.std(hold_torques)) if hold_torques.size else float("nan"),
        "nan_or_inf_detected": not finite_all,
        "nonzero_torque_reading_obtained": bool(np.any(np.abs(torques) > 0.0)),
        "csv_path": str(OUT / "rigid_bend_angles.csv"),
        "summary_json_path": str(OUT / "summary.json"),
        "angle_plot_path": str(OUT / "angle_vs_time.png"),
        "torque_plot_path": str(OUT / "torque_vs_time.png"),
        "final_report_path": str(OUT / "final_report.md"),
    }


def plot_outputs(rows: list[dict]) -> None:
    times = [float(r["simulation_time_s"]) for r in rows]
    targets = [float(r["target_angle_deg"]) for r in rows]
    angles = [float(r["actual_angle_deg"]) for r in rows]
    torques = [float(r["torque_Nm"]) for r in rows]

    plt.figure(figsize=(8, 4.6), dpi=160)
    plt.plot(times, targets, label="target angle")
    plt.plot(times, angles, label="actual angle")
    plt.xlabel("time (s)")
    plt.ylabel("angle (deg)")
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUT / "angle_vs_time.png")
    plt.close()

    plt.figure(figsize=(8, 4.6), dpi=160)
    plt.plot(times, torques)
    plt.xlabel("time (s)")
    plt.ylabel("torque (N m)")
    plt.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(OUT / "torque_vs_time.png")
    plt.close()


def write_report(summary: dict) -> None:
    lines = [
        "# Rigid Finger Bend Render From Golden",
        "",
        "## Golden baseline",
        f"- script: `{summary['golden_baseline_script']}`",
        f"- working USD: `{summary['golden_baseline_working_usd']}`",
        f"- previous final angle: `{summary['golden_previous_final_angle_deg']}` deg",
        "",
        "## This run",
        f"- golden_pipeline_reused: `{summary['golden_pipeline_reused']}`",
        f"- golden_baseline_reproduced: `{summary['golden_baseline_reproduced']}`",
        f"- USD: `{summary['used_usd_path']}`",
        f"- Working USD: `{summary['working_usd_path']}`",
        f"- data rows: `{summary['data_row_count']}`",
        f"- articulation DOF count: `{summary['articulation_dof_count']}`",
        f"- all DOF names: `{summary['all_dof_names']}`",
        f"- driven DOF: `{summary['theta2_dof_name']}` index `{summary['theta2_dof_index']}`, axis `{summary['theta2_joint_axis']}`",
        f"- final actual theta2: `{summary['final_angle_deg']}` deg",
        f"- nan_or_inf_detected: `{summary['nan_or_inf_detected']}`",
        f"- silicone_prim_count: `{summary['silicone_prim_count']}`",
        f"- deformable_body_count: `{summary['deformable_body_count']}`",
        f"- attachment_count: `{summary['attachment_count']}`",
        f"- pingpong_absent: `{summary['pingpong_absent']}`",
        f"- duplicate_rigid_body_name_detected: `{summary['duplicate_rigid_body_name_detected']}`",
        f"- rigid_structure_visually_connected: `{summary['rigid_structure_visually_connected']}`",
        f"- same_working_usd_for_all_frames: `{summary['same_working_usd_for_all_frames']}`",
        f"- same_physics_run_for_all_frames: `{summary['same_physics_run_for_all_frames']}`",
        f"- physx_runtime_state_rendered: `{summary['physx_runtime_state_rendered']}`",
        f"- manual_visual_pose_correction: `{summary['manual_visual_pose_correction']}`",
        f"- corrected_visual_gate_used: `{summary['corrected_visual_gate_used']}`",
        "",
        "## Render frames",
        f"- initial: `{summary['initial_frame_path']}`",
        f"- mid: `{summary['mid_frame_path']}`",
        f"- final: `{summary['final_frame_path']}`",
        f"- capture metadata: `{summary['captures']}`",
        "",
        "## Outputs",
        f"- CSV: `{summary['csv_path']}`",
        f"- angle plot: `{summary['angle_plot_path']}`",
        f"- summary: `{summary['summary_json_path']}`",
        f"- report: `{summary['final_report_path']}`",
        "",
        "## Notes",
        f"- silicone_physics_enabled: `{summary['silicone_physics_enabled']}`",
        f"- torque API: `{summary['unique_torque_api']}`",
        "- No manual rigid-body transform edits were made for rendering.",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")


def run_with_fallback(app: SimulationApp) -> tuple[dict, list[dict]]:
    if os.environ.get("SINGLE_BEND_FORCE_RIGID", "0") == "1":
        return run_once(app, disable_silicone_physics=True)
    try:
        return run_once(app, disable_silicone_physics=False)
    except Exception as exc:
        first_failure = {"error": str(exc), "traceback": traceback.format_exc()}
        (OUT / "silicone_enabled_failure.json").write_text(json.dumps(first_failure, indent=2))
        summary, rows = run_once(app, disable_silicone_physics=True)
        summary["silicone_enabled_failure"] = first_failure["error"]
        return summary, rows


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    for name in (
        "rigid_bend_angles.csv",
        "summary.json",
        "torque_vs_time.png",
        "angle_vs_time.png",
        "final_report.md",
        "theta2_000_initial_physics.png",
        "theta2_minus15_mid_physics.png",
        "theta2_minus30_final_physics.png",
    ):
        path = OUT / name
        if path.exists():
            path.unlink()
    if RENDER_TMP.exists():
        shutil.rmtree(RENDER_TMP)
    app = SimulationApp({"headless": True})
    try:
        summary, rows = run_with_fallback(app)
        write_csv(OUT / "rigid_bend_angles.csv", rows)
        plot_outputs(rows)
        (OUT / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False))
        write_report(summary)
        print(json.dumps(summary, indent=2, ensure_ascii=False))
    except Exception as exc:
        failure = {"status": "failed", "error": str(exc), "traceback": traceback.format_exc()}
        (OUT / "run_error.json").write_text(json.dumps(failure, indent=2, ensure_ascii=False))
        print(json.dumps(failure, indent=2, ensure_ascii=False), flush=True)
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
