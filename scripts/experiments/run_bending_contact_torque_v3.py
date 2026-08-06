#!/usr/bin/env python3
"""v3 gated bending run with real physics dt readback and smooth trajectory."""

from __future__ import annotations

import csv
import json
import math
import os
import sys
import traceback
from pathlib import Path

import numpy as np
import yaml

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
BASE_CONFIG = PROJECT / "configs/bending_with_silicone_real_torque_v1.yaml"
ROOT = PROJECT / "results/contact_torque_v3"
PHYSICS_SCENE_PATH = "/World/PhysicsScene"
TARGET_JOINT = "theta2_part2_to_part3"
REQUESTED_DT = 0.002
TARGET_DEG = -30.0
TOTAL_TIME = 17.0


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def smoothstep5(u: float) -> tuple[float, float]:
    u = min(max(float(u), 0.0), 1.0)
    s = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
    ds = 30.0 * u**2 - 60.0 * u**3 + 30.0 * u**4
    return s, ds


def trajectory(t: float, target_rad: float = math.radians(TARGET_DEG)) -> tuple[str, float, float]:
    if t < 2.0:
        return "settle", 0.0, 0.0
    if t < 7.0:
        u = (t - 2.0) / 5.0
        s, ds = smoothstep5(u)
        return "bend", target_rad * s, target_rad * ds / 5.0
    if t < 10.0:
        return "hold_bent", target_rad, 0.0
    if t < 15.0:
        u = (t - 10.0) / 5.0
        s, ds = smoothstep5(u)
        return "return", target_rad * (1.0 - s), -target_rad * ds / 5.0
    return "hold_zero", 0.0, 0.0


def np1(tensor):
    arr = tensor.numpy()
    return np.array(arr[0] if getattr(arr, "ndim", 0) > 1 else arr, dtype=float).copy()


def safe_scalar(value):
    if value is None:
        return "unavailable"
    try:
        return f"{float(value):.12g}"
    except Exception:
        return "unavailable"


def configure_case_cfg(case: str):
    cfg = yaml.safe_load(BASE_CONFIG.read_text())
    cfg["output"]["usd"] = f"assets/hybrid_finger/usd/contact_torque_v3_{case}.usd"
    cfg["output"]["results_dir"] = f"results/contact_torque_v3/{case}"
    cfg["output"]["logs_dir"] = f"logs/contact_torque_v3/{case}"
    cfg["pingpong_ball"]["enabled"] = False
    cfg["simulation"]["gravity_enabled"] = False
    cfg["simulation"]["physics_dt"] = REQUESTED_DT
    cfg["simulation"]["settle_s"] = 2.0
    cfg["simulation"]["duration_s"] = 15.0
    cfg["drive"]["targets_deg"] = {
        "theta1_part3_to_part4": 0.0,
        "theta2_part2_to_part3": TARGET_DEG,
        "theta3_part1_to_part2": 0.0,
    }
    return cfg


def case_env(case: str) -> dict[str, str]:
    base = {
        "BENDING_REAL_TORQUE_RESULTS_DIR": f"results/contact_torque_v3/{case}",
        "BENDING_REAL_TORQUE_LOGS_DIR": f"logs/contact_torque_v3/{case}",
        "BENDING_REAL_TORQUE_TARGETS_DEG_JSON": json.dumps(
            {"theta1_part3_to_part4": 0.0, TARGET_JOINT: TARGET_DEG, "theta3_part1_to_part2": 0.0}
        ),
        "BENDING_REAL_TORQUE_CONTACT_OFFSET": "0.0001",
        "BENDING_REAL_TORQUE_REST_OFFSET": "0.0",
        "BENDING_REAL_TORQUE_USE_GPU_DYNAMICS": "1",
    }
    if case == "B0_hardware_only":
        base.update(
            {
                "BENDING_REAL_TORQUE_SKIP_SILICONE": "1",
                "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
                "BENDING_REAL_TORQUE_ENABLE_COLLIDERS": "0",
                "BENDING_REAL_TORQUE_CONTACT_ONLY": "0",
                "BENDING_REAL_TORQUE_COLLIDER_PARTS": "",
            }
        )
    elif case == "B1_silicone_no_coupling":
        base.update(
            {
                "BENDING_REAL_TORQUE_SKIP_SILICONE": "0",
                "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
                "BENDING_REAL_TORQUE_ENABLE_COLLIDERS": "0",
                "BENDING_REAL_TORQUE_CONTACT_ONLY": "0",
                "BENDING_REAL_TORQUE_COLLIDER_PARTS": "",
            }
        )
    elif case == "H00_root_attachment_part1_contact":
        base.update(
            {
                "BENDING_REAL_TORQUE_SKIP_SILICONE": "0",
                "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "0",
                "BENDING_REAL_TORQUE_CONTACT_ONLY": "0",
                "BENDING_REAL_TORQUE_ENABLE_COLLIDERS": "1",
                "BENDING_REAL_TORQUE_ALLOW_ATTACHMENTS_WITH_CONTACT": "1",
                "BENDING_REAL_TORQUE_INTERFACE_MODEL": "hybrid",
                "BENDING_REAL_TORQUE_ATTACHMENT_MODE": "auto_masked",
                "BENDING_REAL_TORQUE_ATTACH_PARTS": "base",
                "BENDING_REAL_TORQUE_COLLIDER_PARTS": "part1",
                "BENDING_REAL_TORQUE_COLLIDER_APPROX": "convexHull",
            }
        )
    else:
        raise RuntimeError(f"unknown v3 case: {case}")
    return base


def set_real_physics_dt(stage):
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager
    from pxr import PhysxSchema

    stage.SetTimeCodesPerSecond(1.0 / REQUESTED_DT)
    scene_prim = stage.GetPrimAtPath(PHYSICS_SCENE_PATH)
    physx_api = PhysxSchema.PhysxSceneAPI.Apply(scene_prim)
    physx_api.CreateTimeStepsPerSecondAttr().Set(1.0 / REQUESTED_DT)
    physx_scene = PhysxScene(PHYSICS_SCENE_PATH)
    physx_scene.set_dt(REQUESTED_DT)
    SimulationManager.set_default_physics_scene(PHYSICS_SCENE_PATH)
    SimulationManager.set_physics_sim_device(os.environ.get("BENDING_REAL_TORQUE_PHYSICS_DEVICE", "cuda:0"))
    SimulationManager.set_device(os.environ.get("BENDING_REAL_TORQUE_PHYSICS_DEVICE", "cuda:0"))
    SimulationManager.set_broadphase_type("GPU", physics_scene=PHYSICS_SCENE_PATH)
    SimulationManager.enable_gpu_dynamics(True, physics_scene=PHYSICS_SCENE_PATH)
    return {
        "requested_physics_dt": REQUESTED_DT,
        "runtime_physics_dt": float(SimulationManager.get_physics_dt(physics_scene=PHYSICS_SCENE_PATH)),
        "physics_steps_per_second": physx_api.GetTimeStepsPerSecondAttr().Get(),
        "timeline_timeCodesPerSecond": float(stage.GetTimeCodesPerSecond()),
        "render_dt": "unavailable",
    }


def drive_readback(stage, dof_names):
    from pxr import UsdPhysics

    out = {"theta2_dof_name": TARGET_JOINT, "theta2_dof_index": dof_names.index(TARGET_JOINT) if TARGET_JOINT in dof_names else None}
    for name in ("theta1_part3_to_part4", TARGET_JOINT, "theta3_part1_to_part2"):
        prim = stage.GetPrimAtPath(f"/World/soft_hard_geometry/Joints/{name}")
        drive = UsdPhysics.DriveAPI(prim, "angular")
        out[name] = {
            "drive_type": drive.GetTypeAttr().Get() if drive else None,
            "stiffness": drive.GetStiffnessAttr().Get() if drive else None,
            "damping": drive.GetDampingAttr().Get() if drive else None,
            "maxForce": drive.GetMaxForceAttr().Get() if drive else None,
            "targetPosition": drive.GetTargetPositionAttr().Get() if drive else None,
            "targetVelocity": drive.GetTargetVelocityAttr().Get() if drive else None,
            "effort_mode": "position_drive_force",
        }
    return out


def read_articulation(art):
    data = {
        "pos": np1(art.get_dof_positions()),
        "vel": np1(art.get_dof_velocities()),
        "projected": np1(art.get_dof_projected_joint_forces()),
        "effort": np1(art.get_dof_efforts()),
        "incoming": None,
        "incoming_error": None,
    }
    try:
        if hasattr(art, "get_measured_joint_forces"):
            data["incoming"] = np.array(art.get_measured_joint_forces().numpy(), dtype=float).copy()
        else:
            data["incoming_error"] = "Articulation.get_measured_joint_forces unavailable"
    except Exception as exc:
        data["incoming_error"] = str(exc)
    return data


def run_case(app, case: str) -> dict:
    import omni.physics.core
    import omni.timeline
    import omni.usd
    import warp as wp
    from isaacsim.core.experimental.prims import Articulation, DeformablePrim

    sys.path.insert(0, str(PROJECT / "scripts"))
    import run_bending_with_silicone_real_torque_v1 as v1

    out_dir = ROOT / case
    out_dir.mkdir(parents=True, exist_ok=True)
    cfg = configure_case_cfg(case)
    old_env = {key: os.environ.get(key) for key in case_env(case)}
    os.environ.update(case_env(case))
    try:
        usd_path, joint_info, _, _ = v1.create_stage(cfg)
    finally:
        for key, value in old_env.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value

    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd_path))
    for _ in range(60):
        app.update()
    stage = ctx.get_stage()
    timing = set_real_physics_dt(stage)
    stage.GetRootLayer().Save()

    art = Articulation("/World/soft_hard_geometry")
    deformable = None
    if case != "B0_hardware_only":
        try:
            deformable = DeformablePrim(cfg["parts"]["silicone_deformable"], deformable_type="volume")
        except Exception:
            deformable = None

    dof_names = list(art.dof_names)
    theta2_idx = dof_names.index(TARGET_JOINT)
    drive = drive_readback(stage, dof_names)
    (ROOT / "runtime_readbacks").mkdir(parents=True, exist_ok=True)
    (ROOT / "runtime_readbacks" / f"{case}_timing_readback.json").write_text(json.dumps(timing, indent=2))
    (ROOT / "runtime_readbacks" / f"{case}_drive_readback.json").write_text(json.dumps(drive, indent=2))
    if case == "B0_hardware_only":
        (ROOT / "runtime_timing_readback.json").write_text(json.dumps(timing, indent=2))
        (ROOT / "drive_readback.json").write_text(json.dumps(drive, indent=2))

    rows: list[dict] = []
    latest_desired = np.zeros(len(dof_names), dtype=np.float32)
    latest_cmd_vel = 0.0
    latest_phase = "preplay"
    last_time = None
    last_pos = None
    callback_errors = []

    def on_pre(step_size, context=None):
        nonlocal latest_desired, latest_cmd_vel, latest_phase
        t = float(omni.timeline.get_timeline_interface().get_current_time())
        phase, cmd, cmd_vel = trajectory(t)
        desired = np.zeros(len(dof_names), dtype=np.float32)
        desired[theta2_idx] = float(cmd)
        latest_desired = desired
        latest_cmd_vel = float(cmd_vel)
        latest_phase = phase
        try:
            art.set_dof_position_targets(wp.array(desired.reshape(1, -1), dtype=wp.float32, device="cuda"))
        except Exception:
            art.set_dof_position_targets(desired.reshape(1, -1))

    def on_post(step_size, context=None):
        nonlocal last_time, last_pos
        try:
            t = float(omni.timeline.get_timeline_interface().get_current_time())
            data = read_articulation(art)
            pos = data["pos"]
            vel = data["vel"]
            dt = float(step_size) if step_size else float(timing["runtime_physics_dt"])
            fd = "unavailable"
            if last_time is not None and last_pos is not None and abs(t - last_time) > 1e-12:
                fd = (float(pos[theta2_idx]) - float(last_pos)) / (t - last_time)
            incoming_vec = "unavailable"
            incoming_proj = "unavailable"
            if data["incoming"] is not None:
                incoming_vec = json.dumps(np.asarray(data["incoming"]).tolist())
                try:
                    # get_measured_joint_forces includes the incoming joint wrench of child links.
                    # For revolute Z joints, torque z is the projected candidate.
                    incoming_proj = float(np.asarray(data["incoming"])[0, theta2_idx + 1, 5])
                except Exception as exc:
                    incoming_proj = f"unavailable:{exc}"
            deformable_disp = "unavailable"
            deformable_speed = "unavailable"
            if deformable is not None:
                try:
                    nodal = deformable.get_nodal_positions()
                    current = np.asarray(nodal[0].numpy()[0], dtype=float)
                    rest = np.asarray(nodal[2].numpy()[0], dtype=float)
                    deformable_disp = float(np.max(np.linalg.norm(current - rest, axis=1)))
                except Exception:
                    deformable_disp = "unavailable"
            rows.append(
                {
                    "simulation_time_s": f"{t:.12g}",
                    "physics_step_index": len(rows),
                    "trajectory_phase": latest_phase,
                    "commanded_position_rad": f"{float(latest_desired[theta2_idx]):.12g}",
                    "commanded_velocity_rad_s": f"{latest_cmd_vel:.12g}",
                    "actual_position_rad": f"{float(pos[theta2_idx]):.12g}",
                    "actual_velocity_rad_s": f"{float(vel[theta2_idx]):.12g}",
                    "finite_difference_velocity_rad_s": safe_scalar(fd),
                    "position_error_rad": f"{float(pos[theta2_idx] - latest_desired[theta2_idx]):.12g}",
                    "measured_projected_joint_force_Nm": f"{float(data['projected'][theta2_idx]):.12g}",
                    "incoming_joint_torque_vector": incoming_vec,
                    "incoming_joint_torque_projected_to_theta2_axis": safe_scalar(incoming_proj)
                    if isinstance(incoming_proj, (float, int))
                    else incoming_proj,
                    "explicit_applied_effort_Nm": f"{float(data['effort'][theta2_idx]):.12g}",
                    "contact_impulse_part1_silicone": "unavailable",
                    "contact_impulse_base_silicone": "unavailable",
                    "deformable_max_node_displacement": safe_scalar(deformable_disp),
                    "deformable_max_node_speed": safe_scalar(deformable_speed),
                    "physics_callback_dt_s": f"{dt:.12g}",
                    "measurement_source": "post_physics_callback",
                }
            )
            last_time = t
            last_pos = float(pos[theta2_idx])
        except Exception as exc:
            callback_errors.append(str(exc))

    phys = omni.physics.core.get_physics_simulation_interface()
    pre_sub = phys.subscribe_physics_on_step_events(pre_step=True, order=0, on_update=on_pre)
    post_sub = phys.subscribe_physics_on_step_events(pre_step=False, order=0, on_update=on_post)
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    max_updates = int(TOTAL_TIME / REQUESTED_DT) + 2000
    while len(rows) < int(TOTAL_TIME / REQUESTED_DT) and not callback_errors and max_updates > 0:
        app.update()
        max_updates -= 1
    timeline.stop()
    pre_sub = None
    post_sub = None

    if callback_errors:
        raise RuntimeError(f"physics callback failed: {callback_errors[0]}")
    write_csv(out_dir / "joint_torque_timeseries.csv", rows)
    timing_validation = validate_timing(rows, timing)
    (ROOT / "timing_audit").mkdir(parents=True, exist_ok=True)
    (ROOT / "timing_audit" / f"{case}_timing_validation.json").write_text(json.dumps(timing_validation, indent=2))
    summary = summarize_case(case, rows, timing, timing_validation, drive, str(usd_path), joint_info)
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    return summary


def validate_timing(rows, timing):
    values = [r for r in rows if r["finite_difference_velocity_rad_s"] != "unavailable"]
    if not values:
        return {"status": "failed", "reason": "no finite difference samples"}
    fd = np.array([float(r["finite_difference_velocity_rad_s"]) for r in values], dtype=float)
    vel = np.array([float(r["actual_velocity_rad_s"]) for r in values], dtype=float)
    pos = np.array([float(r["actual_position_rad"]) for r in rows], dtype=float)
    times = np.array([float(r["simulation_time_s"]) for r in rows], dtype=float)
    dt = np.diff(times)
    actual_delta = np.diff(pos)
    integrated_delta = np.array([float(rows[i]["actual_velocity_rad_s"]) * dt[i] for i in range(len(dt))], dtype=float)
    denom = max(float(np.max(np.abs(actual_delta))), 1e-9)
    max_delta_err = float(np.max(np.abs(actual_delta - integrated_delta)))
    rel_delta_err = max_delta_err / denom
    denom_v = max(float(np.max(np.abs(fd))), 1e-9)
    rel_v_err = float(np.max(np.abs(fd - vel))) / denom_v
    runtime_dt = float(timing["runtime_physics_dt"])
    requested_rel_err = abs(runtime_dt - REQUESTED_DT) / REQUESTED_DT
    passed = rel_delta_err <= 0.05 and requested_rel_err <= 0.05
    return {
        "status": "passed" if passed else "failed",
        "requested_physics_dt": REQUESTED_DT,
        "runtime_physics_dt": runtime_dt,
        "runtime_dt_relative_error": requested_rel_err,
        "max_position_delta_vs_integrated_velocity_error_rad": max_delta_err,
        "relative_position_delta_error": rel_delta_err,
        "max_fd_velocity_vs_get_dof_velocity_relative_error": rel_v_err,
        "sample_count": len(rows),
    }


def summarize_case(case, rows, timing, validation, drive, usd_path, joint_info):
    torque = np.array([float(r["measured_projected_joint_force_Nm"]) for r in rows], dtype=float)
    pos_err = np.array([float(r["position_error_rad"]) for r in rows], dtype=float)
    time = np.array([float(r["simulation_time_s"]) for r in rows], dtype=float)
    phases = np.array([r["trajectory_phase"] for r in rows])
    switch_times = np.array([0.0, 2.0, 7.0, 10.0, 15.0])
    away = np.ones(len(rows), dtype=bool)
    for st in switch_times:
        away &= ~((time >= st) & (time < st + 0.5))
    hold_bent = phases == "hold_bent"
    hold_zero = phases == "hold_zero"
    startup = (time >= 2.0) & (time < 2.5)
    corr = "unavailable"
    if np.std(torque) > 0 and np.std(pos_err) > 0:
        corr = float(np.corrcoef(torque, pos_err)[0, 1])
    return {
        "case": case,
        "status": "completed" if validation["status"] == "passed" else "timing_validation_failed",
        "usd": usd_path,
        "joint_info": joint_info,
        "timing": timing,
        "timing_validation": validation,
        "drive_readback": drive,
        "settle_mean_torque_Nm": float(np.mean(torque[phases == "settle"])) if np.any(phases == "settle") else "unavailable",
        "bend_startup_peak_abs_torque_Nm": float(np.max(np.abs(torque[startup]))) if np.any(startup) else "unavailable",
        "max_abs_torque_excluding_0p5s_after_phase_switch_Nm": float(np.max(np.abs(torque[away]))) if np.any(away) else "unavailable",
        "hold_bent_mean_torque_Nm": float(np.mean(torque[hold_bent])) if np.any(hold_bent) else "unavailable",
        "hold_bent_std_torque_Nm": float(np.std(torque[hold_bent])) if np.any(hold_bent) else "unavailable",
        "hold_zero_mean_torque_Nm": float(np.mean(torque[hold_zero])) if np.any(hold_zero) else "unavailable",
        "contact_nonzero_time_ratio": "unavailable",
        "torque_contact_impulse_correlation": "unavailable",
        "torque_position_error_correlation": corr,
    }


def write_timing_report(summaries):
    lines = ["# Timing Validation", ""]
    ok = True
    for row in summaries:
        val = row["timing_validation"]
        lines.append(f"## {row['case']}")
        lines.append(f"- status: `{val['status']}`")
        lines.append(f"- requested dt: `{val['requested_physics_dt']}`")
        lines.append(f"- runtime dt: `{val['runtime_physics_dt']}`")
        lines.append(f"- relative position delta error: `{val.get('relative_position_delta_error')}`")
        lines.append(f"- fd/get_dof_velocity relative error: `{val.get('max_fd_velocity_vs_get_dof_velocity_relative_error')}`")
        lines.append("")
        ok = ok and val["status"] == "passed"
    lines.append("Gate result: `" + ("passed" if ok else "failed") + "`")
    (ROOT / "timing_validation.md").write_text("\n".join(lines) + "\n")
    return ok


def write_comparison(summaries):
    fields = [
        "case",
        "status",
        "settle_mean_torque_Nm",
        "bend_startup_peak_abs_torque_Nm",
        "max_abs_torque_excluding_0p5s_after_phase_switch_Nm",
        "hold_bent_mean_torque_Nm",
        "hold_bent_std_torque_Nm",
        "hold_zero_mean_torque_Nm",
        "contact_nonzero_time_ratio",
        "torque_contact_impulse_correlation",
        "torque_position_error_correlation",
    ]
    rows = [{field: s.get(field, "") for field in fields} for s in summaries]
    write_csv(ROOT / "comparison.csv", rows)


def main() -> int:
    ROOT.mkdir(parents=True, exist_ok=True)
    (ROOT / "runtime_readbacks").mkdir(parents=True, exist_ok=True)
    app = SimulationApp({"headless": True})
    summaries = []
    try:
        for case in ("B0_hardware_only", "B1_silicone_no_coupling", "H00_root_attachment_part1_contact"):
            summary = run_case(app, case)
            summaries.append(summary)
            if summary["timing_validation"]["status"] != "passed":
                break
        write_comparison(summaries)
        timing_ok = write_timing_report(summaries)
        report = [
            "# Contact Torque v3 Interim Report",
            "",
            f"- timing gate: `{'passed' if timing_ok else 'failed'}`",
            "- contact impulse: `unavailable` in this runner; raw contact sensor integration still pending.",
            "- rendering: not generated; formal rendering is gated on contact impulse, attachment/filtering readback, and simulation-mesh-driven render verification.",
        ]
        (ROOT / "final_report.md").write_text("\n".join(report) + "\n")
        print(json.dumps({"status": "completed", "cases_run": [s["case"] for s in summaries], "timing_gate": timing_ok}, indent=2))
        return 0 if timing_ok else 2
    except Exception as exc:
        failure = {"status": "failed", "error": str(exc), "traceback": traceback.format_exc()}
        (ROOT / "final_report.md").write_text("# Contact Torque v3 Interim Report\n\nFAILED\n\n```text\n" + json.dumps(failure, indent=2) + "\n```\n")
        print(json.dumps(failure, indent=2))
        return 1
    finally:
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())
