#!/usr/bin/env python3
"""Shared runners and summarizers for Isaac Sim contact exploration batches."""

from __future__ import annotations

import csv
import json
import os
import shutil
import subprocess
from pathlib import Path

import numpy as np

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
PYTHON = PROJECT.parent / "conda_envs/isaacsim6/bin/python"
RUN_SCRIPT = PROJECT / "scripts/experiments/run_bending_with_silicone_real_torque_v1.py"

THETA_TARGETS = {
    "theta1_part3_to_part4": 0.0,
    "theta2_part2_to_part3": 0.0,
    "theta3_part1_to_part2": 0.0,
}

PHASES = [
    {"name": "static_2s", "theta2_deg": 0.0, "settle_s": 0.0, "duration_s": 2.0},
    {"name": "theta2_minus5", "theta2_deg": -5.0, "settle_s": 2.0, "duration_s": 0.5},
    {"name": "theta2_minus30", "theta2_deg": -30.0, "settle_s": 2.0, "duration_s": 3.0},
]


def target_json(theta2_deg: float) -> str:
    targets = dict(THETA_TARGETS)
    targets["theta2_part2_to_part3"] = float(theta2_deg)
    return json.dumps(targets)


def write_rows(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    keys: list[str] = []
    for row in rows:
        for key in row:
            if key not in keys:
                keys.append(key)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def read_json(path: Path) -> dict:
    if not path.exists():
        return {}
    try:
        return json.loads(path.read_text())
    except Exception as exc:
        return {"status": "invalid_json", "error": str(exc)}


def torque_summary(csv_path: Path, theta_target_deg: float) -> dict:
    if not csv_path.exists():
        return unavailable_metrics("missing joint_torque_measured.csv")
    rows = []
    with csv_path.open() as f:
        for row in csv.DictReader(f):
            if row.get("joint_name") == "theta2_part2_to_part3":
                rows.append(row)
    if not rows:
        return unavailable_metrics("theta2 rows missing")
    try:
        t = np.array([float(r["time_s"]) for r in rows], dtype=float)
        pos = np.array([float(r["actual_position_rad"]) for r in rows], dtype=float)
        vel = np.array([float(r["velocity_rad_s"]) for r in rows], dtype=float)
        torque = np.array([float(r["measured_projected_joint_force_Nm"]) for r in rows], dtype=float)
        cmd = np.array([float(r["commanded_actuation_effort_Nm"]) for r in rows], dtype=float)
    except Exception as exc:
        out = unavailable_metrics(f"parse error: {exc}")
        out["all_values_finite"] = False
        return out
    finite = bool(np.all(np.isfinite(t)) and np.all(np.isfinite(pos)) and np.all(np.isfinite(vel)) and np.all(np.isfinite(torque)) and np.all(np.isfinite(cmd)))
    moved_mask = t >= min(t.max(), 2.2)
    hold_mask = t >= max(t.max() - 0.2, t.min())
    target_err_deg = float(np.degrees(pos[-1]) - theta_target_deg)
    return {
        "theta2_final_deg": float(np.degrees(pos[-1])),
        "theta2_target_error_deg": target_err_deg,
        "theta2_max_abs_projected_torque_Nm": float(np.max(np.abs(torque))),
        "theta2_max_abs_projected_torque_after_motion_start_plus_0p2s_Nm": float(np.max(np.abs(torque[moved_mask]))) if np.any(moved_mask) else "unavailable",
        "theta2_hold_mean_projected_torque_Nm": float(np.mean(torque[hold_mask])) if np.any(hold_mask) else "unavailable",
        "theta2_drive_command_max_abs_Nm": float(np.max(np.abs(cmd))),
        "projected_torque_is_drive_saturation": bool(np.max(np.abs(cmd)) > 0 and np.allclose(np.abs(torque), np.max(np.abs(cmd)), rtol=0.02, atol=1e-6)),
        "all_values_finite": finite,
        "theta2_reached_target_within_1deg": bool(abs(target_err_deg) < 1.0),
    }


def unavailable_metrics(reason: str) -> dict:
    return {
        "theta2_final_deg": "unavailable",
        "theta2_target_error_deg": "unavailable",
        "theta2_max_abs_projected_torque_Nm": "unavailable",
        "theta2_max_abs_projected_torque_after_motion_start_plus_0p2s_Nm": "unavailable",
        "theta2_hold_mean_projected_torque_Nm": "unavailable",
        "theta2_drive_command_max_abs_Nm": "unavailable",
        "projected_torque_is_drive_saturation": "unavailable",
        "all_values_finite": False,
        "theta2_reached_target_within_1deg": False,
        "metric_error": reason,
    }


def base_env(result_dir: Path, log_dir: Path, phase: dict) -> dict:
    return {
        "OMNI_KIT_ACCEPT_EULA": "YES",
        "ACCEPT_EULA": "Y",
        "OMNI_KIT_ALLOW_ROOT": "1",
        "BENDING_REAL_TORQUE_RESULTS_DIR": str(result_dir.relative_to(PROJECT)),
        "BENDING_REAL_TORQUE_LOGS_DIR": str(log_dir.relative_to(PROJECT)),
        "BENDING_REAL_TORQUE_SETTLE_S": str(phase["settle_s"]),
        "BENDING_REAL_TORQUE_DURATION_S": str(phase["duration_s"]),
        "BENDING_REAL_TORQUE_TARGETS_DEG_JSON": target_json(phase["theta2_deg"]),
        "BENDING_REAL_TORQUE_RENDER_VIDEO": "0",
    }


def run_phase(out_root: Path, log_root: Path, case: dict, phase: dict) -> dict:
    result_dir = out_root / case["name"] / phase["name"]
    log_dir = log_root / case["name"] / phase["name"]
    if result_dir.exists():
        shutil.rmtree(result_dir)
    if log_dir.exists():
        shutil.rmtree(log_dir)
    result_dir.mkdir(parents=True, exist_ok=True)
    log_dir.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env.update(base_env(result_dir, log_dir, phase))
    env.update({str(k): str(v) for k, v in case.get("env", {}).items() if v is not None})
    proc = subprocess.run(
        [str(PYTHON), "-u", str(RUN_SCRIPT)],
        cwd=PROJECT,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    (result_dir / "run_output.log").write_text(proc.stdout)
    summary = read_json(result_dir / "summary.json")
    metrics = torque_summary(result_dir / "joint_torque_measured.csv", phase["theta2_deg"])
    return {
        "case": case["name"],
        "phase": phase["name"],
        "theta2_target_deg": phase["theta2_deg"],
        "returncode": proc.returncode,
        "status": summary.get("status", "missing_summary"),
        "failure_category": summary.get("failure_category", ""),
        "error": summary.get("error", ""),
        "contact_form": case.get("contact_form", ""),
        "collider_parts": case.get("env", {}).get("BENDING_REAL_TORQUE_COLLIDER_PARTS", ""),
        "collider_approximation": case.get("env", {}).get("BENDING_REAL_TORQUE_COLLIDER_APPROX", ""),
        "contactOffset_m": case.get("contactOffset_m", ""),
        "restOffset_m": case.get("restOffset_m", ""),
        "dynamic_friction": case.get("dynamic_friction", ""),
        "friction_combine_mode": case.get("friction_combine_mode", ""),
        "attachment_part": case.get("attachment_part", ""),
        "attachment_mask": json.dumps(case.get("attachment_mask", {})),
        "raw_contact_status": "unavailable: experimental contact stream not exposed by this wrapper",
        "max_contact_impulse": "unavailable",
        "contact_nonzero_time_ratio": "unavailable",
        "deformable_max_node_displacement": "unavailable",
        "deformable_max_node_speed": "unavailable",
        "simulation_energy": "unavailable",
        "stress": "unavailable",
        **metrics,
    }


def run_gated_batch(out_root: Path, log_root: Path, cases: list[dict], summary_name: str) -> list[dict]:
    out_root.mkdir(parents=True, exist_ok=True)
    rows: list[dict] = []
    for case in cases:
        gated = True
        for phase in PHASES:
            if gated:
                row = run_phase(out_root, log_root, case, phase)
                gated = row["returncode"] == 0 and row["status"] == "completed" and row["all_values_finite"] is True
            else:
                row = {
                    "case": case["name"],
                    "phase": phase["name"],
                    "theta2_target_deg": phase["theta2_deg"],
                    "returncode": "",
                    "status": "skipped_prior_phase_failed",
                    "contact_form": case.get("contact_form", ""),
                    "collider_parts": case.get("env", {}).get("BENDING_REAL_TORQUE_COLLIDER_PARTS", ""),
                    "collider_approximation": case.get("env", {}).get("BENDING_REAL_TORQUE_COLLIDER_APPROX", ""),
                    "all_values_finite": False,
                }
            rows.append(row)
            write_rows(out_root / summary_name, rows)
            print(json.dumps(row, ensure_ascii=False))
    return rows


def contact_env(parts: str, dynamic_friction: float = 0.8, combine: str = "min", approximation: str = "convexHull") -> dict:
    return {
        "BENDING_REAL_TORQUE_CONTACT_ONLY": "1",
        "BENDING_REAL_TORQUE_COLLIDER_PARTS": parts,
        "BENDING_REAL_TORQUE_COLLIDER_APPROX": approximation,
        "BENDING_REAL_TORQUE_SILICONE_STATIC_FRICTION": dynamic_friction,
        "BENDING_REAL_TORQUE_SILICONE_DYNAMIC_FRICTION": dynamic_friction,
        "BENDING_REAL_TORQUE_RIGID_STATIC_FRICTION": dynamic_friction,
        "BENDING_REAL_TORQUE_RIGID_DYNAMIC_FRICTION": dynamic_friction,
        "BENDING_REAL_TORQUE_FRICTION_COMBINE_MODE": combine,
    }
