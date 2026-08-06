#!/usr/bin/env python3
"""Run first-round rigid-deformable base-contact friction scan.

Each case is gated: 2 s static at theta2=0, then 0 to -5 deg, then 0 to
-30 deg only if the prior phase completed. This wrapper preserves the existing
single-hardware/single-volume-deformable stage construction.
"""

from __future__ import annotations

import csv
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
PYTHON = PROJECT.parent / "conda_envs/isaacsim6/bin/python"
RUN_SCRIPT = PROJECT / "scripts/experiments/run_bending_with_silicone_real_torque_v1.py"
OUT_ROOT = PROJECT / "results/contact_exploration/contact_scan"
LOG_ROOT = PROJECT / "logs/contact_exploration/contact_scan"

THETA2_TARGETS = {
    "theta1_part3_to_part4": 0.0,
    "theta2_part2_to_part3": 0.0,
    "theta3_part1_to_part2": 0.0,
}


CASES = [
    {"name": "C00_base_mu0", "dynamic_friction": 0.0, "combine": "min"},
    {"name": "C01_base_mu0p2", "dynamic_friction": 0.2, "combine": "min"},
    {"name": "C02_base_mu0p5", "dynamic_friction": 0.5, "combine": "min"},
    {"name": "C03_base_mu0p8", "dynamic_friction": 0.8, "combine": "min"},
    {"name": "C04_base_mu1p2", "dynamic_friction": 1.2, "combine": "min"},
    {"name": "C05_base_average", "dynamic_friction": 0.8, "combine": "average"},
    {"name": "C06_base_min", "dynamic_friction": 0.8, "combine": "min"},
    {"name": "C07_base_max", "dynamic_friction": 0.8, "combine": "max"},
]

PHASES = [
    {"name": "static_2s", "theta2_deg": 0.0, "duration_s": 2.0},
    {"name": "theta2_minus5", "theta2_deg": -5.0, "duration_s": 0.5},
    {"name": "theta2_minus30", "theta2_deg": -30.0, "duration_s": 3.0},
]


def target_json(theta2_deg: float) -> str:
    targets = dict(THETA2_TARGETS)
    targets["theta2_part2_to_part3"] = float(theta2_deg)
    return json.dumps(targets)


def read_summary(path: Path) -> dict:
    if not path.exists():
        return {"status": "missing_summary"}
    return json.loads(path.read_text())


def summarize_torque(csv_path: Path) -> dict:
    if not csv_path.exists():
        return {
            "theta2_final_deg": "unavailable",
            "theta2_max_abs_projected_torque_Nm": "unavailable",
            "theta2_mean_hold_projected_torque_Nm": "unavailable",
        }
    rows = []
    with csv_path.open() as f:
        for row in csv.DictReader(f):
            if row.get("joint_name") == "theta2_part2_to_part3":
                rows.append(row)
    if not rows:
        return {
            "theta2_final_deg": "unavailable",
            "theta2_max_abs_projected_torque_Nm": "unavailable",
            "theta2_mean_hold_projected_torque_Nm": "unavailable",
        }
    pos = np.array([float(r["actual_position_rad"]) for r in rows], dtype=float)
    torque = np.array([float(r["measured_projected_joint_force_Nm"]) for r in rows], dtype=float)
    times = np.array([float(r["time_s"]) for r in rows], dtype=float)
    hold_mask = times >= max(times.max() - 0.2, times.min())
    return {
        "theta2_final_deg": float(np.degrees(pos[-1])),
        "theta2_max_abs_projected_torque_Nm": float(np.max(np.abs(torque))),
        "theta2_mean_hold_projected_torque_Nm": float(np.mean(torque[hold_mask])) if np.any(hold_mask) else "unavailable",
        "all_values_finite": bool(np.all(np.isfinite(pos)) and np.all(np.isfinite(torque))),
    }


def run_phase(case: dict, phase: dict) -> dict:
    result_dir = OUT_ROOT / case["name"] / phase["name"]
    log_dir = LOG_ROOT / case["name"] / phase["name"]
    if result_dir.exists():
        shutil.rmtree(result_dir)
    if log_dir.exists():
        shutil.rmtree(log_dir)
    result_dir.mkdir(parents=True, exist_ok=True)
    log_dir.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env.update(
        {
            "OMNI_KIT_ACCEPT_EULA": "YES",
            "ACCEPT_EULA": "Y",
            "OMNI_KIT_ALLOW_ROOT": "1",
            "BENDING_REAL_TORQUE_RESULTS_DIR": str(result_dir.relative_to(PROJECT)),
            "BENDING_REAL_TORQUE_LOGS_DIR": str(log_dir.relative_to(PROJECT)),
            "BENDING_REAL_TORQUE_CONTACT_ONLY": "1",
            "BENDING_REAL_TORQUE_COLLIDER_PARTS": "base",
            "BENDING_REAL_TORQUE_COLLIDER_APPROX": "convexHull",
            "BENDING_REAL_TORQUE_SETTLE_S": "2.0",
            "BENDING_REAL_TORQUE_DURATION_S": str(phase["duration_s"]),
            "BENDING_REAL_TORQUE_TARGETS_DEG_JSON": target_json(phase["theta2_deg"]),
            "BENDING_REAL_TORQUE_SILICONE_STATIC_FRICTION": str(case["dynamic_friction"]),
            "BENDING_REAL_TORQUE_SILICONE_DYNAMIC_FRICTION": str(case["dynamic_friction"]),
            "BENDING_REAL_TORQUE_RIGID_STATIC_FRICTION": str(case["dynamic_friction"]),
            "BENDING_REAL_TORQUE_RIGID_DYNAMIC_FRICTION": str(case["dynamic_friction"]),
            "BENDING_REAL_TORQUE_FRICTION_COMBINE_MODE": case["combine"],
            "BENDING_REAL_TORQUE_RENDER_VIDEO": "0",
        }
    )
    log_path = result_dir / "run_output.log"
    proc = subprocess.run(
        [str(PYTHON), "-u", str(RUN_SCRIPT)],
        cwd=PROJECT,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    log_path.write_text(proc.stdout)
    summary = read_summary(result_dir / "summary.json")
    torque_summary = summarize_torque(result_dir / "joint_torque_measured.csv")
    return {
        "case": case["name"],
        "phase": phase["name"],
        "theta2_target_deg": phase["theta2_deg"],
        "dynamic_friction": case["dynamic_friction"],
        "static_friction_recorded_but_not_effective_for_current_deformable": case["dynamic_friction"],
        "friction_combine_mode": case["combine"],
        "returncode": proc.returncode,
        "status": summary.get("status", "unknown"),
        "failure_category": summary.get("failure_category", ""),
        "error": summary.get("error", ""),
        **torque_summary,
        "raw_contact_api_status": "unavailable_in_current_wrapper",
        "deformable_node_metrics_status": "unavailable_in_current_wrapper",
    }


def write_rows(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def main() -> None:
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    rows = []
    for case in CASES:
        gated = True
        for phase in PHASES:
            if not gated:
                row = {
                    "case": case["name"],
                    "phase": phase["name"],
                    "theta2_target_deg": phase["theta2_deg"],
                    "dynamic_friction": case["dynamic_friction"],
                    "static_friction_recorded_but_not_effective_for_current_deformable": case["dynamic_friction"],
                    "friction_combine_mode": case["combine"],
                    "returncode": "",
                    "status": "skipped_prior_phase_failed",
                    "failure_category": "",
                    "error": "",
                    "theta2_final_deg": "unavailable",
                    "theta2_max_abs_projected_torque_Nm": "unavailable",
                    "theta2_mean_hold_projected_torque_Nm": "unavailable",
                    "all_values_finite": False,
                    "raw_contact_api_status": "unavailable_in_current_wrapper",
                    "deformable_node_metrics_status": "unavailable_in_current_wrapper",
                }
            else:
                row = run_phase(case, phase)
                gated = row["returncode"] == 0 and row["status"] == "completed" and row.get("all_values_finite") is True
            rows.append(row)
            write_rows(OUT_ROOT / "contact_scan_summary.csv", rows)
            print(json.dumps(row, ensure_ascii=False))


if __name__ == "__main__":
    sys.exit(main())
