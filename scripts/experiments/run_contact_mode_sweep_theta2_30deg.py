#!/usr/bin/env python3
"""Sweep silicone contact/boundary modes for theta2 -30 deg and render valid cases."""

from __future__ import annotations

import csv
import json
import math
import os
import shutil
import subprocess
from pathlib import Path

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
PYTHON = PROJECT.parent / "conda_envs/isaacsim6/bin/python"
RUN_SCRIPT = PROJECT / "scripts/experiments/run_bending_with_silicone_real_torque_v1.py"
RENDER_SCRIPT = PROJECT / "scripts/experiments/render_theta2_30deg_corrected_sparse_frames.py"
RESULT_ROOT = PROJECT / "results/bending_with_silicone_real_torque_v1"
SWEEP_ROOT = RESULT_ROOT / "contact_mode_sweep_theta2_30deg"
RENDER_ROOT = PROJECT / "renders/contact_mode_sweep_theta2_30deg"

TARGETS = '{"theta1_part3_to_part4":0,"theta2_part2_to_part3":-30,"theta3_part1_to_part2":0}'


EXPERIMENTS = [
    {
        "name": "kinematic_boundary_part3_part2",
        "kind": "kinematic_boundary",
        "env": {
            "BENDING_REAL_TORQUE_INTERFACE_MODEL": "kinematic_boundary",
            "BENDING_REAL_TORQUE_ATTACH_PARTS": "part3,part2",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
        },
    },
    {
        "name": "kinematic_boundary_part2",
        "kind": "kinematic_boundary",
        "env": {
            "BENDING_REAL_TORQUE_INTERFACE_MODEL": "kinematic_boundary",
            "BENDING_REAL_TORQUE_ATTACH_PARTS": "part2",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
        },
    },
    {
        "name": "kinematic_boundary_part3",
        "kind": "kinematic_boundary",
        "env": {
            "BENDING_REAL_TORQUE_INTERFACE_MODEL": "kinematic_boundary",
            "BENDING_REAL_TORQUE_ATTACH_PARTS": "part3",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
        },
    },
    {
        "name": "kinematic_boundary_part1",
        "kind": "kinematic_boundary",
        "env": {
            "BENDING_REAL_TORQUE_INTERFACE_MODEL": "kinematic_boundary",
            "BENDING_REAL_TORQUE_ATTACH_PARTS": "part1",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
        },
    },
    {
        "name": "kinematic_boundary_part3_part2_part1",
        "kind": "kinematic_boundary",
        "env": {
            "BENDING_REAL_TORQUE_INTERFACE_MODEL": "kinematic_boundary",
            "BENDING_REAL_TORQUE_ATTACH_PARTS": "part3,part2,part1",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
        },
    },
    {
        "name": "contact_only_base",
        "kind": "contact_only",
        "env": {
            "BENDING_REAL_TORQUE_CONTACT_ONLY": "1",
            "BENDING_REAL_TORQUE_COLLIDER_PARTS": "base",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
        },
    },
    {
        "name": "contact_only_part1",
        "kind": "contact_only",
        "env": {
            "BENDING_REAL_TORQUE_CONTACT_ONLY": "1",
            "BENDING_REAL_TORQUE_COLLIDER_PARTS": "part1",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
        },
    },
    {
        "name": "contact_only_base_part1",
        "kind": "contact_only",
        "env": {
            "BENDING_REAL_TORQUE_CONTACT_ONLY": "1",
            "BENDING_REAL_TORQUE_COLLIDER_PARTS": "base,part1",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
        },
    },
    {
        "name": "contact_only_part2",
        "kind": "contact_only",
        "env": {
            "BENDING_REAL_TORQUE_CONTACT_ONLY": "1",
            "BENDING_REAL_TORQUE_COLLIDER_PARTS": "part2",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
        },
    },
    {
        "name": "contact_only_part3_part2",
        "kind": "contact_only",
        "env": {
            "BENDING_REAL_TORQUE_CONTACT_ONLY": "1",
            "BENDING_REAL_TORQUE_COLLIDER_PARTS": "part3,part2",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
        },
    },
    {
        "name": "contact_only_all",
        "kind": "contact_only",
        "env": {
            "BENDING_REAL_TORQUE_CONTACT_ONLY": "1",
            "BENDING_REAL_TORQUE_COLLIDER_PARTS": "base,part4,part3,part2,part1",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "1",
        },
    },
    {
        "name": "manual_sparse_part3_part2",
        "kind": "manual_sparse_attachment",
        "env": {
            "BENDING_REAL_TORQUE_ATTACHMENT_MODE": "manual_vtx_xform",
            "BENDING_REAL_TORQUE_ATTACH_PARTS": "part3,part2",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "0",
        },
    },
    {
        "name": "auto_masked_part3_part2",
        "kind": "auto_masked_attachment",
        "env": {
            "BENDING_REAL_TORQUE_ATTACHMENT_MODE": "auto_masked",
            "BENDING_REAL_TORQUE_ATTACH_PARTS": "part3,part2",
            "BENDING_REAL_TORQUE_SKIP_ATTACHMENTS": "0",
        },
    },
]


def copy_if_exists(src: Path, dst: Path) -> None:
    if src.exists():
        shutil.copy2(src, dst / src.name)


def archive_current(name: str) -> Path:
    out = SWEEP_ROOT / name
    out.mkdir(parents=True, exist_ok=True)
    for filename in ("summary.json", "scene_creation.json", "joint_torque_measured.csv", "measured_torque_vs_angle.png"):
        copy_if_exists(RESULT_ROOT / filename, out)
    return out


def analyze_result(out: Path) -> dict:
    summary_path = out / "summary.json"
    if not summary_path.exists():
        return {"status": "no_summary", "valid": False}
    summary = json.loads(summary_path.read_text())
    result = {
        "status": summary.get("status"),
        "contact_mode": summary.get("contact_mode"),
        "attachment_mode": summary.get("attachment_mode"),
        "max_abs_measured_projected_joint_force_Nm": summary.get("max_abs_measured_projected_joint_force_Nm"),
        "valid": False,
    }
    csv_path = out / "joint_torque_measured.csv"
    if summary.get("status") != "completed" or not csv_path.exists() or summary.get("nan_or_inf_detected"):
        return result

    rows = list(csv.DictReader(csv_path.open()))
    by_joint: dict[str, list[dict]] = {}
    for row in rows:
        by_joint.setdefault(row["joint_name"], []).append(row)
    joint_metrics = {}
    for joint, group in by_joint.items():
        torques = [float(r["measured_projected_joint_force_Nm"]) for r in group]
        abs_torques = [abs(v) for v in torques]
        imax = max(range(len(group)), key=lambda i: abs_torques[i])
        final = group[-1]
        joint_metrics[joint] = {
            "samples": len(group),
            "max_abs_feedback_torque_Nm": abs_torques[imax],
            "signed_torque_at_max_abs_Nm": torques[imax],
            "time_at_max_abs_s": float(group[imax]["time_s"]),
            "final_commanded_position_deg": math.degrees(float(final["commanded_position_rad"])),
            "final_actual_position_deg": math.degrees(float(final["actual_position_rad"])),
            "final_position_error_deg": math.degrees(float(final["position_error_rad"])),
            "final_feedback_torque_Nm": float(final["measured_projected_joint_force_Nm"]),
            "mean_abs_feedback_torque_Nm": sum(abs_torques) / len(abs_torques),
        }
    result["joint_metrics"] = joint_metrics
    theta2 = joint_metrics.get("theta2_part2_to_part3")
    if theta2:
        final_error = abs(theta2["final_position_error_deg"])
        final_actual = theta2["final_actual_position_deg"]
        max_torque = theta2["max_abs_feedback_torque_Nm"]
        result["theta2_final_actual_deg"] = final_actual
        result["theta2_final_error_deg"] = theta2["final_position_error_deg"]
        result["theta2_max_abs_feedback_torque_Nm"] = max_torque
        result["valid"] = final_error <= 1.0 and -31.0 <= final_actual <= -29.0 and max_torque < 1000.0
        if not result["valid"]:
            result["invalid_reason"] = "tracking_error_or_torque_out_of_bounds"
    (out / "joint_feedback_torque_summary.json").write_text(json.dumps(joint_metrics, indent=2))
    return result


def render_valid_case(name: str, out: Path) -> str | None:
    trajectory = out / "joint_torque_measured.csv"
    if not trajectory.exists():
        return None
    render_out = RENDER_ROOT / name / "frames"
    env = os.environ.copy()
    env.update(
        {
            "CORRECTED_THETA2_TRAJECTORY_CSV": str(trajectory),
            "CORRECTED_THETA2_OUT_DIR": str(render_out),
            "CORRECTED_THETA2_RENDER_FRAMES": "8",
        }
    )
    subprocess.run([str(PYTHON), str(RENDER_SCRIPT)], cwd=PROJECT, env=env, check=True)
    return str(render_out)


def main() -> None:
    SWEEP_ROOT.mkdir(parents=True, exist_ok=True)
    RENDER_ROOT.mkdir(parents=True, exist_ok=True)
    report = []
    base_env = os.environ.copy()
    for exp in EXPERIMENTS:
        env = base_env.copy()
        env.update(
            {
                "BENDING_REAL_TORQUE_TARGETS_DEG_JSON": TARGETS,
                "BENDING_REAL_TORQUE_RENDER_DIR": "",
            }
        )
        env.update(exp["env"])
        print(f"=== running {exp['name']} ===", flush=True)
        proc = subprocess.run([str(PYTHON), str(RUN_SCRIPT)], cwd=PROJECT, env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        out = archive_current(exp["name"])
        (out / "run_output.log").write_text(proc.stdout)
        result = analyze_result(out)
        result.update({"name": exp["name"], "kind": exp["kind"], "returncode": proc.returncode, "archive": str(out)})
        if result.get("valid"):
            result["render_frames"] = render_valid_case(exp["name"], out)
        report.append(result)
        (SWEEP_ROOT / "sweep_report.json").write_text(json.dumps(report, indent=2))
        print(json.dumps(result, indent=2), flush=True)

    completed = RESULT_ROOT / "completed_theta2_30deg_kinematic_boundary_part3_part2"
    if completed.exists():
        for filename in ("summary.json", "scene_creation.json", "joint_torque_measured.csv", "measured_torque_vs_angle.png"):
            copy_if_exists(completed / filename, RESULT_ROOT)
    print(SWEEP_ROOT / "sweep_report.json")


if __name__ == "__main__":
    main()
