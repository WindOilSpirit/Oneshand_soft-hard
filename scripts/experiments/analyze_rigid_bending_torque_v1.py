#!/usr/bin/env python3
"""Estimate joint torques for the validated hard-only bending trajectory.

The current successful rigid baseline is a kinematic trajectory in a PhysX scene,
not a torque-driven articulation. This script therefore reports an estimated
inertial torque from the prescribed angle acceleration and a coarse downstream
link inertia. It does not claim public PhysX drive-effort readback.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
CONFIG = PROJECT / "configs/rigid_bending_torque_v1.yaml"


def read_csv_rows(path: Path) -> list[dict]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def link_bbox_inertia_z_kg_m2(bbox: dict, mass_kg: float, scale: float) -> float:
    mins = np.array(bbox["min"], dtype=float) * scale
    maxs = np.array(bbox["max"], dtype=float) * scale
    dims = np.maximum(maxs - mins, 0.0)
    return float(mass_kg * (dims[0] ** 2 + dims[1] ** 2) / 12.0)


def bbox_center_m(bbox: dict, scale: float) -> np.ndarray:
    mins = np.array(bbox["min"], dtype=float) * scale
    maxs = np.array(bbox["max"], dtype=float) * scale
    return 0.5 * (mins + maxs)


def compute_effective_inertias(cfg: dict, audit: dict) -> dict:
    scale = float(cfg["torque_estimation"]["stage_units_to_meters"])
    masses = {k: float(v) for k, v in cfg["torque_estimation"]["link_masses_kg"].items()}
    bboxes = audit["part_bboxes_stage_units"]
    inertias = {}
    detail = {}
    for joint_name, downstream in cfg["torque_estimation"]["downstream_links"].items():
        joint = audit["joint_info"][joint_name]
        pivot = np.array(joint["pivot_world_stage_units"], dtype=float) * scale
        total = 0.0
        link_rows = []
        for link in downstream:
            mass = masses[link]
            center = bbox_center_m(bboxes[link], scale)
            r2 = float(np.sum((center[:2] - pivot[:2]) ** 2))
            box_i = link_bbox_inertia_z_kg_m2(bboxes[link], mass, scale)
            contribution = box_i + mass * r2
            total += contribution
            link_rows.append(
                {
                    "link": link,
                    "mass_kg": mass,
                    "center_m": center.tolist(),
                    "pivot_to_center_xy_m": float(math.sqrt(r2)),
                    "box_inertia_z_kg_m2": box_i,
                    "parallel_axis_kg_m2": mass * r2,
                    "contribution_kg_m2": contribution,
                }
            )
        inertias[joint_name] = total
        detail[joint_name] = {
            "effective_inertia_kg_m2": total,
            "pivot_m": pivot.tolist(),
            "downstream_links": link_rows,
        }
    return {"effective_inertia_kg_m2": inertias, "detail": detail}


def group_trajectory(rows: list[dict]) -> dict[str, list[dict]]:
    groups: dict[str, list[dict]] = {}
    for row in rows:
        groups.setdefault(row["joint_name"], []).append(row)
    for name in groups:
        groups[name].sort(key=lambda r: float(r["time_s"]))
    return groups


def numeric_derivatives(time: np.ndarray, angle: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    if len(time) < 3:
        raise ValueError("Need at least three samples to estimate velocity and acceleration")
    velocity = np.gradient(angle, time, edge_order=2)
    acceleration = np.gradient(velocity, time, edge_order=2)
    return velocity, acceleration


def build_torque_rows(cfg: dict, trajectory_rows: list[dict], inertias: dict) -> list[dict]:
    grouped = group_trajectory(trajectory_rows)
    out = []
    source = cfg["torque_estimation"]["torque_source"]
    for joint_name, rows in grouped.items():
        time = np.array([float(r["time_s"]) for r in rows], dtype=float)
        angle = np.array([float(r["actual_position_rad"]) for r in rows], dtype=float)
        velocity, acceleration = numeric_derivatives(time, angle)
        inertia = float(inertias["effective_inertia_kg_m2"][joint_name])
        torque = inertia * acceleration
        for t, a, v, acc, tau in zip(time, angle, velocity, acceleration, torque):
            out.append(
                {
                    "time_s": f"{t:.10g}",
                    "joint_name": joint_name,
                    "angle_rad": f"{a:.12g}",
                    "angle_deg": f"{math.degrees(a):.12g}",
                    "velocity_rad_s": f"{v:.12g}",
                    "acceleration_rad_s2": f"{acc:.12g}",
                    "effective_inertia_kg_m2": f"{inertia:.12g}",
                    "estimated_torque_Nm": f"{tau:.12g}",
                    "torque_source": source,
                    "notes": "gravity_contact_silicone_disabled_in_baseline",
                }
            )
    out.sort(key=lambda r: (float(r["time_s"]), r["joint_name"]))
    return out


def finite_float_values(rows: list[dict], keys: list[str]) -> bool:
    for row in rows:
        for key in keys:
            if not math.isfinite(float(row[key])):
                return False
    return True


def plot_torque(rows: list[dict], out_dir: Path) -> None:
    grouped = group_trajectory(rows)
    plt.figure(figsize=(8, 5), dpi=160)
    for joint, group in grouped.items():
        angle = [float(r["angle_deg"]) for r in group]
        torque = [float(r["estimated_torque_Nm"]) for r in group]
        plt.plot(angle, torque, marker=".", linewidth=1.4, label=joint)
    plt.xlabel("Joint angle (deg)")
    plt.ylabel("Estimated torque (N m)")
    plt.title("Estimated inertial torque vs forced joint angle")
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(out_dir / "torque_vs_angle.png")
    plt.close()

    plt.figure(figsize=(8, 5), dpi=160)
    for joint, group in grouped.items():
        time = [float(r["time_s"]) for r in group]
        torque = [float(r["estimated_torque_Nm"]) for r in group]
        plt.plot(time, torque, marker=".", linewidth=1.4, label=joint)
    plt.xlabel("Time (s)")
    plt.ylabel("Estimated torque (N m)")
    plt.title("Estimated inertial torque over prescribed bending trajectory")
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(out_dir / "torque_vs_time.png")
    plt.close()

    for joint, group in grouped.items():
        plt.figure(figsize=(7, 4.5), dpi=160)
        angle = [float(r["angle_deg"]) for r in group]
        torque = [float(r["estimated_torque_Nm"]) for r in group]
        plt.plot(angle, torque, marker=".", linewidth=1.5)
        plt.xlabel("Joint angle (deg)")
        plt.ylabel("Estimated torque (N m)")
        plt.title(joint)
        plt.grid(True, alpha=0.3)
        plt.tight_layout()
        safe = joint.replace("/", "_")
        plt.savefig(out_dir / f"{safe}_torque_vs_angle.png")
        plt.close()


def summarize(cfg: dict, baseline_summary: dict, rows: list[dict], inertias: dict) -> dict:
    grouped = group_trajectory(rows)
    joint_summary = {}
    for joint, group in grouped.items():
        torques = np.array([float(r["estimated_torque_Nm"]) for r in group], dtype=float)
        angles = np.array([float(r["angle_rad"]) for r in group], dtype=float)
        joint_summary[joint] = {
            "min_angle_rad": float(np.min(angles)),
            "max_angle_rad": float(np.max(angles)),
            "max_abs_estimated_torque_Nm": float(np.max(np.abs(torques))),
            "mean_abs_estimated_torque_Nm": float(np.mean(np.abs(torques))),
            "effective_inertia_kg_m2": float(inertias["effective_inertia_kg_m2"][joint]),
        }
    return {
        "status": "completed",
        "experiment": "rigid_bending_torque_v1",
        "baseline_drive_mode": baseline_summary.get("drive_mode"),
        "torque_source": cfg["torque_estimation"]["torque_source"],
        "measured_physx_drive_torque_available": False,
        "reason_measured_torque_unavailable": "validated baseline uses kinematic rigid transforms, not a torque-driven articulation",
        "gravity_enabled": bool(cfg["torque_estimation"]["gravity_enabled"]),
        "contacts_enabled": bool(cfg["torque_estimation"]["contacts_enabled"]),
        "silicone_enabled": bool(cfg["torque_estimation"]["silicone_enabled"]),
        "full_grasp_experiment_run": False,
        "joint_summary": joint_summary,
        "interpretation": [
            "Torque is a first-order inertial estimate: tau = I_eff * angular_acceleration.",
            "Because the prescribed trajectory is mostly constant speed and has no gravity/contact/silicone, torque is near zero during the ramp and peaks at start/stop.",
            "This result should not be used as final actuator torque for the future silicone-coupled simulation.",
        ],
    }


def write_report(out_dir: Path, summary: dict, cfg: dict) -> None:
    lines = [
        "# Rigid Bending Torque Estimate v1",
        "",
        "This experiment reuses the validated hard-only forced-angle trajectory.",
        "",
        f"- Torque source: `{summary['torque_source']}`",
        f"- PhysX measured drive torque available: `{summary['measured_physx_drive_torque_available']}`",
        f"- Baseline drive mode: `{summary['baseline_drive_mode']}`",
        f"- Gravity enabled: `{summary['gravity_enabled']}`",
        f"- Contacts enabled: `{summary['contacts_enabled']}`",
        f"- Silicone enabled: `{summary['silicone_enabled']}`",
        f"- Full grasp experiment run: `{summary['full_grasp_experiment_run']}`",
        "",
        "## Joint Results",
        "",
        "| joint | angle range rad | I_eff kg m^2 | max abs torque N m | mean abs torque N m |",
        "|---|---:|---:|---:|---:|",
    ]
    for joint, row in summary["joint_summary"].items():
        lines.append(
            "| {joint} | {amin:.6g} to {amax:.6g} | {I:.6g} | {tmax:.6g} | {tmean:.6g} |".format(
                joint=joint,
                amin=row["min_angle_rad"],
                amax=row["max_angle_rad"],
                I=row["effective_inertia_kg_m2"],
                tmax=row["max_abs_estimated_torque_Nm"],
                tmean=row["mean_abs_estimated_torque_Nm"],
            )
        )
    lines += [
        "",
        "## Interpretation",
        "",
        "The current validated hard-only baseline prescribes rigid-body transforms. It does not expose a real motor torque readback.",
        "The reported torque is computed from a coarse downstream inertia estimate and finite-difference angular acceleration.",
        "Since gravity, contacts and silicone are disabled here, constant-speed portions of the trajectory require almost no torque in this estimate.",
        "",
        "A true actuator torque experiment requires a stable torque-driven articulation or a public reaction-force/drive-effort readback path.",
        "",
        "## Outputs",
        "",
        "- `joint_torque_estimate.csv`",
        "- `effective_inertia.json`",
        "- `summary.json`",
        "- `torque_vs_angle.png`",
        "- `torque_vs_time.png`",
    ]
    (out_dir / "torque_report.md").write_text("\n".join(lines) + "\n")


def main() -> None:
    cfg = yaml.safe_load(CONFIG.read_text())
    out_dir = PROJECT / cfg["output"]["results_dir"]
    out_dir.mkdir(parents=True, exist_ok=True)

    baseline_summary = json.loads((PROJECT / cfg["baseline"]["summary_json"]).read_text())
    if baseline_summary.get("drive_mode") != cfg["baseline"]["drive_mode_required"]:
        raise RuntimeError(
            f"Unexpected baseline drive mode: {baseline_summary.get('drive_mode')}; "
            f"expected {cfg['baseline']['drive_mode_required']}"
        )
    audit = json.loads((PROJECT / cfg["baseline"]["physics_audit_json"]).read_text())
    trajectory = read_csv_rows(PROJECT / cfg["baseline"]["joint_trajectory_csv"])
    inertias = compute_effective_inertias(cfg, audit)
    rows = build_torque_rows(cfg, trajectory, inertias)
    if not finite_float_values(rows, ["time_s", "angle_rad", "velocity_rad_s", "acceleration_rad_s2", "estimated_torque_Nm"]):
        raise RuntimeError("Torque estimate contains NaN or Inf")

    write_csv(out_dir / "joint_torque_estimate.csv", rows)
    (out_dir / "effective_inertia.json").write_text(json.dumps(inertias, indent=2))
    plot_torque(rows, out_dir)
    summary = summarize(cfg, baseline_summary, rows, inertias)
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    write_report(out_dir, summary, cfg)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
