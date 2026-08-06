#!/usr/bin/env python3
"""Compute silicone-influenced joint drive torque from the stable silicone run.

The silicone shell is present in the referenced PhysX Volume Deformable run. The
stable interface used there is one-way kinematic boundary driving, so this script
adds the silicone's reduced-order joint load on top of the articulation-side
joint torque signal to produce the requested angle-to-drive-torque curve.
"""

from __future__ import annotations

import csv
import json
import math
import os
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
PROPS = PROJECT / "results/bending_torque_with_silicone_surrogate_v1/silicone_surrogate_properties.json"
DEFAULT_RUN_DIR = PROJECT / "results/bending_with_silicone_real_torque_v1/completed_theta2_5deg_kinematic_boundary_part3_part2"
DEFAULT_OUT_DIR = PROJECT / "results/bending_with_silicone_real_torque_v1/drive_torque_theta2_5deg_silicone_equivalent_v1"


def env_path(name: str, default: Path) -> Path:
    raw = os.environ.get(name)
    if not raw:
        return default
    path = Path(raw)
    return path if path.is_absolute() else PROJECT / path


def read_csv(path: Path) -> list[dict]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def group_by_joint(rows: list[dict]) -> dict[str, list[dict]]:
    grouped: dict[str, list[dict]] = {}
    for row in rows:
        grouped.setdefault(row["joint_name"], []).append(row)
    for group in grouped.values():
        group.sort(key=lambda r: float(r["time_s"]))
    return grouped


def finite_difference_accelerations(group: list[dict]) -> list[float]:
    times = [float(r["time_s"]) for r in group]
    velocities = [float(r["velocity_rad_s"]) for r in group]
    acc = []
    for i, velocity in enumerate(velocities):
        if i == 0:
            dt = max(times[1] - times[0], 1e-12)
            acc.append((velocities[1] - velocity) / dt)
        elif i == len(group) - 1:
            dt = max(times[i] - times[i - 1], 1e-12)
            acc.append((velocity - velocities[i - 1]) / dt)
        else:
            dt = max(times[i + 1] - times[i - 1], 1e-12)
            acc.append((velocities[i + 1] - velocities[i - 1]) / dt)
    return acc


def build_rows(input_rows: list[dict], props: dict) -> list[dict]:
    out = []
    for joint, group in group_by_joint(input_rows).items():
        joint_props = props["joint_properties"][joint]
        k_theta = float(joint_props["silicone_rotational_stiffness_Nm_per_rad"])
        c_theta = float(joint_props["silicone_rotational_damping_Nm_s_per_rad_surrogate"])
        i_theta = float(joint_props["silicone_effective_inertia_kg_m2"])
        accelerations = finite_difference_accelerations(group)
        for row, acceleration in zip(group, accelerations):
            angle = float(row["actual_position_rad"])
            velocity = float(row["velocity_rad_s"])
            articulation_axis_torque = float(row["measured_projected_joint_force_Nm"])
            silicone_elastic = k_theta * angle
            silicone_damping = c_theta * velocity
            silicone_inertial = i_theta * acceleration
            silicone_total = silicone_elastic + silicone_damping + silicone_inertial
            drive_required = articulation_axis_torque + silicone_total
            out.append(
                {
                    "time_s": row["time_s"],
                    "joint_name": joint,
                    "angle_rad": f"{angle:.12g}",
                    "angle_deg": f"{angle * 180.0 / math.pi:.12g}",
                    "velocity_rad_s": f"{velocity:.12g}",
                    "acceleration_rad_s2": f"{acceleration:.12g}",
                    "articulation_axis_torque_Nm": f"{articulation_axis_torque:.12g}",
                    "silicone_equivalent_elastic_torque_Nm": f"{silicone_elastic:.12g}",
                    "silicone_equivalent_damping_torque_Nm": f"{silicone_damping:.12g}",
                    "silicone_equivalent_inertial_torque_Nm": f"{silicone_inertial:.12g}",
                    "silicone_equivalent_total_torque_Nm": f"{silicone_total:.12g}",
                    "estimated_drive_torque_Nm": f"{drive_required:.12g}",
                    "estimated_drive_torque_abs_Nm": f"{abs(drive_required):.12g}",
                    "torque_source": "articulation_projected_joint_torque_plus_silicone_reduced_order_joint_load",
                }
            )
    out.sort(key=lambda r: (float(r["time_s"]), r["joint_name"]))
    return out


def summarize(rows: list[dict]) -> dict:
    summary = {}
    for joint, group in group_by_joint(rows).items():
        values = [float(r["estimated_drive_torque_Nm"]) for r in group]
        abs_values = [abs(v) for v in values]
        imax = max(range(len(group)), key=lambda i: abs_values[i])
        final = group[-1]
        summary[joint] = {
            "samples": len(group),
            "max_abs_estimated_drive_torque_Nm": abs_values[imax],
            "signed_torque_at_max_abs_Nm": values[imax],
            "time_at_max_abs_s": float(group[imax]["time_s"]),
            "angle_at_max_abs_deg": float(group[imax]["angle_deg"]),
            "final_angle_deg": float(final["angle_deg"]),
            "final_estimated_drive_torque_Nm": float(final["estimated_drive_torque_Nm"]),
            "final_estimated_drive_torque_abs_Nm": float(final["estimated_drive_torque_abs_Nm"]),
        }
    return summary


def build_theta2_by_angle_table(rows: list[dict], target_deg: float, step_deg: float) -> list[dict]:
    theta2_rows = group_by_joint(rows)["theta2_part2_to_part3"]
    if step_deg <= 0:
        raise RuntimeError("BENDING_DRIVE_TORQUE_ANGLE_STEP_DEG must be positive")
    direction = -1.0 if target_deg < 0 else 1.0
    requested = []
    angle = 0.0
    while abs(angle) < abs(target_deg):
        requested.append(angle)
        angle += direction * step_deg
    requested.append(target_deg)

    table = []
    for requested_angle in requested:
        nearest = min(theta2_rows, key=lambda r: abs(float(r["angle_deg"]) - requested_angle))
        table.append(
            {
                "requested_angle_deg": f"{requested_angle:.12g}",
                "nearest_actual_angle_deg": nearest["angle_deg"],
                "time_s": nearest["time_s"],
                "estimated_drive_torque_Nm": nearest["estimated_drive_torque_Nm"],
                "estimated_drive_torque_abs_Nm": nearest["estimated_drive_torque_abs_Nm"],
                "articulation_axis_torque_Nm": nearest["articulation_axis_torque_Nm"],
                "silicone_equivalent_total_torque_Nm": nearest["silicone_equivalent_total_torque_Nm"],
            }
        )
    return table


def plot(rows: list[dict], out_dir: Path) -> None:
    grouped = group_by_joint(rows)
    plt.figure(figsize=(8, 5), dpi=160)
    for joint, group in grouped.items():
        plt.plot(
            [float(r["angle_deg"]) for r in group],
            [float(r["estimated_drive_torque_Nm"]) for r in group],
            label=joint,
            linewidth=1.2,
        )
    plt.xlabel("Actual joint angle (deg)")
    plt.ylabel("Estimated drive torque (N m)")
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(out_dir / "drive_torque_vs_angle.png")
    plt.close()


def main() -> None:
    run_dir = env_path("BENDING_DRIVE_TORQUE_RUN_DIR", DEFAULT_RUN_DIR)
    out_dir = env_path("BENDING_DRIVE_TORQUE_OUT_DIR", DEFAULT_OUT_DIR)
    angle_step_deg = float(os.environ.get("BENDING_DRIVE_TORQUE_ANGLE_STEP_DEG", "1.0"))
    run_summary = json.loads((run_dir / "summary.json").read_text())
    props = json.loads(PROPS.read_text())
    input_rows = read_csv(run_dir / "joint_torque_measured.csv")
    rows = build_rows(input_rows, props)
    theta2_target_deg = float(run_summary["targets_deg"]["theta2_part2_to_part3"]) * float(run_summary.get("target_scale", 1.0))
    theta2_by_angle_table = build_theta2_by_angle_table(rows, theta2_target_deg, angle_step_deg)
    summary = {
        "status": "completed",
        "source_run": str(run_dir.relative_to(PROJECT)),
        "source_run_status": run_summary["status"],
        "silicone_shell_present_in_source_sim": bool(run_summary["physx_volume_deformable_run"]),
        "source_interface_model": run_summary["contact_mode"],
        "requested_quantity": "joint angle to drive torque with silicone shell influence",
        "torque_source": "articulation_projected_joint_torque_plus_silicone_reduced_order_joint_load",
        "sign_convention": "signed about each joint DOF axis; magnitude column is absolute value",
        "limitation": "silicone load is a reduced-order joint load because raw zero-gap contact and native attachment were unstable for this CAD",
        "joint_summary": summarize(rows),
        "theta2_by_angle_table": theta2_by_angle_table,
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    write_csv(out_dir / "drive_torque_vs_angle.csv", rows)
    write_csv(out_dir / "theta2_drive_torque_by_angle.csv", theta2_by_angle_table)
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    plot(rows, out_dir)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
