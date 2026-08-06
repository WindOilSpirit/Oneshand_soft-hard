#!/usr/bin/env python3
"""Plot v3 contact/torque diagnostics from generated CSV files."""

from __future__ import annotations

import csv
import math
from pathlib import Path
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
ROOT = PROJECT / "results/contact_torque_v3"
PLOTS = ROOT / "plots"
CASES = ("B0_hardware_only", "B1_silicone_no_coupling", "H00_root_attachment_part1_contact")


def load_case(case):
    path = ROOT / case / "joint_torque_timeseries.csv"
    if not path.exists():
        return []
    with path.open() as f:
        return list(csv.DictReader(f))


def arr(rows, key):
    vals = []
    for row in rows:
        value = row.get(key, "")
        if value == "unavailable" or value == "":
            vals.append(np.nan)
        else:
            vals.append(float(value))
    return np.array(vals, dtype=float)


def plot_time(rows_by_case, ykey, ylabel, name):
    plt.figure(figsize=(9, 4.8), dpi=160)
    for case, rows in rows_by_case.items():
        if not rows:
            continue
        plt.plot(arr(rows, "simulation_time_s"), arr(rows, ykey), linewidth=1.0, label=case)
    plt.xlabel("simulation time (s)")
    plt.ylabel(ylabel)
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(PLOTS / name)
    plt.close()


def plot_angle(rows_by_case):
    plt.figure(figsize=(8, 5), dpi=160)
    for case, rows in rows_by_case.items():
        if not rows:
            continue
        angle = np.degrees(arr(rows, "actual_position_rad"))
        torque = arr(rows, "measured_projected_joint_force_Nm")
        phases = [r["trajectory_phase"] for r in rows]
        bend = np.array([p == "bend" for p in phases])
        ret = np.array([p == "return" for p in phases])
        plt.plot(angle[bend], torque[bend], linewidth=1.0, label=f"{case} bend")
        plt.plot(angle[ret], torque[ret], linewidth=1.0, linestyle="--", label=f"{case} return")
    plt.xlabel("actual theta2 angle (deg)")
    plt.ylabel("projected joint force/torque (N m)")
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=7)
    plt.tight_layout()
    plt.savefig(PLOTS / "torque_vs_angle_bend_return.png")
    plt.close()


def plot_difference(rows_by_case):
    b0 = rows_by_case.get("B0_hardware_only") or []
    h = rows_by_case.get("H00_root_attachment_part1_contact") or []
    if not b0 or not h:
        return
    n = min(len(b0), len(h))
    angle = np.degrees(arr(h[:n], "actual_position_rad"))
    diff = arr(h[:n], "measured_projected_joint_force_Nm") - arr(b0[:n], "measured_projected_joint_force_Nm")
    phases = [r["trajectory_phase"] for r in h[:n]]
    bend = np.array([p == "bend" for p in phases])
    ret = np.array([p == "return" for p in phases])
    plt.figure(figsize=(8, 5), dpi=160)
    plt.plot(angle[bend], diff[bend], linewidth=1.0, label="H00-B0 bend")
    plt.plot(angle[ret], diff[ret], linewidth=1.0, linestyle="--", label="H00-B0 return")
    plt.xlabel("actual theta2 angle (deg)")
    plt.ylabel("projected torque difference (N m)")
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(PLOTS / "h00_minus_b0_torque_difference_vs_angle.png")
    plt.close()


def main():
    PLOTS.mkdir(parents=True, exist_ok=True)
    rows_by_case = {case: load_case(case) for case in CASES}
    plot_time(rows_by_case, "commanded_position_rad", "commanded theta2 angle (rad)", "target_angle_vs_time.png")
    plot_time(rows_by_case, "actual_position_rad", "actual theta2 angle (rad)", "actual_angle_vs_time.png")
    plot_time(rows_by_case, "actual_velocity_rad_s", "actual velocity (rad/s)", "actual_velocity_vs_time.png")
    plot_time(rows_by_case, "finite_difference_velocity_rad_s", "finite-difference velocity (rad/s)", "finite_difference_velocity_vs_time.png")
    plot_time(rows_by_case, "measured_projected_joint_force_Nm", "projected joint force/torque (N m)", "projected_torque_vs_time.png")
    plot_time(rows_by_case, "incoming_joint_torque_projected_to_theta2_axis", "incoming projected torque (N m)", "incoming_projected_torque_vs_time.png")
    plot_time(rows_by_case, "contact_impulse_part1_silicone", "contact impulse (N s)", "contact_impulse_vs_time.png")
    plot_angle(rows_by_case)
    plot_difference(rows_by_case)
    print(PLOTS)


if __name__ == "__main__":
    main()
