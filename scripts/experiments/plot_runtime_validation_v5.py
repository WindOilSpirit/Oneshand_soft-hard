#!/usr/bin/env python3
"""Plot v5 runtime validation outputs when CSVs exist."""

from __future__ import annotations

import csv
from pathlib import Path
import os

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
ROOT = PROJECT / "results/runtime_validation_v5"
PLOTS = ROOT / "plots"


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def plot_gravity():
    import matplotlib.pyplot as plt

    PLOTS.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(8, 4.5))
    plotted = False
    for case in ("U1", "U2"):
        path = ROOT / f"{case}_gravity_support/per_step.csv"
        if not path.exists():
            continue
        rows = read_csv(path)
        ax.plot([float(r["simulation_time"]) for r in rows], [float(r["bottom_force_raw"]) for r in rows], label=f"{case} sensor force raw")
        plotted = True
    ax.axhline(0.0306072, color="k", linestyle="--", linewidth=1, label="expected weight N")
    ax.set_xlabel("simulation time (s)")
    ax.set_ylabel("ContactSensor.force raw")
    ax.legend()
    ax.grid(True, alpha=0.3)
    if plotted:
        fig.tight_layout()
        fig.savefig(PLOTS / "gravity_support_force.png", dpi=160)
    plt.close(fig)


def plot_torque():
    import matplotlib.pyplot as plt

    path = ROOT / "torque_api_comparison.csv"
    if not path.exists():
        return
    rows = read_csv(path)
    fig, ax = plt.subplots(figsize=(7, 4.5))
    by_case = {}
    for row in rows:
        by_case.setdefault(row.get("case", "unknown"), []).append(row)
    for case, g in by_case.items():
        numeric = [r for r in g if r.get("target_angle_deg") not in ("", "unavailable") and r.get("theoretical_tau_Nm") not in ("", "unavailable")]
        if not numeric:
            continue
        ax.plot([float(r["target_angle_deg"]) for r in numeric], [float(r["theoretical_tau_Nm"]) for r in numeric], "k--", alpha=0.4)
        projected = [r for r in numeric if r.get("projected_mean_Nm_if_stage_torque") not in ("", "unavailable")]
        if projected:
            ax.plot([float(r["target_angle_deg"]) for r in projected], [float(r["projected_mean_Nm_if_stage_torque"]) for r in projected], marker="o", label=f"{case} projected if stage torque")
    ax.set_xlabel("target angle (deg)")
    ax.set_ylabel("torque (N*m)")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(PLOTS / "single_dof_torque_calibration.png", dpi=160)
    plt.close(fig)


def main():
    plot_gravity()
    plot_torque()
    print({"status": "completed", "plots": str(PLOTS)})


if __name__ == "__main__":
    main()
