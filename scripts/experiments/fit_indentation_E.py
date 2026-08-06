#!/usr/bin/env python3
"""Fit E from rigid-ball indentation curves once experimental data are available."""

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
CONFIG = PROJECT / "configs/ball_indentation_calibration.yaml"
EXPERIMENT_TEMPLATE = PROJECT / "data/experimental_ball_indentation_template.csv"


def read_curve(path: Path) -> tuple[np.ndarray, np.ndarray]:
    disp = []
    force = []
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            if not row.get("displacement_m") or not row.get("force_n"):
                continue
            disp.append(float(row["displacement_m"]))
            force.append(float(row["force_n"]))
    return np.asarray(disp, dtype=float), np.asarray(force, dtype=float)


def read_sim_curve(path: Path) -> tuple[np.ndarray, np.ndarray]:
    disp = []
    force = []
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            disp.append(float(row["actual_ball_displacement_m"]))
            force.append(float(row["reaction_force_n"]))
    return np.asarray(disp, dtype=float), np.asarray(force, dtype=float)


def main() -> None:
    cfg = yaml.safe_load(CONFIG.read_text())
    out_dir = PROJECT / cfg["output_dir"]
    exp_path = EXPERIMENT_TEMPLATE
    exp_disp, exp_force = read_curve(exp_path)
    sim_rows = []
    for E in cfg["scan"]["E_pa"]:
        curve = out_dir / f"E_{int(E)}" / "force_displacement.csv"
        if not curve.exists():
            continue
        disp, force = read_sim_curve(curve)
        if len(disp) > 0:
            sim_rows.append({"E": float(E), "disp": disp, "force": force})

    fit_out = out_dir / "indentation_fit_status.json"
    out_dir.mkdir(parents=True, exist_ok=True)
    if len(exp_disp) == 0:
        status = {
            "final_E_pending_experiment": True,
            "experimental_template": str(exp_path),
            "available_simulated_curves": [r["E"] for r in sim_rows],
            "message": "No experimental displacement_m,force_n rows found. Only prediction curves can be plotted.",
        }
        fit_out.write_text(json.dumps(status, indent=2))
        if sim_rows:
            plt.figure(figsize=(7.2, 4.8))
            for r in sim_rows:
                plt.plot(r["disp"], r["force"], label=f"E={r['E']:.0f} Pa")
            plt.xlabel("displacement m")
            plt.ylabel("force N")
            plt.title("Predicted ball indentation curves")
            plt.grid(True, alpha=0.3)
            plt.legend(fontsize=7)
            plt.tight_layout()
            plt.savefig(out_dir / "predicted_force_displacement_curves.png", dpi=160)
            plt.close()
        print(json.dumps(status, indent=2))
        return

    results = []
    for r in sim_rows:
        pred = np.interp(exp_disp, r["disp"], r["force"])
        rmse = float(math.sqrt(np.mean((pred - exp_force) ** 2)))
        results.append({"E": r["E"], "rmse_force_n": rmse})
    best = min(results, key=lambda x: x["rmse_force_n"]) if results else None
    status = {
        "final_E_pending_experiment": False,
        "best_discrete_E_pa": None if best is None else best["E"],
        "rmse_by_E": results,
        "interpolation_note": "Use the best neighboring scan values for a refined rerun/interpolation after simulation curves are available.",
    }
    fit_out.write_text(json.dumps(status, indent=2))
    print(json.dumps(status, indent=2))


if __name__ == "__main__":
    main()
