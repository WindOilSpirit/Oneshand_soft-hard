#!/usr/bin/env python3
"""Audit low-strain Ecoflex 00-10 raw data uncertainty and zeroing sensitivity."""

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
from scipy import optimize

import fit_ecoflex0010_corrected as corrected

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/diagnostic/silicone_material_fit_uncertainty"
CANDIDATE_CONFIG = PROJECT / "configs/silicone_physx_candidate_set.yaml"
AREA_M2 = 18e-6
LOAD_CELL_N = 1000.0
SMALL_LOAD_MAX_ERROR_N = 0.25
STRESS_UNCERTAINTY_PA = SMALL_LOAD_MAX_ERROR_N / AREA_M2
RANGES = {
    "lambda_1.10": math.log(1.10),
    "lambda_1.20": math.log(1.20),
    "lambda_1.30": math.log(1.30),
    "lambda_1.50": math.log(1.50),
}


def load_raw_without_synthetic_zero() -> dict:
    raw = corrected.load_raw_data()
    # corrected.load_raw_data prepends a synthetic origin. Remove it for this audit.
    return {k: (v[1:] if isinstance(v, np.ndarray) else v) for k, v in raw.items()}


def fit_linear_physx(strain: np.ndarray, stress: np.ndarray, nu: float = corrected.NU_FORMAL) -> tuple[float, dict, np.ndarray]:
    lam = np.exp(strain)
    unit = corrected.physx_uniaxial_true_curve(lam, 1.0, nu)
    E, metrics = corrected.optimal_E_linear(stress, unit)
    return E, metrics, E * unit


def monotonic_positive_start(strain: np.ndarray, stress: np.ndarray) -> int:
    for idx in range(len(stress) - 4):
        window = stress[idx : idx + 5]
        if stress[idx] > 0.0 and np.all(np.diff(window) >= -0.15 * STRESS_UNCERTAINTY_PA):
            return idx
    positive = np.flatnonzero(stress > 0.0)
    return int(positive[0]) if len(positive) else 0


def fit_method_d(strain: np.ndarray, stress: np.ndarray) -> tuple[float, float, float, dict, np.ndarray]:
    first_strain = float(strain[0])
    bounds = [
        (1e3, 2e5),
        (first_strain - 0.02, first_strain + 0.02),
        (-STRESS_UNCERTAINTY_PA, STRESS_UNCERTAINTY_PA),
    ]

    def objective(x: np.ndarray) -> float:
        E, strain_offset, stress_offset = x
        corrected_strain = strain - strain_offset
        if np.any(corrected_strain < -1e-6):
            return 1e30
        pred = corrected.physx_uniaxial_true_curve(np.exp(corrected_strain), E, corrected.NU_FORMAL) + stress_offset
        err = pred - stress
        return float(np.mean(err * err))

    E0, _, _ = fit_linear_physx(strain - first_strain, stress - stress[0])
    x0 = np.array([float(E0), first_strain, float(stress[0])])
    x0[0] = np.clip(x0[0], bounds[0][0], bounds[0][1])
    x0[2] = np.clip(x0[2], bounds[2][0], bounds[2][1])
    res = optimize.minimize(objective, x0, method="L-BFGS-B", bounds=bounds)
    E, strain_offset, stress_offset = [float(v) for v in res.x]
    corrected_strain = strain - strain_offset
    pred = corrected.physx_uniaxial_true_curve(np.exp(corrected_strain), E, corrected.NU_FORMAL) + stress_offset
    return E, strain_offset, stress_offset, corrected.metrics(stress, pred), pred


def run_audit() -> tuple[list[dict], dict]:
    raw = load_raw_without_synthetic_zero()
    strain0 = raw["true_strain"]
    stress0 = raw["true_stress_pa"]
    first_positive_idx = monotonic_positive_start(strain0, stress0)
    rows = []
    predictions = {}
    for range_name, max_strain in RANGES.items():
        methods = {}
        # A: raw axes, no zeroing.
        mask = strain0 <= max_strain
        methods["A_no_rezero"] = (strain0[mask], stress0[mask], 0.0, 0.0)
        # B: subtract first measured point.
        strain_b = strain0 - strain0[0]
        stress_b = stress0 - stress0[0]
        mask = strain_b <= max_strain
        methods["B_first_point_rezero"] = (strain_b[mask], stress_b[mask], float(strain0[0]), float(stress0[0]))
        # C: start at first continuous positive stress segment.
        strain_c0 = strain0[first_positive_idx:]
        stress_c0 = stress0[first_positive_idx:]
        strain_c = strain_c0 - strain_c0[0]
        stress_c = stress_c0 - stress_c0[0]
        mask = strain_c <= max_strain
        methods["C_positive_monotonic_rezero"] = (strain_c[mask], stress_c[mask], float(strain_c0[0]), float(stress_c0[0]))
        for method, (strain, stress, strain_offset, stress_offset) in methods.items():
            if len(strain) < 2:
                continue
            E, m, pred = fit_linear_physx(strain, stress)
            rows.append(
                {
                    "range": range_name,
                    "method": method,
                    "youngs_modulus_pa": E,
                    "rmse": m["rmse"],
                    "nrmse": m["nrmse"],
                    "n_points": int(len(strain)),
                    "strain_offset": strain_offset,
                    "stress_offset_pa": stress_offset,
                    "max_relative_error": m["max_relative_error"],
                    "r2": m["r2"],
                }
            )
            predictions[(range_name, method)] = (strain, stress, pred)
        # D: bounded offset optimization on raw selected data up to first+range.
        mask = strain0 <= (strain0[0] + max_strain)
        strain = strain0[mask]
        stress = stress0[mask]
        if len(strain) >= 3:
            E, strain_offset, stress_offset, m, pred = fit_method_d(strain, stress)
            rows.append(
                {
                    "range": range_name,
                    "method": "D_bounded_offset_fit",
                    "youngs_modulus_pa": E,
                    "rmse": m["rmse"],
                    "nrmse": m["nrmse"],
                    "n_points": int(len(strain)),
                    "strain_offset": strain_offset,
                    "stress_offset_pa": stress_offset,
                    "max_relative_error": m["max_relative_error"],
                    "r2": m["r2"],
                }
            )
            predictions[(range_name, "D_bounded_offset_fit")] = (strain - strain_offset, stress - stress_offset, pred - stress_offset)
    uncertainty = {
        "specimen_cross_section_cm2": 0.18,
        "specimen_cross_section_m2": AREA_M2,
        "load_cell_capacity_n": LOAD_CELL_N,
        "small_load_max_error_n": SMALL_LOAD_MAX_ERROR_N,
        "stress_uncertainty_pa": STRESS_UNCERTAINTY_PA,
        "stress_uncertainty_note": "Worst-case estimate from paper/instrument small-load specification; not per-sample random noise.",
        "first_true_strain": float(strain0[0]),
        "first_true_stress_pa": float(stress0[0]),
        "first_positive_monotonic_index": first_positive_idx,
        "first_positive_monotonic_true_strain": float(strain0[first_positive_idx]),
        "first_positive_monotonic_true_stress_pa": float(stress0[first_positive_idx]),
    }
    return rows, uncertainty, predictions, raw


def write_outputs() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    rows, uncertainty, predictions, raw = run_audit()
    range_sensitivity = {}
    for range_name in RANGES:
        vals = [r["youngs_modulus_pa"] for r in rows if r["range"] == range_name]
        if vals:
            ratio = max(vals) / max(1.0, min(vals))
            range_sensitivity[range_name] = {
                "min_E_pa": min(vals),
                "max_E_pa": max(vals),
                "max_over_min": ratio,
                "low_confidence_due_to_offset_and_measurement_resolution": ratio > 1.30,
            }
    uncertainty["zeroing_sensitivity"] = range_sensitivity
    uncertainty["raw_low_strain_E_19923_status"] = "low_confidence_due_to_offset_and_measurement_resolution"
    (OUT / "measurement_uncertainty.json").write_text(json.dumps(uncertainty, indent=2))
    with (OUT / "raw_low_strain_audit.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    plt.figure(figsize=(7.4, 5.0))
    plt.plot(raw["true_strain"], raw["true_stress_pa"], "k.", ms=3, label="Raw true stress")
    plt.fill_between(
        raw["true_strain"],
        raw["true_stress_pa"] - STRESS_UNCERTAINTY_PA,
        raw["true_stress_pa"] + STRESS_UNCERTAINTY_PA,
        color="#f58518",
        alpha=0.22,
        label=f"+/- {STRESS_UNCERTAINTY_PA:.0f} Pa worst-case",
    )
    plt.xlim(0, math.log(1.5) * 1.08)
    plt.xlabel("True strain")
    plt.ylabel("True stress Pa")
    plt.title("Ecoflex 00-10 low-strain measurement uncertainty")
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUT / "raw_low_strain_audit.png", dpi=160)
    plt.close()

    fig, axes = plt.subplots(2, 2, figsize=(10.5, 7.5), sharey=True)
    for ax, range_name in zip(axes.flat, RANGES):
        for method in ("A_no_rezero", "B_first_point_rezero", "C_positive_monotonic_rezero", "D_bounded_offset_fit"):
            key = (range_name, method)
            if key not in predictions:
                continue
            strain, stress, pred = predictions[key]
            ax.plot(strain, stress, ".", ms=3, alpha=0.55)
            ax.plot(strain, pred, lw=1.4, label=method.replace("_", " "))
        ax.set_title(range_name)
        ax.grid(True, alpha=0.3)
    for ax in axes[:, 0]:
        ax.set_ylabel("stress Pa")
    for ax in axes[-1, :]:
        ax.set_xlabel("corrected/used true strain")
    axes[0, 0].legend(fontsize=6)
    fig.tight_layout()
    fig.savefig(OUT / "rezeroing_comparison.png", dpi=160)
    plt.close(fig)

    candidate_cfg = {
        "candidates": {
            "raw_low_strain_apparent": {
                "youngs_modulus_pa": 20000,
                "poissons_ratio_formal": 0.49,
                "poissons_ratio_debug": 0.45,
                "confidence": "low",
            },
            "task_weighted_ogden_projection": {
                "youngs_modulus_pa": 50000,
                "poissons_ratio_formal": 0.49,
                "poissons_ratio_debug": 0.45,
                "confidence": "medium",
            },
            "ogden_initial_tangent": {
                "youngs_modulus_pa": 76725,
                "poissons_ratio_formal": 0.49,
                "poissons_ratio_debug": 0.45,
                "confidence": "medium",
            },
        },
        "notes": [
            "none of these is the final component-calibrated value",
            "final selection requires rigid-ball indentation data",
        ],
    }
    CANDIDATE_CONFIG.write_text(yaml.safe_dump(candidate_cfg, sort_keys=False))

    report = [
        "# Ecoflex 00-10 low-strain uncertainty audit",
        "",
        f"Specimen area: 0.18 cm^2 = {AREA_M2:.8g} m^2.",
        f"Small-load worst-case error: {SMALL_LOAD_MAX_ERROR_N} N.",
        f"Stress uncertainty estimate: {STRESS_UNCERTAINTY_PA:.6g} Pa.",
        "",
        "This is a worst-case estimate from the instrument/paper specification, not a measured random-noise value at every data point.",
        "",
        f"First measured true strain is {uncertainty['first_true_strain']:.6g}; first measured true stress is {uncertainty['first_true_stress_pa']:.6g} Pa.",
        "",
        "## Zeroing sensitivity",
    ]
    for range_name, s in range_sensitivity.items():
        report.append(
            f"- {range_name}: E range {s['min_E_pa']:.6g}..{s['max_E_pa']:.6g} Pa, "
            f"max/min={s['max_over_min']:.3g}, status="
            f"{'low_confidence_due_to_offset_and_measurement_resolution' if s['low_confidence_due_to_offset_and_measurement_resolution'] else 'within_30_percent'}"
        )
    report.extend(
        [
            "",
            "`E=19923 Pa` is an apparent low-strain fit and is not a final material parameter.",
            "The first stability-test candidate remains `E=50000 Pa, nu=0.45`; this is not a completed material calibration.",
        ]
    )
    (OUT / "uncertainty_report.md").write_text("\n".join(report) + "\n")
    print(f"Wrote {OUT}")
    print(f"Wrote {CANDIDATE_CONFIG}")


if __name__ == "__main__":
    write_outputs()
