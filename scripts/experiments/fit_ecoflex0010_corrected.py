#!/usr/bin/env python3
"""Correct Ecoflex 00-10 source convention and fit PhysX equivalent parameters.

This script only writes corrected fit artifacts. It does not modify finger USD assets
or Isaac Sim/PhysX/system packages.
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
from scipy import optimize

import fit_hyperelastic_to_physx as base

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
RAW_CSV = PROJECT / "third_party/Soft-Robotics-Materials-Database/Tensile-Tests-Data/Ecoflex 00-10.csv"
OUT = PROJECT / "results/diagnostic/silicone_material_fit_corrected"
CORRECTED_CONFIG = PROJECT / "configs/silicone_physx_equivalent_corrected.yaml"
SOURCE_CONFIG = PROJECT / "configs/silicone_hyperelastic_source.yaml"
OLD_OUT = PROJECT / "results/silicone_material_fit"

MPA_TO_PA = 1.0e6
OGDEN_MU_MPA = np.array([0.7363, 0.8074, -1.526], dtype=float)
OGDEN_ALPHA = np.array([2.858, 2.604, 2.740], dtype=float)
NEO_MU_MPA = 0.02264
NU_FORMAL = 0.49
NU_DEBUG = 0.45
WEIGHTS = {"compression": 0.50, "shear": 0.30, "tension": 0.20}
CANDIDATES = [68000.0, 72000.0, 77000.0]
RAW_RANGES = {
    "range_10_percent": (0.0, math.log(1.10)),
    "range_20_percent": (0.0, math.log(1.20)),
    "range_30_percent": (0.0, math.log(1.30)),
    "range_50_percent": (0.0, math.log(1.50)),
}

SOURCE_QUALITY = {
    "neo_hookean": {"S": 0.89, "AIC": -175.0, "role": "simple_baseline"},
    "mooney_rivlin": {"S": 0.08, "AIC": -3794.4, "role": "source_paper_candidate"},
    "yeoh": {"S": 0.20, "AIC": -2376.1, "role": "source_paper_candidate"},
    "ogden": {"S": 0.02, "AIC": -5842.3, "role": "primary_hyperelastic_reference"},
}


def neo_true_stress_pa(lam: np.ndarray | float) -> np.ndarray:
    lam = np.asarray(lam, dtype=float)
    return NEO_MU_MPA * MPA_TO_PA * (lam**2 - lam ** (-1.0))


def ogden_true_stress_pa(lam: np.ndarray | float) -> np.ndarray:
    lam = np.asarray(lam, dtype=float)
    sigma_mpa = np.zeros_like(lam, dtype=float)
    for mu, alpha in zip(OGDEN_MU_MPA, OGDEN_ALPHA):
        sigma_mpa += 2.0 * mu * (lam ** (alpha - 1.0) - lam ** (-(alpha / 2.0 + 1.0)))
    return sigma_mpa * MPA_TO_PA


def ogden_source_energy_pa(F: np.ndarray) -> float:
    base.check_F(F)
    stretches = np.linalg.svd(F, compute_uv=False)
    if np.any(stretches <= 0.0):
        raise base.InvalidDeformation("non-positive principal stretch")
    value_mpa = 0.0
    for mu, alpha in zip(OGDEN_MU_MPA, OGDEN_ALPHA):
        value_mpa += mu / alpha * (float(np.sum(stretches**alpha)) - 3.0)
    return value_mpa * MPA_TO_PA


def ogden_simple_shear_pa(gamma: np.ndarray | float) -> np.ndarray:
    gammas = np.asarray(gamma, dtype=float)
    vals = []
    h = 1e-6
    for g in gammas.reshape(-1):
        def w(x: float) -> float:
            F = np.array([[1.0, x, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
            return ogden_source_energy_pa(F)

        vals.append((w(float(g) + h) - w(float(g) - h)) / (2.0 * h))
    return np.asarray(vals, dtype=float).reshape(gammas.shape)


def initial_tangent_moduli() -> dict:
    ogden_e0 = 3.0 * float(np.sum(OGDEN_MU_MPA * OGDEN_ALPHA)) * MPA_TO_PA
    neo_e0 = 3.0 * NEO_MU_MPA * MPA_TO_PA
    return {"ogden_E0_pa": ogden_e0, "neo_hookean_E0_pa": neo_e0}


def physx_uniaxial_true_curve(lam: np.ndarray, E: float, nu: float) -> np.ndarray:
    vals = []
    for lx in np.asarray(lam, dtype=float):
        lt, P = base.solve_lateral_for_stress(lambda F: base.physx_fc_stress(F, 1.0, nu), float(lx))
        J = float(lx * lt * lt)
        sigma_unit = P[0, 0] * float(lx) / J
        vals.append(E * sigma_unit)
    return np.asarray(vals, dtype=float)


def physx_shear_curve(gamma: np.ndarray, E: float, nu: float) -> np.ndarray:
    return base.physx_curve("shear", np.asarray(gamma, dtype=float), E, nu)


def optimal_E_linear(target: np.ndarray, unit: np.ndarray, lo: float = 1e3, hi: float = 1e8) -> tuple[float, dict]:
    target = np.asarray(target, dtype=float)
    unit = np.asarray(unit, dtype=float)
    denom = float(np.dot(unit, unit))
    E = float(np.dot(unit, target) / denom) if denom > 0 else lo
    E = float(np.clip(E, lo, hi))
    pred = E * unit
    return E, metrics(target, pred)


def metrics(target: np.ndarray, pred: np.ndarray) -> dict:
    target = np.asarray(target, dtype=float)
    pred = np.asarray(pred, dtype=float)
    err = pred - target
    rmse = float(math.sqrt(np.mean(err * err)))
    scale = float(math.sqrt(np.mean(target * target)) + base.EPS)
    nrmse = rmse / scale
    ss_res = float(np.sum(err * err))
    ss_tot = float(np.sum((target - float(np.mean(target))) ** 2))
    mask = np.abs(target) > max(1.0, 0.02 * float(np.max(np.abs(target))))
    max_rel = float(np.max(np.abs(err[mask] / target[mask]))) if np.any(mask) else float("nan")
    return {
        "rmse": rmse,
        "nrmse": nrmse,
        "max_abs_error": float(np.max(np.abs(err))),
        "max_relative_error": max_rel,
        "r2": 1.0 - ss_res / (ss_tot + base.EPS),
    }


def load_raw_data() -> dict:
    rows = []
    header = None
    with RAW_CSV.open(newline="") as f:
        reader = csv.reader(f, delimiter=";")
        for row in reader:
            if row[:5] == ["Time (s)", "True Strain", "True Stress (MPa)", "Engineering Strain", "Engineering Stress (MPa)"]:
                header = row[:5]
                continue
            if header and len(row) >= 5 and row[0].strip():
                try:
                    rows.append([float(x) for x in row[:5]])
                except ValueError:
                    pass
    if header is None:
        raise RuntimeError("raw CSV header not found")
    arr = np.asarray(rows, dtype=float)
    data = {
        "time_s": arr[:, 0],
        "true_strain": arr[:, 1],
        "true_stress_pa": arr[:, 2] * MPA_TO_PA,
        "engineering_strain": arr[:, 3],
        "engineering_stress_pa": arr[:, 4] * MPA_TO_PA,
        "header": header,
        "stress_units": "MPa converted to Pa",
    }
    # Add the undeformed point required by the local low-strain fit.
    for key in ("time_s", "true_strain", "true_stress_pa", "engineering_strain", "engineering_stress_pa"):
        data[key] = np.concatenate([[0.0], data[key]])
    if not np.all(np.isfinite(data["true_stress_pa"])):
        raise FloatingPointError("raw true stress contains NaN or Inf")
    return data


def raw_range_fit(raw: dict, nu: float = NU_FORMAL) -> list[dict]:
    rows = []
    true_strain = raw["true_strain"]
    true_stress = raw["true_stress_pa"]
    for name, (lo, hi) in RAW_RANGES.items():
        mask = (true_strain >= lo) & (true_strain <= hi)
        eps = true_strain[mask]
        target = true_stress[mask]
        lam = np.exp(eps)
        unit = physx_uniaxial_true_curve(lam, 1.0, nu)
        E, m = optimal_E_linear(target, unit)
        debug_unit = physx_uniaxial_true_curve(lam, 1.0, NU_DEBUG)
        E_debug, md = optimal_E_linear(target, debug_unit)
        candidate = {}
        for c in CANDIDATES:
            candidate[str(int(c))] = metrics(target, c * unit)
        rows.append(
            {
                "range": name,
                "true_strain_min": lo,
                "true_strain_max": hi,
                "n_points": int(np.count_nonzero(mask)),
                "youngs_modulus_pa": E,
                "poissons_ratio": nu,
                **{f"fit_{k}": v for k, v in m.items()},
                "debug_youngs_modulus_pa": E_debug,
                "debug_poissons_ratio": NU_DEBUG,
                "debug_nrmse": md["nrmse"],
                "candidate_errors": candidate,
            }
        )
    return rows


def task_weighted_ogden_fit(nu: float = NU_FORMAL) -> dict:
    xs_c = np.linspace(0.70, 1.00, 41)
    xs_t = np.linspace(1.00, 1.30, 41)
    gs = np.linspace(0.00, 0.50, 41)
    targets = {
        "compression": ogden_true_stress_pa(xs_c),
        "tension": ogden_true_stress_pa(xs_t),
        "shear": ogden_simple_shear_pa(gs),
    }
    units = {
        "compression": physx_uniaxial_true_curve(xs_c, 1.0, nu),
        "tension": physx_uniaxial_true_curve(xs_t, 1.0, nu),
        "shear": physx_shear_curve(gs, 1.0, nu),
    }
    numerator = 0.0
    denominator = 0.0
    for mode, weight in WEIGHTS.items():
        norm = float(np.mean(targets[mode] * targets[mode]) + base.EPS)
        numerator += weight * float(np.mean(units[mode] * targets[mode])) / norm
        denominator += weight * float(np.mean(units[mode] * units[mode])) / norm
    E = float(np.clip(numerator / denominator, 1e3, 1e8))
    modes = {}
    total = 0.0
    for mode in WEIGHTS:
        m = metrics(targets[mode], E * units[mode])
        modes[mode] = m
        total += WEIGHTS[mode] * m["nrmse"] ** 2
    return {
        "youngs_modulus_pa": E,
        "poissons_ratio": nu,
        "total_loss": total,
        "modes": modes,
        "compression_extrapolated_from_hyperelastic_model": True,
        "shear_extrapolated_from_hyperelastic_model": True,
    }


def deprecated_old_results() -> None:
    OLD_OUT.mkdir(parents=True, exist_ok=True)
    marker = {
        "status": "superseded",
        "reason": "Ogden results using W=sum_i 2*mu_i/alpha_i^2 are invalid for the Ecoflex 00-10 source paper parameter convention.",
        "invalid_result_label": "invalid_for_source_parameter_convention",
        "known_invalid_ogden_projection_pa_approx": 53073,
    }
    (OLD_OUT / "SUPERSEDED_BY_CORRECTED_ECOFLEX0010_FIT.json").write_text(json.dumps(marker, indent=2))


def update_source_config_conventions() -> None:
    data = yaml.safe_load(SOURCE_CONFIG.read_text())
    data["neo_hookean"]["convention"] = "source_paper_uniaxial_true_stress_sigma_true = mu*(lambda^2 - lambda^-1)"
    data["ogden"]["convention"] = "source_paper_W = sum_i mu_i/alpha_i*(lambda_1^alpha_i + lambda_2^alpha_i + lambda_3^alpha_i - 3); uniaxial sigma_true = sum_i 2*mu_i*(lambda^(alpha_i-1) - lambda^(-(alpha_i/2+1)))"
    data["mooney_rivlin"]["convention"] = "source_paper_invariant_model; not used for corrected final recommendation"
    data["yeoh"]["convention"] = "source_paper_invariant_model; not used for corrected final recommendation"
    data["implemented_conventions"]["ogden"] = data["ogden"]["convention"]
    data["implemented_conventions"]["neo_hookean"] = data["neo_hookean"]["convention"]
    SOURCE_CONFIG.write_text(yaml.safe_dump(data, sort_keys=False))


def write_csv(path: Path, rows: list[dict], skip_keys: set[str] | None = None) -> None:
    skip_keys = skip_keys or set()
    flat_rows = []
    for row in rows:
        out = {}
        for k, v in row.items():
            if k in skip_keys:
                continue
            if isinstance(v, dict):
                for kk, vv in v.items():
                    if isinstance(vv, dict):
                        for kkk, vvv in vv.items():
                            out[f"{k}_{kk}_{kkk}"] = vvv
                    else:
                        out[f"{k}_{kk}"] = vv
            else:
                out[k] = v
        flat_rows.append(out)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(flat_rows[0].keys()))
        writer.writeheader()
        writer.writerows(flat_rows)


def plot_raw(raw: dict, rows: list[dict]) -> None:
    plt.figure(figsize=(7.4, 5.0))
    plt.plot(raw["true_strain"], raw["true_stress_pa"], "k.", ms=3, label="Raw true stress data")
    colors = ["#1f77b4", "#2ca02c", "#ff7f0e", "#d62728"]
    for row, color in zip(rows, colors):
        eps = np.linspace(row["true_strain_min"], row["true_strain_max"], 80)
        lam = np.exp(eps)
        pred = physx_uniaxial_true_curve(lam, row["youngs_modulus_pa"], NU_FORMAL)
        plt.plot(eps, pred, color=color, lw=1.8, label=f"{row['range']} E={row['youngs_modulus_pa']:.0f} Pa")
    plt.xlabel("True strain")
    plt.ylabel("True stress Pa")
    plt.title("Ecoflex 00-10 raw data direct PhysX fits")
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(OUT / "true_stress_raw_data_fit.png", dpi=160)
    plt.close()


def plot_ogden(task_fit: dict) -> None:
    lam = np.linspace(0.70, 1.30, 160)
    target = ogden_true_stress_pa(lam)
    pred = physx_uniaxial_true_curve(lam, task_fit["youngs_modulus_pa"], NU_FORMAL)
    plt.figure(figsize=(7.4, 5.0))
    plt.plot(lam, target, "k-", lw=2.4, label="Source-paper Ogden true stress")
    plt.plot(lam, pred, "r--", lw=1.8, label=f"PhysX task weighted E={task_fit['youngs_modulus_pa']:.0f} Pa")
    plt.xlabel("lambda")
    plt.ylabel("True stress Pa")
    plt.title("Corrected Ogden source convention")
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUT / "ogden_source_convention_fit.png", dpi=160)
    plt.close()


def plot_sensitivity(rows: list[dict]) -> None:
    labels = [r["range"] for r in rows]
    E = [r["youngs_modulus_pa"] for r in rows]
    nrmse = [r["fit_nrmse"] for r in rows]
    fig, ax1 = plt.subplots(figsize=(7.4, 4.8))
    ax1.bar(labels, E, color="#4c78a8", alpha=0.8)
    ax1.set_ylabel("E Pa")
    ax2 = ax1.twinx()
    ax2.plot(labels, nrmse, "o-", color="#f58518", label="NRMSE")
    ax2.set_ylabel("NRMSE")
    ax1.set_title("Raw true-stress strain-range sensitivity")
    fig.tight_layout()
    fig.savefig(OUT / "strain_range_sensitivity.png", dpi=160)
    plt.close(fig)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    update_source_config_conventions()
    deprecated_old_results()

    raw = load_raw_data()
    e0 = initial_tangent_moduli()
    raw_rows = raw_range_fit(raw, NU_FORMAL)
    ogden_task = task_weighted_ogden_fit(NU_FORMAL)
    ogden_debug = task_weighted_ogden_fit(NU_DEBUG)
    neo_e0 = e0["neo_hookean_E0_pa"]

    verification = {
        "source": "Toward a Common Framework and Database of Materials for Soft Robotics",
        "material": "Ecoflex_00_10",
        "units": "MPa source parameters converted to Pa",
        "neo_hookean_formula": "sigma_true = mu*(lambda^2 - lambda^-1)",
        "neo_hookean_E0_pa": e0["neo_hookean_E0_pa"],
        "neo_hookean_sigma_lambda_1_pa": float(neo_true_stress_pa(1.0)),
        "ogden_energy_formula": "W=sum_i mu_i/alpha_i*(lambda_1^alpha_i + lambda_2^alpha_i + lambda_3^alpha_i - 3)",
        "ogden_uniaxial_formula": "sigma_true=sum_i 2*mu_i*(lambda^(alpha_i-1)-lambda^(-(alpha_i/2+1)))",
        "ogden_sigma_lambda_1_pa": float(ogden_true_stress_pa(1.0)),
        "ogden_E0_pa": e0["ogden_E0_pa"],
        "old_ogden_2mu_over_alpha2_status": "invalid_for_source_parameter_convention",
        "old_ogden_projection_pa_approx": 53073,
        "raw_csv": str(RAW_CSV),
        "raw_columns": raw["header"],
        "raw_stress_units": raw["stress_units"],
    }
    (OUT / "source_formula_verification.json").write_text(json.dumps(verification, indent=2))

    write_csv(OUT / "raw_data_range_fit.csv", raw_rows)
    ogden_rows = [
        {"fit": "formal_nu_0.49", **{k: v for k, v in ogden_task.items() if k != "modes"}, **{f"{m}_{kk}": vv for m, mm in ogden_task["modes"].items() for kk, vv in mm.items()}},
        {"fit": "debug_nu_0.45", **{k: v for k, v in ogden_debug.items() if k != "modes"}, **{f"{m}_{kk}": vv for m, mm in ogden_debug["modes"].items() for kk, vv in mm.items()}},
        {"fit": "neo_hookean_small_strain_baseline", "youngs_modulus_pa": neo_e0, "poissons_ratio": NU_FORMAL, "total_loss": None},
    ]
    write_csv(OUT / "ogden_corrected_fit.csv", ogden_rows)

    quality_rows = []
    for model, q in SOURCE_QUALITY.items():
        projection = None
        if model == "ogden":
            projection = ogden_task["total_loss"]
        elif model == "neo_hookean":
            projection = "small_strain_baseline_only"
        quality_rows.append({"model": model, **q, "physx_projection_error": projection, "ranking_note": "experimental quality is not replaced by PhysX projection loss"})
    write_csv(OUT / "model_quality_vs_projection.csv", quality_rows)

    recommended = next(r for r in raw_rows if r["range"] == "range_30_percent")
    debug = {"youngs_modulus_pa": recommended["debug_youngs_modulus_pa"], "poissons_ratio": NU_DEBUG}
    config = {
        "source": {
            "material": "Ecoflex_00_10",
            "source_data_type": "true_stress_true_strain",
            "primary_reference": "raw_experimental_data",
            "secondary_reference": "ogden_3_term_source_convention",
        },
        "recommended": {"youngs_modulus_pa": recommended["youngs_modulus_pa"], "poissons_ratio": NU_FORMAL},
        "debug": debug,
        "candidate_sweep_pa": [68000, 72000, 77000],
        "raw_data_range_fit": raw_rows,
        "ogden_task_weighted_fallback": ogden_task,
        "diagnostics": {"free_nu_status": "nu_not_identifiable_from_isochoric_source_data"},
        "limitations": [
            "poisson ratio is not identifiable from the incompressible source data",
            "compression response is extrapolated",
            "shear response is extrapolated",
            "final calibration requires a component-level ball indentation experiment",
        ],
    }
    CORRECTED_CONFIG.write_text(yaml.safe_dump(config, sort_keys=False))

    plot_raw(raw, raw_rows)
    plot_ogden(ogden_task)
    plot_sensitivity(raw_rows)

    report = [
        "# Corrected Ecoflex 00-10 PhysX equivalent fit",
        "",
        "No finger USD was modified. No material was written to the full hand model.",
        "",
        "## Source formulas",
        "- Neo-Hookean source uniaxial true stress: `sigma_true = mu*(lambda^2 - lambda^-1)`.",
        "- Ogden source energy: `W=sum_i mu_i/alpha_i*(lambda_1^alpha_i + lambda_2^alpha_i + lambda_3^alpha_i - 3)`.",
        "- Ogden source uniaxial true stress: `sigma_true=sum_i 2*mu_i*(lambda^(alpha_i-1)-lambda^(-(alpha_i/2+1)))`.",
        "",
        "## Convention correction",
        "The previous `2*mu/alpha^2` Ogden energy is marked `invalid_for_source_parameter_convention` for these source-paper coefficients.",
        f"Corrected Ogden `sigma_true(lambda=1)` = {verification['ogden_sigma_lambda_1_pa']:.6g} Pa.",
        f"Corrected Ogden initial tangent = {e0['ogden_E0_pa']:.6g} Pa.",
        f"Neo-Hookean initial tangent = {e0['neo_hookean_E0_pa']:.6g} Pa.",
        "",
        "## Raw true-stress direct fits",
    ]
    for r in raw_rows:
        report.append(f"- {r['range']}: E={r['youngs_modulus_pa']:.6g} Pa, nu=0.49, NRMSE={r['fit_nrmse']:.5g}, points={r['n_points']}")
    report.extend(
        [
            "",
            "## Ogden task-weighted fallback",
            f"- E={ogden_task['youngs_modulus_pa']:.6g} Pa, nu=0.49, loss={ogden_task['total_loss']:.6g}",
            f"- compression/shear/tension NRMSE={ogden_task['modes']['compression']['nrmse']:.5g}/{ogden_task['modes']['shear']['nrmse']:.5g}/{ogden_task['modes']['tension']['nrmse']:.5g}",
            "- compression_extrapolated_from_hyperelastic_model: true",
            "- shear_extrapolated_from_hyperelastic_model: true",
            "",
            "## Recommendation",
            "Experimental model quality and PhysX projection error are reported separately. Ogden remains the source paper's primary material model; Neo-Hookean is only a small-strain baseline.",
            f"Recommended direct raw-data range: `range_30_percent`, E={recommended['youngs_modulus_pa']:.6g} Pa, nu=0.49.",
            f"Debug stable pair: E={debug['youngs_modulus_pa']:.6g} Pa, nu=0.45.",
        ]
    )
    (OUT / "corrected_fit_report.md").write_text("\n".join(report) + "\n")

    # Final validation guard.
    for path in [
        OUT / "source_formula_verification.json",
        OUT / "raw_data_range_fit.csv",
        OUT / "ogden_corrected_fit.csv",
        OUT / "model_quality_vs_projection.csv",
        CORRECTED_CONFIG,
    ]:
        text = path.read_text()
        if "nan" in text.lower() or "inf" in text.lower():
            raise FloatingPointError(f"{path} contains NaN or Inf text")

    print(f"Wrote corrected results to {OUT}")
    print(f"Wrote corrected config to {CORRECTED_CONFIG}")
    print(f"Recommended E={recommended['youngs_modulus_pa']} Pa, nu={NU_FORMAL}")


if __name__ == "__main__":
    main()
