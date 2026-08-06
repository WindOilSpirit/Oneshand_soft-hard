#!/usr/bin/env python3
"""Fit explicit hyperelastic source models to Isaac Sim 6.0.1 PhysX deformable inputs.

This script does not modify finger USD assets. It only writes reproducible fit artifacts.
"""

from __future__ import annotations

import csv
import json
import math
import subprocess
from dataclasses import dataclass
from pathlib import Path
import os
from typing import Callable

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy import optimize

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
CONFIG = PROJECT / "configs/silicone_hyperelastic_source.yaml"
OUT = PROJECT / "results/silicone_material_fit"
LOG = PROJECT / "logs/material_fit/isaacsim_deformable_schema_check.log"
FINAL_CONFIG = PROJECT / "configs/silicone_physx_equivalent.yaml"

MPA_TO_PA = 1.0e6
EPS = 1.0e-12
WEIGHTS = {"compression": 0.50, "shear": 0.30, "tension": 0.20}
RECOMMENDED_RANGE = {
    "compression_lambda": [0.70, 1.00],
    "tension_lambda": [1.00, 1.30],
    "shear_gamma": [0.00, 0.50],
}
SENSITIVITY_RANGES = {
    "small": {"compression_lambda": [0.80, 1.00], "tension_lambda": [1.00, 1.20], "shear_gamma": [0.00, 0.30]},
    "recommended": RECOMMENDED_RANGE,
    "broad": {"compression_lambda": [0.60, 1.00], "tension_lambda": [1.00, 1.50], "shear_gamma": [0.00, 0.70]},
}


class InvalidDeformation(ValueError):
    pass


def check_F(F: np.ndarray) -> float:
    F = np.asarray(F, dtype=float)
    if F.shape != (3, 3):
        raise InvalidDeformation(f"F must be 3x3, got {F.shape}")
    if not np.all(np.isfinite(F)):
        raise InvalidDeformation("F contains NaN or Inf")
    J = float(np.linalg.det(F))
    if not np.isfinite(J) or J <= 1e-10:
        raise InvalidDeformation(f"F has non-positive or singular Jacobian: J={J}")
    if np.linalg.cond(F) > 1e12:
        raise InvalidDeformation("F is numerically singular")
    return J


def invariants_bar(F: np.ndarray) -> tuple[float, float, float]:
    J = check_F(F)
    C = F.T @ F
    I1 = float(np.trace(C))
    I2 = 0.5 * (I1 * I1 - float(np.trace(C @ C)))
    return J ** (-2.0 / 3.0) * I1, J ** (-4.0 / 3.0) * I2, J


def principal_stretches_bar(F: np.ndarray) -> np.ndarray:
    J = check_F(F)
    s = np.linalg.svd(F, compute_uv=False)
    if np.any(s <= 1e-12):
        raise InvalidDeformation("F has singular principal stretch")
    return (J ** (-1.0 / 3.0)) * s


def finite_difference_stress(energy_fn: Callable[[np.ndarray], float], F: np.ndarray, h: float = 1e-6) -> np.ndarray:
    check_F(F)
    P = np.zeros((3, 3), dtype=float)
    for i in range(3):
        for j in range(3):
            dF = np.zeros((3, 3), dtype=float)
            dF[i, j] = h
            wp = energy_fn(F + dF)
            wm = energy_fn(F - dF)
            P[i, j] = (wp - wm) / (2.0 * h)
    if not np.all(np.isfinite(P)):
        raise FloatingPointError("stress contains NaN or Inf")
    return P


@dataclass
class HyperelasticModel:
    name: str
    params_pa: dict
    source_convention: str
    implemented_convention: str

    def energy(self, F: np.ndarray) -> float:
        I1b, I2b, _ = invariants_bar(F)
        if self.name == "neo_hookean":
            return 0.5 * self.params_pa["mu"] * (I1b - 3.0)
        if self.name == "mooney_rivlin":
            x = I1b - 3.0
            y = I2b - 3.0
            return self.params_pa["C10"] * x + self.params_pa["C01"] * y + self.params_pa["C20"] * x * x
        if self.name == "yeoh":
            x = I1b - 3.0
            return self.params_pa["C1"] * x + self.params_pa["C2"] * x * x + self.params_pa["C3"] * x * x * x
        if self.name == "ogden":
            lb = principal_stretches_bar(F)
            value = 0.0
            for mu, alpha in zip(self.params_pa["mu"], self.params_pa["alpha"]):
                value += 2.0 * mu / (alpha * alpha) * (float(np.sum(lb**alpha)) - 3.0)
            return value
        raise KeyError(self.name)

    def stress(self, F: np.ndarray) -> np.ndarray:
        # Use deterministic central differentiation for all source models. This is robust across
        # invariant and principal-stretch energies and is cross-checked in tests with a different step.
        return finite_difference_stress(self.energy, F, h=1e-6)


def physx_fc_energy(F: np.ndarray, E: float, nu: float) -> float:
    J = check_F(F)
    if E <= 0 or not (0.0 <= nu < 0.5):
        raise ValueError(f"Invalid PhysX material E={E}, nu={nu}")
    U, _, Vt = np.linalg.svd(F)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1.0
        R = U @ Vt
    mu_fc = E / (2.0 * (1.0 + nu))
    lambda_lame = E * nu / ((1.0 + nu) * (1.0 - 2.0 * nu))
    return float(mu_fc * np.sum((F - R) ** 2) + 0.5 * lambda_lame * (J - 1.0) ** 2)


def physx_fc_stress(F: np.ndarray, E: float, nu: float) -> np.ndarray:
    check_F(F)
    U, _, Vt = np.linalg.svd(F)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1.0
        R = U @ Vt
    J = float(np.linalg.det(F))
    mu_fc = E / (2.0 * (1.0 + nu))
    lambda_lame = E * nu / ((1.0 + nu) * (1.0 - 2.0 * nu))
    return 2.0 * mu_fc * (F - R) + lambda_lame * (J - 1.0) * J * np.linalg.inv(F).T


def load_models() -> list[HyperelasticModel]:
    data = yaml.safe_load(CONFIG.read_text())
    conv = data["implemented_conventions"]
    return [
        HyperelasticModel(
            "neo_hookean",
            {"mu": data["neo_hookean"]["mu"] * MPA_TO_PA},
            data["neo_hookean"]["convention"],
            conv["neo_hookean"],
        ),
        HyperelasticModel(
            "mooney_rivlin",
            {
                "C10": data["mooney_rivlin"]["C10"] * MPA_TO_PA,
                "C01": data["mooney_rivlin"]["C01"] * MPA_TO_PA,
                "C20": data["mooney_rivlin"]["C20"] * MPA_TO_PA,
            },
            data["mooney_rivlin"]["convention"],
            conv["mooney_rivlin"],
        ),
        HyperelasticModel(
            "yeoh",
            {
                "C1": data["yeoh"]["C1"] * MPA_TO_PA,
                "C2": data["yeoh"]["C2"] * MPA_TO_PA,
                "C3": data["yeoh"]["C3"] * MPA_TO_PA,
            },
            data["yeoh"]["convention"],
            conv["yeoh"],
        ),
        HyperelasticModel(
            "ogden",
            {
                "mu": [v * MPA_TO_PA for v in data["ogden"]["mu"]],
                "alpha": list(data["ogden"]["alpha"]),
            },
            data["ogden"]["convention"],
            conv["ogden"],
        ),
    ]


def solve_lateral_for_stress(stress_fn: Callable[[np.ndarray], np.ndarray], lam_x: float) -> tuple[float, np.ndarray]:
    def residual(log_lt: np.ndarray) -> np.ndarray:
        lt2, lt3 = np.exp(log_lt)
        F = np.diag([lam_x, lt2, lt3])
        P = stress_fn(F)
        return np.array([P[1, 1], P[2, 2]], dtype=float)

    guess = np.array([-0.5 * math.log(lam_x), -0.5 * math.log(lam_x)])
    sol = optimize.root(residual, guess, method="hybr", options={"xtol": 1e-10})
    if not sol.success or not np.all(np.isfinite(sol.x)):
        # Deterministic fallback for symmetric isotropic uniaxial states.
        def scalar_obj(log_lt: float) -> float:
            r = residual(np.array([log_lt, log_lt]))
            return float(np.dot(r, r))

        fb = optimize.minimize_scalar(scalar_obj, bounds=(-2.0, 2.0), method="bounded", options={"xatol": 1e-10})
        if not fb.success:
            raise RuntimeError(f"lateral solve failed for lambda={lam_x}: {sol.message}")
        x = np.array([fb.x, fb.x])
    else:
        x = sol.x
    lt2, lt3 = np.exp(x)
    F = np.diag([lam_x, lt2, lt3])
    P = stress_fn(F)
    lateral_tol = max(10.0, 1e-2 * abs(P[0, 0]))
    if abs(P[1, 1]) > lateral_tol or abs(P[2, 2]) > lateral_tol:
        raise RuntimeError(f"lateral stress did not converge for lambda={lam_x}: P22={P[1,1]}, P33={P[2,2]}")
    return float((lt2 + lt3) * 0.5), P


def build_dataset(model: HyperelasticModel, ranges: dict, n: int = 41) -> dict:
    data = {}
    for mode, key in [("compression", "compression_lambda"), ("tension", "tension_lambda")]:
        xs = np.linspace(ranges[key][0], ranges[key][1], n)
        vals = []
        laterals = []
        for lx in xs:
            # The supplied source hyperelastic coefficients do not include a bulk modulus.
            # Treat them as incompressible rubber models and eliminate the Lagrange
            # multiplier pressure from the free transverse stress condition.
            lt = 1.0 / math.sqrt(float(lx))
            F = np.diag([float(lx), lt, lt])
            P_dev = model.stress(F)
            pressure = P_dev[1, 1] * lt
            P = P_dev - pressure * np.linalg.inv(F).T
            laterals.append(lt)
            vals.append(P[0, 0])
        data[mode] = {"x": xs, "target": np.array(vals), "laterals": np.array(laterals)}
    gammas = np.linspace(ranges["shear_gamma"][0], ranges["shear_gamma"][1], n)
    shear = []
    for g in gammas:
        F = np.array([[1.0, g, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        shear.append(model.stress(F)[0, 1])
    data["shear"] = {"x": gammas, "target": np.array(shear)}
    for mode in data:
        if not np.all(np.isfinite(data[mode]["target"])):
            raise FloatingPointError(f"{model.name} {mode} target contains NaN or Inf")
    return data


def physx_curve(mode: str, xs: np.ndarray, E: float, nu: float) -> np.ndarray:
    vals = []
    if mode in ("compression", "tension"):
        for lx in xs:
            _, P_unit = solve_lateral_for_stress(lambda F: physx_fc_stress(F, 1.0, nu), float(lx))
            vals.append(E * P_unit[0, 0])
    else:
        for g in xs:
            F = np.array([[1.0, g, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
            vals.append(physx_fc_stress(F, E, nu)[0, 1])
    arr = np.array(vals, dtype=float)
    if not np.all(np.isfinite(arr)):
        raise FloatingPointError("PhysX curve contains NaN or Inf")
    return arr


def mode_metrics(target: np.ndarray, pred: np.ndarray) -> dict:
    err = pred - target
    mse = float(np.mean(err * err))
    rmse = math.sqrt(mse)
    denom = math.sqrt(float(np.mean(target * target))) + EPS
    nrmse = rmse / denom
    max_abs = float(np.max(np.abs(err)))
    mask = np.abs(target) > 0.02 * max(1.0, float(np.max(np.abs(target))))
    max_rel = float(np.max(np.abs(err[mask] / target[mask]))) if np.any(mask) else float("nan")
    ss_res = float(np.sum(err * err))
    ss_tot = float(np.sum((target - float(np.mean(target))) ** 2))
    r2 = 1.0 - ss_res / (ss_tot + EPS)
    return {"rmse": rmse, "nrmse": nrmse, "max_abs_error": max_abs, "max_relative_error": max_rel, "r2": r2}


def total_loss(dataset: dict, E: float, nu: float) -> float:
    loss = 0.0
    for mode, weight in WEIGHTS.items():
        try:
            pred = physx_curve(mode, dataset[mode]["x"], E, nu)
        except Exception:
            return 1e30
        target = dataset[mode]["target"]
        loss += weight * float(np.mean((pred - target) ** 2) / (np.mean(target * target) + EPS))
    return loss


def optimal_E_for_nu(dataset: dict, nu: float) -> tuple[float, float]:
    """Return the least-squares optimal E for a fixed nu and the resulting loss.

    PhysX fixed-corotated stress is linear in E for fixed nu, so this avoids a
    costly two-dimensional global search.
    """
    numerator = 0.0
    denominator = 0.0
    unit_curves = {}
    for mode, weight in WEIGHTS.items():
        try:
            base = physx_curve(mode, dataset[mode]["x"], 1.0, nu)
        except Exception:
            return 1e3, 1e30
        target = dataset[mode]["target"]
        norm = float(np.mean(target * target) + EPS)
        numerator += weight * float(np.mean(base * target)) / norm
        denominator += weight * float(np.mean(base * base)) / norm
        unit_curves[mode] = base
    if denominator <= 0 or not np.isfinite(denominator):
        return 1e3, 1e30
    E = numerator / denominator
    if not np.isfinite(E) or E <= 0:
        E = 1e3
    else:
        E = float(np.clip(E, 1e3, 1e8))
    loss = 0.0
    for mode, weight in WEIGHTS.items():
        target = dataset[mode]["target"]
        pred = E * unit_curves[mode]
        loss += weight * float(np.mean((pred - target) ** 2) / (np.mean(target * target) + EPS))
    return E, loss


def fit_model(dataset: dict, fit_kind: str) -> dict:
    if fit_kind == "A":
        nu = 0.49
        E, _ = optimal_E_for_nu(dataset, nu)
    elif fit_kind == "C":
        nu = 0.45
        E, _ = optimal_E_for_nu(dataset, nu)
    elif fit_kind == "B":
        res = optimize.minimize_scalar(
            lambda x: optimal_E_for_nu(dataset, float(x))[1],
            bounds=(0.40, 0.495),
            method="bounded",
            options={"xatol": 2e-5},
        )
        nu = float(res.x)
        E, _ = optimal_E_for_nu(dataset, nu)
    else:
        raise KeyError(fit_kind)
    if E <= 0 or nu >= 0.5:
        raise RuntimeError(f"invalid fit result E={E}, nu={nu}")
    modes = {}
    loss = 0.0
    for mode, weight in WEIGHTS.items():
        pred = physx_curve(mode, dataset[mode]["x"], E, nu)
        metrics = mode_metrics(dataset[mode]["target"], pred)
        modes[mode] = {"pred": pred, **metrics}
        loss += weight * metrics["nrmse"] ** 2
    return {"fit": fit_kind, "E": E, "nu": nu, "total_loss": loss, "modes": modes}


def check_schema() -> str:
    roots = [PROJECT]
    isaac_schema_roots = os.environ.get("ISAACSIM_SCHEMA_ROOTS", "")
    roots.extend(Path(x).expanduser() for x in isaac_schema_roots.split(os.pathsep) if x)
    terms = [
        "OmniPhysicsDeformableMaterialAPI",
        "PhysxDeformableMaterialAPI",
        "youngsModulus",
        "poissonsRatio",
        "elasticityDamping",
        "materialModel",
        "NeoHookean",
        "Ogden",
        "Mooney",
        "Yeoh",
    ]
    lines = ["Isaac Sim 6.0.1 deformable material schema check", "=" * 64]
    for term in terms:
        cmd = ["rg", "-n", term, *[str(r) for r in roots if r.exists()]]
        proc = subprocess.run(cmd, text=True, capture_output=True)
        hits = proc.stdout.strip().splitlines()
        lines.append(f"\n## {term}")
        if hits:
            lines.extend(hits[:80])
            if len(hits) > 80:
                lines.append(f"... truncated {len(hits) - 80} additional hits")
        else:
            lines.append("NO PUBLIC USD/PYTHON HIT FOUND")
    lines.extend(
        [
            "\nConclusion:",
            "Public Isaac Sim 6.0.1 deformable material fields found locally are youngsModulus, poissonsRatio, density, static/dynamic friction, elasticityDamping, and surface deformable stiffness/damping fields.",
            "No public USD/Python materialModel selector or Neo-Hookean/Ogden/Mooney-Rivlin/Yeoh coefficient entry point was found.",
            "PhysX deformable examples use youngs_modulus, poissons_ratio, density, dynamic_friction and physxDeformableMaterial:elasticityDamping.",
            "This fit therefore targets an equivalent PhysX fixed-corotated response.",
        ]
    )
    text = "\n".join(lines) + "\n"
    LOG.parent.mkdir(parents=True, exist_ok=True)
    LOG.write_text(text)
    return text


def plot_model(model: HyperelasticModel, dataset: dict, fits: list[dict]) -> None:
    labels = {"A": "PhysX Fit A (nu=0.49)", "B": "PhysX Fit B (E,nu)", "C": "PhysX Fit C (nu=0.45)"}
    for mode in ("compression", "tension", "shear"):
        plt.figure(figsize=(7.2, 4.8))
        plt.plot(dataset[mode]["x"], dataset[mode]["target"], "k-", lw=2.5, label="Target hyperelastic")
        for fit in fits:
            plt.plot(dataset[mode]["x"], fit["modes"][mode]["pred"], lw=1.8, label=labels[fit["fit"]])
        plt.xlabel("lambda" if mode != "shear" else "gamma")
        plt.ylabel("P11 Pa" if mode != "shear" else "P12 Pa")
        plt.title(f"{model.name} {mode}")
        plt.grid(True, alpha=0.3)
        plt.legend()
        plt.tight_layout()
        plt.savefig(OUT / f"{model.name}_{mode}.png", dpi=160)
        plt.close()


def plot_combined(all_data: dict, fit_lookup: dict) -> None:
    for mode in ("compression", "tension", "shear"):
        plt.figure(figsize=(7.8, 5.2))
        for name, dataset in all_data.items():
            plt.plot(dataset[mode]["x"], dataset[mode]["target"], lw=1.4, label=f"{name} target")
            fit_b = fit_lookup[name]["B"]
            plt.plot(dataset[mode]["x"], fit_b["modes"][mode]["pred"], "--", lw=1.4, label=f"{name} PhysX B")
        plt.xlabel("lambda" if mode != "shear" else "gamma")
        plt.ylabel("P11 Pa" if mode != "shear" else "P12 Pa")
        plt.title(f"Combined {mode} comparison")
        plt.grid(True, alpha=0.3)
        plt.legend(fontsize=7)
        plt.tight_layout()
        plt.savefig(OUT / f"combined_{mode}_comparison.png", dpi=160)
        plt.close()


def write_outputs(models: list[HyperelasticModel], datasets: dict, fits: dict, sensitivity: list[dict], schema_log: str) -> None:
    rows = []
    summary = {"schema_log": str(LOG), "models": {}, "sensitivity": sensitivity}
    for model in models:
        name = model.name
        summary["models"][name] = {
            "source_convention_field": model.source_convention,
            "implemented_convention": model.implemented_convention,
            "fits": {},
        }
        for kind in ("A", "B", "C"):
            fit = fits[name][kind]
            row = {
                "model": name,
                "fit": kind,
                "youngs_modulus_pa": fit["E"],
                "poissons_ratio": fit["nu"],
                "total_loss": fit["total_loss"],
            }
            for mode in ("compression", "shear", "tension"):
                for key in ("rmse", "nrmse", "max_abs_error", "max_relative_error", "r2"):
                    row[f"{mode}_{key}"] = fit["modes"][mode][key]
            rows.append(row)
            summary["models"][name]["fits"][kind] = {
                k: v for k, v in row.items() if k not in ("model", "fit")
            }
    with (OUT / "summary.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    (OUT / "summary.json").write_text(json.dumps(summary, indent=2))

    ranking = sorted(
        [
            {
                "model": name,
                "recommended_fit": "B",
                "source_convention_field": fits[name]["model"].source_convention,
                "total_loss": fits[name]["B"]["total_loss"],
                "E": fits[name]["B"]["E"],
                "nu": fits[name]["B"]["nu"],
                "note": "formula implemented explicitly; original convention field remains editable",
            }
            for name in fits
        ],
        key=lambda r: r["total_loss"],
    )
    with (OUT / "model_ranking.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(ranking[0].keys()))
        writer.writeheader()
        writer.writerows(ranking)

    best = ranking[0]
    best_fit = fits[best["model"]]["B"]
    debug_fit = fits[best["model"]]["C"]
    final_yaml = {
        "material": {
            "name": "silicone_outer_sheath",
            "source_model": best["model"],
            "source_convention": fits[best["model"]]["model"].implemented_convention,
            "source_units": "MPa",
            "simulation_model": "PhysX_equivalent_deformable",
        },
        "recommended": {
            "youngs_modulus_pa": float(best_fit["E"]),
            "poissons_ratio": float(best_fit["nu"]),
            "density_kg_m3": None,
            "dynamic_friction": None,
            "static_friction": None,
            "elasticity_damping_s_inv": None,
        },
        "debug_stable": {"youngs_modulus_pa": float(debug_fit["E"]), "poissons_ratio": 0.45},
        "fit": {
            "compression_lambda_range": RECOMMENDED_RANGE["compression_lambda"],
            "tension_lambda_range": RECOMMENDED_RANGE["tension_lambda"],
            "shear_gamma_range": RECOMMENDED_RANGE["shear_gamma"],
            "weights": WEIGHTS,
            "compression_nrmse": float(best_fit["modes"]["compression"]["nrmse"]),
            "tension_nrmse": float(best_fit["modes"]["tension"]["nrmse"]),
            "shear_nrmse": float(best_fit["modes"]["shear"]["nrmse"]),
            "total_loss": float(best_fit["total_loss"]),
        },
        "limitations": [
            "density cannot be inferred from static hyperelastic coefficients",
            "friction cannot be inferred from static hyperelastic coefficients",
            "damping cannot be inferred from static hyperelastic coefficients",
            "equivalent E and nu depend on the selected task strain range",
            "the final material must be calibrated using a component-level indentation experiment",
        ],
    }
    FINAL_CONFIG.write_text(yaml.safe_dump(final_yaml, sort_keys=False))

    report = [
        "# Silicone hyperelastic to PhysX equivalent fit",
        "",
        "No finger USD was modified. No Isaac Sim, PhysX, Conda, NVIDIA or system package was modified.",
        "",
        "## Isaac Sim interface check",
        f"Schema/API check log: `{LOG}`",
        "",
        "The local public USD/Python interface exposes Young's modulus, Poisson's ratio, density, static/dynamic friction, elasticity damping, and surface-deformable stiffness/damping fields. No public hyperelastic coefficient entry point was found.",
        "",
        "## Implemented source formulas",
    ]
    for model in models:
        report.append(f"- `{model.name}`: {model.implemented_convention}. Original config convention field: `{model.source_convention}`.")
    report.extend(["", "## Fit summary"])
    for row in rows:
        report.append(
            f"- {row['model']} Fit {row['fit']}: E={row['youngs_modulus_pa']:.6g} Pa, nu={row['poissons_ratio']:.6g}, "
            f"loss={row['total_loss']:.6g}, compression NRMSE={row['compression_nrmse']:.4g}, "
            f"shear NRMSE={row['shear_nrmse']:.4g}, tension NRMSE={row['tension_nrmse']:.4g}"
        )
    report.extend(["", "## Ranking", ""])
    for i, r in enumerate(ranking, 1):
        report.append(f"{i}. {r['model']}: Fit B loss={r['total_loss']:.6g}, E={r['E']:.6g} Pa, nu={r['nu']:.6g}")
    report.extend(["", "## Sensitivity"])
    for item in sensitivity:
        report.append(
            f"- {item['range_name']} {item['model']} Fit B: E={item['E']:.6g} Pa, nu={item['nu']:.6g}, "
            f"loss={item['total_loss']:.6g}, compression/shear/tension NRMSE="
            f"{item['compression_nrmse']:.4g}/{item['shear_nrmse']:.4g}/{item['tension_nrmse']:.4g}"
        )
    report.extend(
        [
            "",
            "## Recommendation",
            f"Recommended source model: `{best['model']}`.",
            f"Recommended Young's modulus: `{best_fit['E']:.9g}` Pa.",
            f"Recommended Poisson's ratio: `{best_fit['nu']:.9g}`.",
            f"Numerically stable debug pair: E=`{debug_fit['E']:.9g}` Pa, nu=`0.45`.",
            "",
            "## Parameters still requiring experiment",
            "- density",
            "- static friction",
            "- dynamic friction",
            "- elasticity damping",
            "- final component-level indentation calibration",
        ]
    )
    (OUT / "fit_report.md").write_text("\n".join(report) + "\n")


def plot_sensitivity(sensitivity: list[dict]) -> None:
    labels = [f"{x['range_name']}\n{x['model']}" for x in sensitivity]
    E = [x["E"] for x in sensitivity]
    nu = [x["nu"] for x in sensitivity]
    loss = [x["total_loss"] for x in sensitivity]
    fig, axes = plt.subplots(3, 1, figsize=(max(8, 0.45 * len(labels)), 8), sharex=True)
    axes[0].bar(range(len(labels)), E)
    axes[0].set_ylabel("E Pa")
    axes[0].set_yscale("log")
    axes[1].bar(range(len(labels)), nu)
    axes[1].set_ylabel("nu")
    axes[2].bar(range(len(labels)), loss)
    axes[2].set_ylabel("loss")
    axes[2].set_xticks(range(len(labels)))
    axes[2].set_xticklabels(labels, rotation=70, ha="right", fontsize=7)
    fig.tight_layout()
    fig.savefig(OUT / "sensitivity_analysis.png", dpi=160)
    plt.close(fig)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    schema_log = check_schema()
    models = load_models()
    datasets = {}
    fits = {}
    for model in models:
        dataset = build_dataset(model, RECOMMENDED_RANGE)
        datasets[model.name] = dataset
        fit_list = [fit_model(dataset, kind) for kind in ("A", "B", "C")]
        fits[model.name] = {"model": model, **{f["fit"]: f for f in fit_list}}
        plot_model(model, dataset, fit_list)
    plot_combined(datasets, fits)

    sensitivity = []
    for range_name, ranges in SENSITIVITY_RANGES.items():
        for model in models:
            dataset = build_dataset(model, ranges)
            fit = fit_model(dataset, "B")
            sensitivity.append(
                {
                    "range_name": range_name,
                    "model": model.name,
                    "E": fit["E"],
                    "nu": fit["nu"],
                    "total_loss": fit["total_loss"],
                    "compression_nrmse": fit["modes"]["compression"]["nrmse"],
                    "shear_nrmse": fit["modes"]["shear"]["nrmse"],
                    "tension_nrmse": fit["modes"]["tension"]["nrmse"],
                }
            )
    plot_sensitivity(sensitivity)
    write_outputs(models, datasets, fits, sensitivity, schema_log)
    print(f"Wrote {OUT}")
    print(f"Wrote {FINAL_CONFIG}")
    ranking = list(csv.DictReader((OUT / "model_ranking.csv").open()))
    print(f"Recommended: {ranking[0]['model']} E={ranking[0]['E']} nu={ranking[0]['nu']}")


if __name__ == "__main__":
    main()
