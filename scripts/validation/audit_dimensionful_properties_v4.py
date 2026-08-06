#!/usr/bin/env python3
"""Build the v4 dimension conversion table and mark old torque results invalid."""

from __future__ import annotations

import csv
from pathlib import Path
import os

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/validated/unit_timing_v4"
L = 0.001
M = 1.0


def row(prim, attr, raw, dim, formula, converted, expected, source, line, status):
    ratio = ""
    if expected not in (None, "", 0) and converted not in (None, ""):
        ratio = float(converted) / float(expected)
    return {
        "prim_path": prim,
        "attribute_name": attr,
        "raw_authored_value": raw,
        "physical_dimension": dim,
        "conversion_formula": formula,
        "converted_SI_value": converted,
        "expected_SI_value": expected,
        "ratio_to_expected": ratio,
        "source_file": source,
        "source_line": line,
        "status": status,
    }


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = [
        row("stage", "metersPerUnit", L, "length scale", "L", L, 0.001, "run_bending_with_silicone_real_torque_v1.py", 453, "confirmed"),
        row("stage", "kilogramsPerUnit", M, "mass scale", "M", M, 1.0, "missing_authoring", "", "must_author_explicitly"),
        row("geometry", "length", "x_stage", "length", "length_SI = length_stage * L", "", "", "USD geometry", "", "formula"),
        row("xform", "translation", "x_stage", "length", "translation_SI = translation_stage * L", "", "", "USD xformOps", "", "formula"),
        row("joint", "localPos0/localPos1", "x_stage", "length", "localPos_SI = localPos_stage * L", "", "", "USD joint attrs", "", "formula"),
        row("linear_joint", "lowerLimit/upperLimit", "x_stage", "length", "limit_SI = limit_stage * L", "", "", "USD joint attrs", "", "formula"),
        row("collider", "contactOffset", 0.0001, "length", "contactOffset_SI = raw * L", 0.0001 * L, "", "run_bending_with_silicone_real_torque_v1.py", 487, "old_value_invalid_for_new_runs"),
        row("collider", "restOffset", 0.0, "length", "restOffset_SI = raw * L", 0.0, "", "run_bending_with_silicone_real_torque_v1.py", 488, "old_value"),
        row("clearance", "minimum_clearance", "c_stage", "length", "clearance_stage = clearance_SI / L", "", "", "v4 design", "", "formula"),
        row("/World/PhysicsScene", "gravityMagnitude", 9810.0, "acceleration", "gravity_stage = gravity_SI / L", 9.81, 9.81, "v4", "", "u1_target"),
        row("rigid", "mass", "m_stage", "mass", "mass_SI = raw * M", "", "", "MassAPI", "", "formula"),
        row("rigid", "centerOfMass", "x_stage", "length", "COM_SI = raw * L", "", "", "MassAPI", "", "formula"),
        row("rigid", "diagonalInertia", "I_stage", "inertia", "inertia_SI = raw * M * L^2", "", "", "MassAPI", "", "formula"),
        row("/World/Materials/Ecoflex", "density", 1.04e-6, "density", "density_stage = density_SI * L^3 / M", 1040.0, 1040.0, "v4", "", "u1_target"),
        row("/World/Materials/Ecoflex", "youngsModulus", 55.0, "pressure", "youngs_stage = youngs_SI * L / M", 55000.0, 55000.0, "v4", "", "u1_target"),
        row("/World/Materials/Ecoflex", "elasticityDamping", 0.1, "schema-defined damping", "schema-defined; held at baseline pending runtime validation", 0.1, 0.1, "material_readback", "", "not_scaled"),
        row("material", "rigid dynamic friction", 0.8, "dimensionless", "unchanged", 0.8, 0.8, "v4", "", "dimensionless"),
        row("material", "deformable dynamic friction", 0.8, "dimensionless", "unchanged", 0.8, 0.8, "v4", "", "dimensionless"),
        row("drive", "linear stiffness", "k_stage", "force/length", "k_stage = k_SI / M", "", "", "dimension table", "", "formula"),
        row("drive", "angular stiffness", "k_stage", "torque/radian", "angular_stiffness_stage = angular_stiffness_SI / (M * L^2)", "", "", "dimension table", "", "formula"),
        row("drive", "linear damping", "c_stage", "force/(length/s)", "linear_damping_stage = damping_SI / M", "", "", "dimension table", "", "formula"),
        row("drive", "angular damping", "c_stage", "torque/(rad/s)", "angular_damping_stage = damping_SI / (M * L^2)", "", "", "dimension table", "", "formula"),
        row("drive", "force limit", "F_stage", "force", "force_stage = force_SI / (M * L)", "", "", "dimension table", "", "formula"),
        row("drive", "torque/maxForce limit", "tau_stage", "torque", "torque_stage = torque_SI / (M * L^2)", "", "", "dimension table", "", "formula"),
        row("solver", "maximum depenetration velocity", "v_stage", "velocity", "velocity_stage = velocity_SI / L", "", "", "dimension table", "", "formula"),
        row("state", "linear velocity", "v_stage", "velocity", "velocity_SI = velocity_stage * L", "", "", "runtime", "", "formula"),
        row("state", "angular velocity", "w", "angular velocity", "angular_velocity_SI = raw", "", "", "runtime", "", "radian_is_dimensionless"),
    ]
    with (OUT / "dimension_table.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    invalid = OUT / "old_results_invalid_for_physical_interpretation.txt"
    invalid.write_text(
        "invalid_for_physical_interpretation_due_to_unit_and_timestep_mismatch\n"
        "Applies to legacy theta2 torque/contact/render conclusions produced before unit_timing_v4.\n"
        "Old files are not deleted or modified.\n"
    )
    (OUT / "dimension_audit.md").write_text(
        "# Dimension Audit v4\n\n"
        "- Old physical torque/contact interpretations are marked invalid due to unit and timestep mismatch.\n"
        "- Full conversion table: `dimension_table.csv`.\n"
        "- Core U1 formulas: density_stage = density_SI * L^3 / M; youngs_stage = youngs_SI * L / M; gravity_stage = gravity_SI / L; inertia_stage = inertia_SI / (M * L^2).\n"
    )
    print(OUT / "dimension_table.csv")


if __name__ == "__main__":
    main()
