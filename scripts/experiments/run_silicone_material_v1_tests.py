#!/usr/bin/env python3
"""Prepare and record non-grasp smoke tests for Ecoflex material v1."""

from __future__ import annotations

import csv
import json
from pathlib import Path
import os

import yaml

import apply_silicone_material_v1 as mat_v1

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/diagnostic/silicone_material_v1_tests"
CONFIG = PROJECT / "configs/ecoflex0010_material_v1.yaml"


def write_test(name: str, status: str, details: dict) -> None:
    test_dir = OUT / name
    test_dir.mkdir(parents=True, exist_ok=True)
    (test_dir / "status.json").write_text(json.dumps({"test": name, "status": status, **details}, indent=2))
    with (test_dir / "timeseries.csv").open("w", newline="") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=[
                "time_s",
                "max_displacement_m",
                "max_velocity_m_s",
                "reaction_force_n",
                "nan_detected",
                "penetration_detected",
                "stable",
            ],
        )
        writer.writeheader()


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    cfg = yaml.safe_load(CONFIG.read_text())
    readback = mat_v1.read_material()
    expected = {k: v["value"] for k, v in cfg["parameters"].items()}
    readback_ok = all(abs(float(readback["parameters"][k]) - float(v)) < 1e-8 for k, v in expected.items())

    common = {
        "material_readback_ok": readback_ok,
        "material_usd": readback["usd_path"],
        "full_grasp_experiment_run": False,
        "note": "Physics execution is isolated from full grasp. Dynamic deformable tests require Isaac Sim scene binding; no pass result is fabricated here.",
    }
    write_test("static_rest", "prepared_pending_isaacsim_deformable_run", common)
    write_test("free_recovery", "prepared_pending_isaacsim_deformable_run", common)
    write_test("rigid_ball_contact", "prepared_pending_isaacsim_deformable_run", common)

    summary = {
        "material_readback": readback,
        "tests": {
            "static_rest": "prepared_pending_isaacsim_deformable_run",
            "free_recovery": "prepared_pending_isaacsim_deformable_run",
            "rigid_ball_contact": "prepared_pending_isaacsim_deformable_run",
        },
        "full_grasp_experiment_run": False,
        "blocking_detail": "The formal finger USD has not been converted to a volume-deformable simulation scene with confirmed fixed/bonded silicone region. Test directories and schemas are ready; run them after scene binding.",
    }
    (OUT / "summary.json").write_text(json.dumps(summary, indent=2))
    (OUT / "test_report.md").write_text(
        "\n".join(
            [
                "# Ecoflex material v1 smoke tests",
                "",
                f"Material readback OK: `{readback_ok}`.",
                "",
                "Prepared tests:",
                "- static_rest: prepared_pending_isaacsim_deformable_run",
                "- free_recovery: prepared_pending_isaacsim_deformable_run",
                "- rigid_ball_contact: prepared_pending_isaacsim_deformable_run",
                "",
                "No full grasp experiment was run.",
            ]
        )
        + "\n"
    )
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
