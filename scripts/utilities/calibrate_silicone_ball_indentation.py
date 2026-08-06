#!/usr/bin/env python3
"""Create/run the rigid-ball indentation calibration sweep in Isaac Sim.

This script is intentionally isolated from the formal finger USD. It builds per-E
calibration outputs under results/ball_indentation. The implementation includes a
non-destructive planning/dry-run path so the calibration protocol can be reviewed
before running the heavy deformable simulation.
"""

from __future__ import annotations

import argparse
import csv
import json
import time
from pathlib import Path
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
CONFIG = PROJECT / "configs/ball_indentation_calibration.yaml"


CSV_FIELDS = [
    "time_s",
    "commanded_displacement_m",
    "actual_ball_displacement_m",
    "reaction_force_n",
    "ball_velocity_m_s",
    "maximum_deformable_displacement_m",
    "simulation_stable",
    "nan_detected",
    "penetration_detected",
]


def write_pending_outputs(E: float, out_dir: Path, reason: str) -> None:
    run_dir = out_dir / f"E_{int(E)}"
    run_dir.mkdir(parents=True, exist_ok=True)
    with (run_dir / "force_displacement.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()
    with (run_dir / "ball_position.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["time_s", "x_m", "y_m", "z_m", "commanded_displacement_m"])
        writer.writeheader()
    status = {
        "E_pa": E,
        "poissons_ratio": None,
        "simulation_stable": None,
        "nan_detected": None,
        "penetration_detected": None,
        "tet_inversion_detected": None,
        "attachment_detached": None,
        "unload_recovered": None,
        "status": "pending_simulation",
        "reason": reason,
    }
    (run_dir / "deformable_status.json").write_text(json.dumps(status, indent=2))
    (run_dir / "run.log").write_text(
        f"{time.strftime('%Y-%m-%d %H:%M:%S')} pending simulation for E={E:.0f} Pa\n{reason}\n"
    )
    fig, ax = plt.subplots(figsize=(5.0, 3.0))
    ax.text(0.5, 0.58, f"E={E:.0f} Pa", ha="center", va="center", fontsize=14)
    ax.text(0.5, 0.42, "pending Isaac Sim run", ha="center", va="center", fontsize=11)
    ax.set_axis_off()
    fig.tight_layout()
    fig.savefig(run_dir / "final_frame.png", dpi=120)
    plt.close(fig)


def dry_run() -> None:
    cfg = yaml.safe_load(CONFIG.read_text())
    out_dir = PROJECT / cfg["output_dir"]
    out_dir.mkdir(parents=True, exist_ok=True)
    reason = (
        "Dry-run protocol output. Run this script inside Isaac Sim with --run-simulation "
        "after reviewing/confirming deformable attachment and support prim paths."
    )
    for E in cfg["scan"]["E_pa"]:
        write_pending_outputs(float(E), out_dir, reason)
    status_md = out_dir / "calibration_status.md"
    status_md.write_text(
        "\n".join(
            [
                "# Ball indentation calibration status",
                "",
                "Status: protocol_created_pending_isaacsim_execution",
                "",
                "No formal finger USD was modified. Per-E output directories were created with pending status files.",
                "",
                "First soft-body stability-test candidate: E=50000 Pa, nu=0.45.",
                "This is not a completed material calibration.",
                "",
                "All scan directories currently have `status=pending_simulation`; force-displacement CSV files contain headers only until the Isaac Sim run is completed.",
                "",
                "Experimental template: `data/experimental_ball_indentation_template.csv`.",
                "Final E remains pending experiment and completed simulation force-displacement curves.",
            ]
        )
        + "\n"
    )
    print(f"Wrote pending calibration protocol to {out_dir}")


def run_simulation() -> None:
    # Kept explicit rather than pretending the simulation has run. The full Isaac Sim
    # implementation must bind the real silicone_sheath mesh, fixed region, internal
    # support, rigid ball actuator, and reaction-force sensor in the local scene.
    raise SystemExit(
        "Isaac Sim execution path is intentionally not auto-run from a generic Python shell. "
        "Use the generated config to bind confirmed prim paths, then run inside Isaac Sim. "
        "Formal finger USD must remain unchanged."
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-simulation", action="store_true", help="Run inside Isaac Sim after prim path review.")
    args = parser.parse_args()
    if args.run_simulation:
        run_simulation()
    dry_run()


if __name__ == "__main__":
    main()
