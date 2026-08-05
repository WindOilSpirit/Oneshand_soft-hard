#!/usr/bin/env python3
"""Third-round part2 collider approximation diagnostic scan."""

from __future__ import annotations

from contact_exploration_utils import PROJECT, contact_env, run_gated_batch

OUT = PROJECT / "results/contact_exploration/part2_collider_scan"
LOG = PROJECT / "logs/contact_exploration/part2_collider_scan"

CASES = [
    ("P20_part2_current", "convexHull"),
    ("P21_part2_simple_proxy", "meshSimplification"),
    ("P22_part2_convex", "convexDecomposition"),
    ("P23_part2_sdf_low", "sdf"),
    ("P24_part2_sdf_medium", "sdf"),
]


def main() -> None:
    cases = []
    for name, approx in CASES:
        env = contact_env("part2", 0.8, "min", approx)
        if name.endswith("sdf_low"):
            env["BENDING_REAL_TORQUE_SDF_RESOLUTION"] = 32
        elif name.endswith("sdf_medium"):
            env["BENDING_REAL_TORQUE_SDF_RESOLUTION"] = 64
        cases.append(
            {
                "name": name,
                "contact_form": "contact_only",
                "env": env,
                "dynamic_friction": 0.8,
                "friction_combine_mode": "min",
            }
        )
    run_gated_batch(OUT, LOG, cases, "part2_collider_scan_summary.csv")


if __name__ == "__main__":
    main()
