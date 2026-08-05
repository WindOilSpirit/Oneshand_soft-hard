#!/usr/bin/env python3
"""Kinematic boundary diagnostic for root ring following base."""

from __future__ import annotations

from contact_exploration_utils import PROJECT, run_gated_batch

OUT = PROJECT / "results/contact_exploration/kinematic_diagnostic"
LOG = PROJECT / "logs/contact_exploration/kinematic_diagnostic"


def main() -> None:
    cases = [
        {
            "name": "K00_root_ring_kinematic",
            "contact_form": "kinematic_boundary",
            "attachment_part": "base",
            "env": {
                "BENDING_REAL_TORQUE_CONTACT_ONLY": "0",
                "BENDING_REAL_TORQUE_ENABLE_COLLIDERS": "1",
                "BENDING_REAL_TORQUE_INTERFACE_MODEL": "kinematic_boundary",
                "BENDING_REAL_TORQUE_ATTACH_PARTS": "base",
                "BENDING_REAL_TORQUE_COLLIDER_PARTS": "part1,part2,part3",
                "BENDING_REAL_TORQUE_COLLIDER_APPROX": "convexHull",
                "BENDING_REAL_TORQUE_SILICONE_STATIC_FRICTION": 0.8,
                "BENDING_REAL_TORQUE_SILICONE_DYNAMIC_FRICTION": 0.8,
                "BENDING_REAL_TORQUE_RIGID_STATIC_FRICTION": 0.8,
                "BENDING_REAL_TORQUE_RIGID_DYNAMIC_FRICTION": 0.8,
            },
        }
    ]
    run_gated_batch(OUT, LOG, cases, "kinematic_diagnostic_summary.csv")


if __name__ == "__main__":
    main()
