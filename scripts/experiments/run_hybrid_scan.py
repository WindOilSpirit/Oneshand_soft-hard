#!/usr/bin/env python3
"""Fifth-round hybrid scan: base root attachment plus selected link contacts."""

from __future__ import annotations

from contact_exploration_utils import PROJECT, run_gated_batch

OUT = PROJECT / "results/contact_exploration/hybrid_scan"
LOG = PROJECT / "logs/contact_exploration/hybrid_scan"


def hybrid_env(parts: str) -> dict:
    return {
        "BENDING_REAL_TORQUE_CONTACT_ONLY": "0",
        "BENDING_REAL_TORQUE_ENABLE_COLLIDERS": "1",
        "BENDING_REAL_TORQUE_ALLOW_ATTACHMENTS_WITH_CONTACT": "1",
        "BENDING_REAL_TORQUE_INTERFACE_MODEL": "hybrid",
        "BENDING_REAL_TORQUE_ATTACHMENT_MODE": "auto_masked",
        "BENDING_REAL_TORQUE_ATTACH_PARTS": "base",
        "BENDING_REAL_TORQUE_COLLIDER_PARTS": parts,
        "BENDING_REAL_TORQUE_COLLIDER_APPROX": "convexHull",
        "BENDING_REAL_TORQUE_SILICONE_STATIC_FRICTION": 0.8,
        "BENDING_REAL_TORQUE_SILICONE_DYNAMIC_FRICTION": 0.8,
        "BENDING_REAL_TORQUE_RIGID_STATIC_FRICTION": 0.8,
        "BENDING_REAL_TORQUE_RIGID_DYNAMIC_FRICTION": 0.8,
        "BENDING_REAL_TORQUE_FRICTION_COMBINE_MODE": "min",
    }


def main() -> None:
    cases = [
        {"name": "H00_root_attachment_part1_contact", "contact_form": "hybrid", "attachment_part": "base", "env": hybrid_env("part1")},
        {"name": "H01_root_attachment_part1_part2_contact", "contact_form": "hybrid", "attachment_part": "base", "env": hybrid_env("part1,part2")},
        {"name": "H02_root_attachment_part1_part2_part3_contact", "contact_form": "hybrid", "attachment_part": "base", "env": hybrid_env("part1,part2,part3")},
    ]
    run_gated_batch(OUT, LOG, cases, "hybrid_scan_summary.csv")


if __name__ == "__main__":
    main()
