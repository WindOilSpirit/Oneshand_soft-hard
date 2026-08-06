#!/usr/bin/env python3
"""Fourth-round root attachment scan: silicone root patch to base only."""

from __future__ import annotations

from contact_exploration_utils import PROJECT, run_gated_batch

OUT = PROJECT / "results/contact_exploration/attachment_scan"
LOG = PROJECT / "logs/contact_exploration/attachment_scan"


def main() -> None:
    cases = []
    for name, scale in (("A00_root_small", 0.65), ("A01_root_medium", 1.0), ("A02_root_large", 1.35)):
        cases.append(
            {
                "name": name,
                "contact_form": "attachment",
                "attachment_part": "base",
                "attachment_mask": {"shape": "Box", "base_mask_scale": scale},
                "env": {
                    "BENDING_REAL_TORQUE_CONTACT_ONLY": "0",
                    "BENDING_REAL_TORQUE_INTERFACE_MODEL": "attachment",
                    "BENDING_REAL_TORQUE_ATTACHMENT_MODE": "auto_masked",
                    "BENDING_REAL_TORQUE_ATTACH_PARTS": "base",
                    "BENDING_REAL_TORQUE_MASK_SCALE": scale,
                    "BENDING_REAL_TORQUE_ATTACH_AFTER_SETTLE": "0",
                    "BENDING_REAL_TORQUE_SILICONE_STATIC_FRICTION": 0.8,
                    "BENDING_REAL_TORQUE_SILICONE_DYNAMIC_FRICTION": 0.8,
                },
            }
        )
    run_gated_batch(OUT, LOG, cases, "attachment_scan_summary.csv")


if __name__ == "__main__":
    main()
