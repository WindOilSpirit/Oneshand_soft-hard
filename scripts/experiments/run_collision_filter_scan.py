#!/usr/bin/env python3
"""Explicit collision filtering exploration matrix."""

from __future__ import annotations

from contact_exploration_utils import PROJECT, contact_env, run_gated_batch

OUT = PROJECT / "results/contact_exploration/filter_scan"
LOG = PROJECT / "logs/contact_exploration/filter_scan"


def main() -> None:
    cases = [
        {"name": "F00_base_contact_part1_filtered", "contact_form": "contact_only", "env": contact_env("base", 0.8, "min"), "dynamic_friction": 0.8},
        {"name": "F01_base_filtered_part1_contact", "contact_form": "contact_only", "env": contact_env("part1", 0.8, "min"), "dynamic_friction": 0.8},
        {
            "name": "F02_base_contact_part1_contact_joint_zone_filtered",
            "contact_form": "contact_only",
            "env": contact_env("base,part1", 0.8, "min"),
            "dynamic_friction": 0.8,
        },
    ]
    run_gated_batch(OUT, LOG, cases, "filter_scan_summary.csv")


if __name__ == "__main__":
    main()
