#!/usr/bin/env python3
"""Second-round contactOffset scan for base and part1 contact-only cases."""

from __future__ import annotations

import json
from pathlib import Path

from contact_exploration_utils import PROJECT, contact_env, run_gated_batch

OUT = PROJECT / "results/contact_exploration/offset_scan"
LOG = PROJECT / "logs/contact_exploration/offset_scan"


def main() -> None:
    topo = json.loads((PROJECT / "results/contact_exploration/deformable_topology.json").read_text())
    h = float(topo["collision_mesh_prim"]["median_edge_length_m"] or topo["simulation_tetmesh_prim"]["median_edge_length_m"])
    cases = []
    for part in ("base", "part1"):
        for mult, label in ((0.25, "0p25h"), (0.5, "0p5h"), (1.0, "1p0h")):
            co = h * mult
            env = contact_env(part, 0.8, "min")
            env["BENDING_REAL_TORQUE_CONTACT_OFFSET"] = co
            env["BENDING_REAL_TORQUE_REST_OFFSET"] = 0.0
            cases.append(
                {
                    "name": f"O_{part}_{label}",
                    "contact_form": "contact_only",
                    "env": env,
                    "contactOffset_m": co,
                    "restOffset_m": 0.0,
                    "dynamic_friction": 0.8,
                    "friction_combine_mode": "min",
                }
            )
    (OUT / "offset_definition.json").parent.mkdir(parents=True, exist_ok=True)
    (OUT / "offset_definition.json").write_text(
        json.dumps(
            {
                "representative_h_source": "deformable collision mesh median edge length",
                "h_m": h,
                "restOffset_m": 0.0,
                "note": "Offsets are small multiples of measured mesh edge length; they are not used to hide geometry gaps.",
            },
            indent=2,
        )
    )
    run_gated_batch(OUT, LOG, cases, "offset_scan_summary.csv")


if __name__ == "__main__":
    main()
