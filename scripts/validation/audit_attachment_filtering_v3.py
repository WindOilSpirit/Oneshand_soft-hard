#!/usr/bin/env python3
"""Attachment/filtering inventory for v3-generated USD stages."""

from __future__ import annotations

import json
from pathlib import Path
import os

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/contact_torque_v3/attachment_scan"


def main():
    from pxr import Usd

    OUT.mkdir(parents=True, exist_ok=True)
    records = []
    for usd in sorted((PROJECT / "assets/hybrid_finger/usd").glob("contact_torque_v3_*.usd")):
        stage = Usd.Stage.Open(str(usd))
        for prim in stage.Traverse():
            apis = [str(api) for api in prim.GetAppliedSchemas()]
            if "Attachment" in prim.GetTypeName() or any("Attachment" in api or "CollisionFilter" in api or "FilteredPairs" in api for api in apis):
                records.append(
                    {
                        "usd": str(usd),
                        "prim_path": str(prim.GetPath()),
                        "type": prim.GetTypeName(),
                        "applied_schemas": apis,
                        "relationships": {rel.GetName(): [str(t) for t in rel.GetTargets()] for rel in prim.GetRelationships()},
                        "attributes": {attr.GetName(): str(attr.Get()) for attr in prim.GetAttributes() if attr.Get() is not None},
                    }
                )
    (OUT / "attachment_filtering_inventory.json").write_text(json.dumps(records, indent=2))
    (OUT / "attachment_filtering_report.md").write_text(
        "# Attachment Filtering Report\n\n"
        f"- Records found: `{len(records)}`\n"
        "- Auto-generated element-level filter readback still requires a live PhysX query after attachment creation.\n"
    )
    print(OUT)


if __name__ == "__main__":
    main()
