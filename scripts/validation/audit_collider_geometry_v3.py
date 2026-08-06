#!/usr/bin/env python3
"""Collider inventory for v3-generated USD stages."""

from __future__ import annotations

import csv
from pathlib import Path
import os

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/contact_torque_v3/collider_audit"


def main():
    from pxr import PhysxSchema, Usd, UsdGeom, UsdPhysics

    OUT.mkdir(parents=True, exist_ok=True)
    usd_files = sorted((PROJECT / "assets/hybrid_finger/usd").glob("contact_torque_v3_*.usd"))
    rows = []
    for usd in usd_files:
        stage = Usd.Stage.Open(str(usd))
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)
        for prim in stage.Traverse():
            if prim.IsA(UsdGeom.Mesh) or prim.HasAPI(UsdPhysics.CollisionAPI):
                rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
                physx = PhysxSchema.PhysxCollisionAPI(prim)
                mesh = UsdGeom.Mesh(prim) if prim.IsA(UsdGeom.Mesh) else None
                rows.append(
                    {
                        "usd": str(usd),
                        "prim_path": str(prim.GetPath()),
                        "type": prim.GetTypeName(),
                        "visible": UsdGeom.Imageable(prim).ComputeVisibility() if prim.IsA(UsdGeom.Imageable) else "",
                        "purpose": UsdGeom.Imageable(prim).GetPurposeAttr().Get() if prim.IsA(UsdGeom.Imageable) else "",
                        "has_collision_api": prim.HasAPI(UsdPhysics.CollisionAPI),
                        "approximation": prim.GetAttribute("physics:approximation").Get() if prim.GetAttribute("physics:approximation") else "",
                        "contactOffset": physx.GetContactOffsetAttr().Get() if physx else "",
                        "restOffset": physx.GetRestOffsetAttr().Get() if physx else "",
                        "aabb_min": list(rng.GetMin()),
                        "aabb_max": list(rng.GetMax()),
                        "triangle_count": sum(1 for c in (mesh.GetFaceVertexCountsAttr().Get() or []) for _ in range(max(0, int(c) - 2))) if mesh else "",
                    }
                )
    with (OUT / "collider_inventory.csv").open("w", newline="") as f:
        if rows:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
    (OUT / "initial_penetration_pairs.csv").write_text("status,note\nunavailable,geometry distance test not yet implemented in this static inventory\n")
    (OUT / "collider_report.md").write_text(
        "# Collider Report\n\n"
        f"- USD stages scanned: `{len(usd_files)}`\n"
        f"- Mesh/collider records: `{len(rows)}`\n"
        "- Penetration computation is not implemented in this first v3 inventory pass.\n"
    )
    print(OUT)


if __name__ == "__main__":
    main()
