#!/usr/bin/env python3
"""Static hardware mass and inertia reasonableness audit for v5."""

from __future__ import annotations

import csv
import json
import math
from collections import Counter
from pathlib import Path
import os

import numpy as np
import yaml

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/runtime_validation_v5/rigid_mass_audit"
USD_PATH = PROJECT / "assets/hybrid_finger/usd/soft_hard_u1_mm_corrected_v4.usd"
CONFIG_PATH = PROJECT / "configs/bending_with_silicone_real_torque_v1.yaml"
ASSUMED_DENSITY_KG_M3 = 1200.0


def mesh_arrays(mesh):
    pts = np.asarray([[float(p[0]), float(p[1]), float(p[2])] for p in mesh.GetPointsAttr().Get()], dtype=float)
    counts = list(mesh.GetFaceVertexCountsAttr().Get() or [])
    indices = list(mesh.GetFaceVertexIndicesAttr().Get() or [])
    tris = []
    off = 0
    for n in counts:
        face = indices[off : off + n]
        for i in range(1, n - 1):
            tris.append((face[0], face[i], face[i + 1]))
        off += n
    return pts, tris


def volume_stage(pts, tris):
    vol = 0.0
    for a, b, c in tris:
        vol += np.dot(pts[a], np.cross(pts[b], pts[c])) / 6.0
    return abs(float(vol))


def watertight(tris):
    edges = Counter()
    for tri in tris:
        for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
            edges[tuple(sorted((int(a), int(b))))] += 1
    if not edges:
        return False
    return all(v == 2 for v in edges.values())


def bbox_inertia_order(mass, dims):
    x, y, z = dims
    return [
        mass * (y * y + z * z) / 12.0,
        mass * (x * x + z * z) / 12.0,
        mass * (x * x + y * y) / 12.0,
    ]


def main():
    from pxr import Usd, UsdGeom, UsdPhysics

    OUT.mkdir(parents=True, exist_ok=True)
    cfg = yaml.safe_load(CONFIG_PATH.read_text())
    links = {name: cfg["parts"][name] for name in ("base", "part4", "part3", "part2", "part1")}
    stage = Usd.Stage.Open(str(USD_PATH))
    mpu = float(UsdGeom.GetStageMetersPerUnit(stage))
    rows = []
    for link, path in links.items():
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid():
            rows.append(
                {
                    "link": link,
                    "mesh_count": 0,
                    "all_meshes_watertight": False,
                    "volume_m3": math.nan,
                    "assumed_density_kg_m3": ASSUMED_DENSITY_KG_M3,
                    "expected_mass_kg": math.nan,
                    "authored_mass_kg": "unavailable_invalid_prim",
                    "mass_ratio_authored_over_expected": "unavailable",
                    "aabb_dims_m": [math.nan, math.nan, math.nan],
                    "expected_inertia_order_kg_m2": [math.nan, math.nan, math.nan],
                    "authored_inertia_kg_m2": [math.nan, math.nan, math.nan],
                    "status": f"invalid_prim_path:{path}",
                }
            )
            continue
        mass_api = UsdPhysics.MassAPI(prim)
        authored_mass = mass_api.GetMassAttr().Get()
        authored_inertia = mass_api.GetDiagonalInertiaAttr().Get()
        authored_inertia_si = [float(v) * mpu * mpu for v in authored_inertia] if authored_inertia else [math.nan] * 3
        meshes = [p for p in Usd.PrimRange(prim) if p.IsA(UsdGeom.Mesh)]
        vols = []
        watertight_all = True
        all_pts = []
        for mp in meshes:
            mesh = UsdGeom.Mesh(mp)
            pts, tris = mesh_arrays(mesh)
            if pts.size:
                all_pts.append(pts)
            wt = watertight(tris)
            watertight_all = watertight_all and wt
            if wt:
                vols.append(volume_stage(pts, tris))
        if all_pts:
            pts_cat = np.vstack(all_pts) * mpu
            mn = pts_cat.min(axis=0)
            mx = pts_cat.max(axis=0)
            dims = mx - mn
        else:
            dims = np.array([math.nan, math.nan, math.nan])
        volume_m3 = sum(vols) * (mpu**3) if vols and watertight_all else math.nan
        expected_mass = volume_m3 * ASSUMED_DENSITY_KG_M3 if math.isfinite(volume_m3) else math.nan
        expected_inertia = bbox_inertia_order(expected_mass, dims) if math.isfinite(expected_mass) else [math.nan] * 3
        rows.append(
            {
                "link": link,
                "mesh_count": len(meshes),
                "all_meshes_watertight": watertight_all,
                "volume_m3": volume_m3,
                "assumed_density_kg_m3": ASSUMED_DENSITY_KG_M3,
                "expected_mass_kg": expected_mass,
                "authored_mass_kg": authored_mass,
                "mass_ratio_authored_over_expected": authored_mass / expected_mass if math.isfinite(expected_mass) and expected_mass else "unavailable",
                "aabb_dims_m": [float(v) for v in dims],
                "expected_inertia_order_kg_m2": expected_inertia,
                "authored_inertia_kg_m2": authored_inertia_si,
                "status": "mesh_volume_estimate_unavailable_request_solidworks_mass_properties" if not math.isfinite(volume_m3) else "rough_estimate_assumed_density_not_verified",
            }
        )
    with (OUT / "rigid_mass_properties.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    (OUT / "rigid_mass_properties.json").write_text(json.dumps(rows, indent=2, default=str))
    lines = [
        "# Rigid Mass Properties v5",
        "",
        f"- source USD: `{USD_PATH}`",
        f"- assumed density for rough estimate: `{ASSUMED_DENSITY_KG_M3}` kg/m^3",
        "- If mesh watertightness is false, volume is marked unavailable and SolidWorks mass properties are required.",
        "- part3 Mesh and Mesh_1 remain visual-only; this script does not remove or change either prim.",
    ]
    (OUT / "report.md").write_text("\n".join(lines) + "\n")
    print(json.dumps({"status": "completed", "out": str(OUT), "rows": len(rows)}, indent=2))


if __name__ == "__main__":
    main()
