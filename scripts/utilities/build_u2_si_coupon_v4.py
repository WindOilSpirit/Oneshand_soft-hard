#!/usr/bin/env python3
"""Build U1/U2 standard coupon USDs for unit validation.

The coupon geometry is authored directly in stage units, with identical topology
and no parent scale.
"""

from __future__ import annotations

import json
from pathlib import Path
import os

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/validated/unit_timing_v4/u2_coupon"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"

SIZE_M = (0.03, 0.01, 0.01)
TETS = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]


def vertices(size, scale_to_stage):
    lx, ly, lz = [v * scale_to_stage for v in size]
    return [
        (0, 0, 0),
        (lx, 0, 0),
        (lx, ly, 0),
        (0, ly, 0),
        (0, 0, lz),
        (lx, 0, lz),
        (lx, ly, lz),
        (0, ly, lz),
    ]


def write_coupon(path: Path, meters_per_unit: float, density: float, youngs: float, gravity: float, scale_to_stage: float):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, meters_per_unit)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(500)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(gravity)
    scene.GetPrim().CreateAttribute("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.Int).Set(500)
    mesh = UsdGeom.Mesh.Define(stage, "/World/Coupon")
    pts = vertices(SIZE_M, scale_to_stage)
    mesh.GetPointsAttr().Set([Gf.Vec3f(*p) for p in pts])
    mesh.GetFaceVertexCountsAttr().Set([4, 4, 4, 4, 4, 4])
    mesh.GetFaceVertexIndicesAttr().Set([0, 1, 2, 3, 4, 7, 6, 5, 0, 4, 5, 1, 1, 5, 6, 2, 2, 6, 7, 3, 3, 7, 4, 0])
    mesh.GetSubdivisionSchemeAttr().Set("none")
    prim = mesh.GetPrim()
    prim.CreateAttribute("userProperties:tetTopology", Sdf.ValueTypeNames.IntArray).Set([i for tet in TETS for i in tet])
    prim.CreateAttribute("userProperties:density", Sdf.ValueTypeNames.Double).Set(density)
    prim.CreateAttribute("userProperties:youngsModulus", Sdf.ValueTypeNames.Double).Set(youngs)
    prim.CreateAttribute("userProperties:poissonsRatio", Sdf.ValueTypeNames.Double).Set(0.42)
    prim.CreateAttribute("userProperties:dynamicFriction", Sdf.ValueTypeNames.Double).Set(0.8)
    prim.CreateAttribute("userProperties:elasticityDamping", Sdf.ValueTypeNames.Double).Set(0.1)
    stage.GetRootLayer().Save()
    return str(path)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    USD_DIR.mkdir(parents=True, exist_ok=True)
    u1 = USD_DIR / "u1_mm_coupon_v4.usd"
    u2 = USD_DIR / "u2_si_coupon_v4.usd"
    write_coupon(u1, 0.001, 1.04e-6, 55.0, 9810.0, 1000.0)
    write_coupon(u2, 1.0, 1040.0, 55000.0, 9.81, 1.0)
    meta = {
        "u1_coupon_usd": str(u1),
        "u2_coupon_usd": str(u2),
        "physical_size_m": SIZE_M,
        "tet_count": len(TETS),
        "node_count": 8,
        "note": "Coupon geometry is direct-authored in stage units with identical topology; no parent scale is used.",
    }
    (OUT / "coupon_build.json").write_text(json.dumps(meta, indent=2))
    print(json.dumps(meta, indent=2))


if __name__ == "__main__":
    main()
