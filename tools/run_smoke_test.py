#!/usr/bin/env python3
"""Migration smoke test for the project without running full simulations."""

from __future__ import annotations

import subprocess
import sys
import tempfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_USD = ROOT / "assets/hybrid_finger/usd/coupon_plate_v5h_H00_official_rebuilt_custom_coupon.usd"


def check(name: str, func):
    try:
        detail = func()
        print(f"{name}: PASS{(' - ' + detail) if detail else ''}")
        return True
    except Exception as exc:
        print(f"{name}: FAIL - {type(exc).__name__}: {exc}")
        return False


def pxr_available() -> str:
    import pxr  # noqa: F401

    return "pxr imported"


def usd_opens() -> str:
    from pxr import Usd

    stage = Usd.Stage.Open(str(DEFAULT_USD))
    if not stage:
        raise RuntimeError(f"cannot open {DEFAULT_USD}")
    return str(DEFAULT_USD.relative_to(ROOT))


def rigid_articulation_schema() -> str:
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    with tempfile.TemporaryDirectory() as tmp:
        usd = Path(tmp) / "rigid_articulation_smoke.usda"
        stage = Usd.Stage.CreateNew(str(usd))
        world = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(world.GetPrim())
        scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        scene.CreateGravityMagnitudeAttr().Set(0.0)
        base = UsdGeom.Cube.Define(stage, "/World/Base")
        link = UsdGeom.Cube.Define(stage, "/World/Link")
        link.AddTranslateOp().Set(Gf.Vec3d(0, 10, 0))
        UsdPhysics.RigidBodyAPI.Apply(base.GetPrim()).CreateRigidBodyEnabledAttr().Set(True)
        UsdPhysics.RigidBodyAPI.Apply(link.GetPrim()).CreateRigidBodyEnabledAttr().Set(True)
        UsdPhysics.ArticulationRootAPI.Apply(world.GetPrim())
        joint = UsdPhysics.RevoluteJoint.Define(stage, "/World/Joint")
        joint.CreateBody0Rel().SetTargets([base.GetPath()])
        joint.CreateBody1Rel().SetTargets([link.GetPath()])
        stage.GetRootLayer().Save()
        if not Usd.Stage.Open(str(usd)):
            raise RuntimeError("temporary articulation USD did not reopen")
    return "USD physics schemas authored and reopened"


def simple_script_runs() -> str:
    proc = subprocess.run(
        [sys.executable, str(ROOT / "tools/check_usd_dependencies.py"), str(DEFAULT_USD)],
        cwd=str(ROOT),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=30,
    )
    if proc.returncode != 0:
        raise RuntimeError(proc.stdout.strip())
    return "check_usd_dependencies.py completed"


def main() -> int:
    print("========================")
    print("Smoke Test")
    print("========================")
    checks = [
        check("pxr import", pxr_available),
        check("validated USD open", usd_opens),
        check("rigid articulation schema", rigid_articulation_schema),
        check("simple script", simple_script_runs),
    ]
    print()
    if all(checks):
        print("PASS")
        return 0
    print("FAIL")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
