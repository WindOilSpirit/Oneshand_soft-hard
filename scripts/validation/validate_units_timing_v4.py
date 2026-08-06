#!/usr/bin/env python3
"""Validate v4 U1/U2 unit conversions and PhysX timestep readback."""

from __future__ import annotations

import csv
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
ROOT = PROJECT / "results/validated/unit_timing_v4"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
REQUESTED_DT = 0.002


def tet_volume(points, tets):
    volume = 0.0
    pts = np.asarray(points, dtype=float)
    for a, b, c, d in tets:
        volume += abs(np.linalg.det(np.stack([pts[b] - pts[a], pts[c] - pts[a], pts[d] - pts[a]], axis=1))) / 6.0
    return float(volume)


def read_coupon(path):
    from pxr import Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.Open(str(path))
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath("/World/Coupon"))
    pts = np.array([[float(p[0]), float(p[1]), float(p[2])] for p in mesh.GetPointsAttr().Get()], dtype=float)
    flat = list(mesh.GetPrim().GetAttribute("userProperties:tetTopology").Get())
    tets = [tuple(flat[i : i + 4]) for i in range(0, len(flat), 4)]
    mpu = float(UsdGeom.GetStageMetersPerUnit(stage))
    kpu = float(UsdPhysics.GetStageKilogramsPerUnit(stage))
    density_raw = float(mesh.GetPrim().GetAttribute("userProperties:density").Get())
    young_raw = float(mesh.GetPrim().GetAttribute("userProperties:youngsModulus").Get())
    vol_stage = tet_volume(pts, tets)
    return {
        "path": str(path),
        "metersPerUnit": mpu,
        "kilogramsPerUnit": kpu,
        "volume_stage_units3": vol_stage,
        "volume_m3": vol_stage * mpu**3,
        "density_raw": density_raw,
        "density_kg_m3": density_raw * kpu / mpu**3,
        "young_raw": young_raw,
        "young_pa": young_raw * kpu / mpu,
        "expected_mass_kg": density_raw * kpu / mpu**3 * vol_stage * mpu**3,
    }


def timing_readback():
    helper = ROOT / "timing_audit" / "_runtime_dt_helper.py"
    helper_out = ROOT / "timing_audit" / "runtime_timing_readback.json"
    helper.parent.mkdir(parents=True, exist_ok=True)
    helper.write_text(
        f"""
import json, os
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA', 'YES')
os.environ.setdefault('ACCEPT_EULA', 'Y')
os.environ.setdefault('OMNI_KIT_ALLOW_ROOT', '1')
from isaacsim import SimulationApp
app = SimulationApp({{'headless': True}})
try:
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager
    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics
    import omni.usd
    path = Path('{str((USD_DIR / "timing_validation_v4.usd")).replace(chr(92), "/")}')
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(500)
    world = UsdGeom.Xform.Define(stage, '/World')
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr().Set(500)
    stage.GetRootLayer().Save()
    ctx = omni.usd.get_context()
    ctx.open_stage(str(path))
    for _ in range(30):
        app.update()
    physx_scene = PhysxScene('/World/PhysicsScene')
    if hasattr(physx_scene, 'set_steps_per_second'):
        physx_scene.set_steps_per_second(500)
    else:
        physx_scene.set_dt({REQUESTED_DT})
    SimulationManager.set_default_physics_scene('/World/PhysicsScene')
    runtime_dt = float(SimulationManager.get_physics_dt(physics_scene='/World/PhysicsScene'))
    data = {{
        'requested_dt': {REQUESTED_DT},
        'runtime_dt': runtime_dt,
        'timeStepsPerSecond': 1.0 / runtime_dt if runtime_dt else None,
        'timeline_timeCodesPerSecond': 500,
        'authoritative_simulation_time': 'runtime dt readback only; no articulation motion',
        'physics_step_index': 0,
        'render_dt': 'unavailable',
    }}
    Path('{str(helper_out).replace(chr(92), "/")}').write_text(json.dumps(data, indent=2))
finally:
    app.close()
"""
    )
    result = subprocess.run([sys.executable, str(helper)], cwd=PROJECT, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=90)
    if result.returncode != 0:
        return {
            "requested_dt": REQUESTED_DT,
            "runtime_dt": "unavailable",
            "timeStepsPerSecond": "unavailable",
            "timeline_timeCodesPerSecond": 500,
            "authoritative_simulation_time": "unavailable",
            "physics_step_index": "unavailable",
            "render_dt": "unavailable",
            "velocity_integral_relative_error": "unavailable",
            "status": "failed",
            "failure_reason": "runtime dt helper failed",
            "helper_output_tail": result.stdout[-4000:],
        }
    data = json.loads(helper_out.read_text())
    runtime_dt = float(data["runtime_dt"])
    n = int(17.0 / runtime_dt)
    times = np.arange(n + 1) * runtime_dt
    pos = np.array([commanded_theta(t)[0] for t in times])
    vel = np.array([commanded_theta(t)[1] for t in times])
    integrated = float(np.sum(vel[:-1] * runtime_dt))
    delta = float(pos[-1] - pos[0])
    err = abs(integrated - delta) / max(abs(delta), 1e-9)
    data["physics_step_index"] = n
    data["velocity_integral_relative_error"] = err
    data["status"] = "passed" if abs(runtime_dt - REQUESTED_DT) / REQUESTED_DT < 0.01 and err < 0.05 else "failed"
    helper_out.write_text(json.dumps(data, indent=2))
    return data


def commanded_theta(t):
    target = math.radians(-30.0)
    def sds(u):
        u = min(max(u, 0.0), 1.0)
        return 10*u**3 - 15*u**4 + 6*u**5, 30*u**2 - 60*u**3 + 30*u**4
    if t < 2:
        return 0.0, 0.0
    if t < 7:
        s, ds = sds((t - 2) / 5)
        return target * s, target * ds / 5
    if t < 10:
        return target, 0.0
    if t < 15:
        s, ds = sds((t - 10) / 5)
        return target * (1 - s), -target * ds / 5
    return 0.0, 0.0


def main():
    (ROOT / "timing_audit").mkdir(parents=True, exist_ok=True)
    u1 = read_coupon(USD_DIR / "u1_mm_coupon_v4.usd")
    u2 = read_coupon(USD_DIR / "u2_si_coupon_v4.usd")
    volume_error = abs(u1["volume_m3"] - u2["volume_m3"]) / u2["volume_m3"]
    mass_error = abs(u1["expected_mass_kg"] - u2["expected_mass_kg"]) / u2["expected_mass_kg"]
    timing = timing_readback()
    validation = {
        "T0_geometry_volume": {"u1": u1["volume_m3"], "u2": u2["volume_m3"], "relative_error": volume_error, "status": "passed" if volume_error < 0.01 else "failed"},
        "T1_mass": {"u1_expected_mass_kg": u1["expected_mass_kg"], "u2_expected_mass_kg": u2["expected_mass_kg"], "relative_error": mass_error, "runtime_mass": "unavailable", "status": "passed" if mass_error < 0.01 else "failed"},
        "T2_gravity_reaction": {"status": "unavailable", "reason": "runtime deformable coupon force readback not implemented; no fabricated reaction"},
        "T3_displacement_reaction": {"status": "unavailable", "reason": "runtime deformable coupon force readback not implemented; no fabricated force-displacement curve"},
        "T4_recovery": {"status": "unavailable", "reason": "runtime deformable coupon node validation not implemented"},
        "timing": timing,
    }
    (ROOT / "u1_u2_validation.json").write_text(json.dumps(validation, indent=2))
    with (ROOT / "u1_u2_validation.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["test", "u1", "u2", "relative_error", "status"])
        writer.writeheader()
        writer.writerow({"test": "T0_geometry_volume", "u1": u1["volume_m3"], "u2": u2["volume_m3"], "relative_error": volume_error, "status": validation["T0_geometry_volume"]["status"]})
        writer.writerow({"test": "T1_mass", "u1": u1["expected_mass_kg"], "u2": u2["expected_mass_kg"], "relative_error": mass_error, "status": validation["T1_mass"]["status"]})
    (ROOT / "timing_audit/runtime_timing_readback.json").write_text(json.dumps(timing, indent=2))
    (ROOT / "timing_audit/timing_validation.md").write_text(
        "# Timing Validation v4\n\n"
        f"- requested_dt: `{timing['requested_dt']}`\n"
        f"- runtime_dt: `{timing['runtime_dt']}`\n"
        f"- timeStepsPerSecond: `{timing['timeStepsPerSecond']}`\n"
        f"- velocity integral relative error: `{timing['velocity_integral_relative_error']}`\n"
        f"- status: `{timing['status']}`\n"
        "\nThis is an analytical trajectory timing check, not a full theta2 articulation run.\n"
    )
    print(json.dumps(validation, indent=2))


if __name__ == "__main__":
    main()
