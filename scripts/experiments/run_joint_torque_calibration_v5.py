#!/usr/bin/env python3
"""Independent single-DOF pendulum torque API calibration for U1/U2.

This script does not load the full finger and does not use silicone, contact,
attachment, ping-pong, or formal rendering.
"""

from __future__ import annotations

import csv
import json
import math
import os
import traceback
from dataclasses import dataclass
from pathlib import Path

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/runtime_validation_v5"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
DT = 0.002
TPS = 500
ANGLES_DEG = [-60.0, -30.0, 30.0, 60.0]


@dataclass(frozen=True)
class UnitCase:
    name: str
    meters_per_unit: float
    gravity: float
    scale_to_stage: float


CASES = [UnitCase("U1", 0.001, 9810.0, 1000.0), UnitCase("U2", 1.0, 9.81, 1.0)]


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str))


def arr(value):
    if value is None:
        return None
    if hasattr(value, "numpy"):
        return value.numpy()
    try:
        import warp as wp

        return wp.to_torch(value).cpu().numpy()
    except Exception:
        return value


def build_stage(case: UnitCase):
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

    usd = USD_DIR / f"single_dof_torque_calibration_v5_{case.name}.usd"
    stage = Usd.Stage.CreateNew(str(usd))
    UsdGeom.SetStageMetersPerUnit(stage, case.meters_per_unit)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(TPS)
    root = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(root.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(case.gravity)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr().Set(TPS)
    art_root = UsdGeom.Xform.Define(stage, "/World/Pendulum")
    UsdPhysics.ArticulationRootAPI.Apply(art_root.GetPrim())

    base = UsdGeom.Cube.Define(stage, "/World/Pendulum/base")
    base.CreateSizeAttr(1.0)
    base.AddScaleOp().Set(Gf.Vec3d(0.02 * case.scale_to_stage, 0.02 * case.scale_to_stage, 0.02 * case.scale_to_stage))
    base.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0))
    UsdPhysics.CollisionAPI.Apply(base.GetPrim())
    rb0 = UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
    rb0.CreateRigidBodyEnabledAttr(True)
    PhysxSchema.PhysxRigidBodyAPI.Apply(base.GetPrim())
    rb0.CreateKinematicEnabledAttr(True)

    r_stage = 0.1 * case.scale_to_stage
    link = UsdGeom.Cube.Define(stage, "/World/Pendulum/link")
    link.CreateSizeAttr(1.0)
    link.AddScaleOp().Set(Gf.Vec3d(0.02 * case.scale_to_stage, 0.01 * case.scale_to_stage, 0.01 * case.scale_to_stage))
    link.AddTranslateOp().Set(Gf.Vec3d(r_stage, 0, 0))
    UsdPhysics.CollisionAPI.Apply(link.GetPrim())
    rb1 = UsdPhysics.RigidBodyAPI.Apply(link.GetPrim())
    rb1.CreateRigidBodyEnabledAttr(True)
    mass = UsdPhysics.MassAPI.Apply(link.GetPrim())
    mass.CreateMassAttr(1.0)
    mass.CreateCenterOfMassAttr().Set(Gf.Vec3f(0, 0, 0))
    inertia_stage = 0.001 / (case.meters_per_unit * case.meters_per_unit)
    mass.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(inertia_stage, inertia_stage, inertia_stage))

    joint = UsdPhysics.RevoluteJoint.Define(stage, "/World/Pendulum/theta")
    joint.CreateBody0Rel().SetTargets([Sdf.Path("/World/Pendulum/base")])
    joint.CreateBody1Rel().SetTargets([Sdf.Path("/World/Pendulum/link")])
    joint.CreateAxisAttr("Z")
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(-r_stage, 0, 0))
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(5.0e5 if case.name == "U1" else 0.5)
    drive.CreateDampingAttr(2.0e4 if case.name == "U1" else 0.02)
    drive.CreateMaxForceAttr(1.0e8 if case.name == "U1" else 100.0)
    drive.CreateTargetVelocityAttr(0.0)
    drive.CreateTargetPositionAttr(0.0)
    stage.GetRootLayer().Save()
    return usd


def configure_timing():
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager

    physx_scene = PhysxScene("/World/PhysicsScene")
    if hasattr(physx_scene, "set_steps_per_second"):
        physx_scene.set_steps_per_second(TPS)
    else:
        physx_scene.set_dt(DT)
    SimulationManager.set_default_physics_scene("/World/PhysicsScene")
    runtime_dt = float(SimulationManager.get_physics_dt(physics_scene="/World/PhysicsScene"))
    return {"requested_dt": DT, "runtime_dt": runtime_dt, "timeStepsPerSecond": 1.0 / runtime_dt if runtime_dt else None}


def theoretical_tau(angle_deg: float) -> float:
    theta = math.radians(angle_deg)
    r_world = (0.1 * math.cos(theta), 0.1 * math.sin(theta), 0.0)
    f_world = (0.0, -9.81, 0.0)
    return r_world[0] * f_world[1] - r_world[1] * f_world[0]


def run_case(app, case: UnitCase):
    import numpy as np
    import omni.timeline
    import omni.usd
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.sensors.experimental.physics import EffortSensor, JointStateSensor
    from pxr import Usd, UsdPhysics

    out_dir = OUT / f"torque_calibration_{case.name}"
    out_dir.mkdir(parents=True, exist_ok=True)
    usd = build_stage(case)
    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd))
    for _ in range(40):
        app.update()
    timing = configure_timing()
    if abs(timing["runtime_dt"] - DT) / DT > 0.01:
        raise RuntimeError(f"runtime dt mismatch: {timing}")
    stage = ctx.get_stage()
    drive = UsdPhysics.DriveAPI(stage.GetPrimAtPath("/World/Pendulum/theta"), "angular")
    art = Articulation("/World/Pendulum")
    effort = EffortSensor("/World/Pendulum/theta")
    joint_state = JointStateSensor("/World/Pendulum")
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    rows = []
    for angle in ANGLES_DEG:
        drive.GetTargetPositionAttr().Set(float(angle))
        for _ in range(int(3.0 / DT)):
            app.update()
            step = int(SimulationManager.get_num_physics_steps())
            projected = "unavailable"
            incoming_torque = "unavailable"
            joint_effort = "unavailable"
            position = "unavailable"
            velocity = "unavailable"
            try:
                pf = arr(art.get_dof_projected_joint_forces())
                projected = float(np.asarray(pf).reshape(-1)[0])
            except Exception:
                pass
            try:
                incoming = arr(art.get_link_incoming_joint_force())
                flat = np.asarray(incoming, dtype=float)
                incoming_torque = float(flat.reshape(-1)[5])
            except Exception:
                pass
            try:
                edata = effort.get_data()
                joint_effort = float(edata.get("value")) if edata.get("is_valid") else "invalid"
            except Exception:
                pass
            try:
                jdata = joint_state.get_data()
                if jdata.get("is_valid"):
                    position = float(np.asarray(jdata["positions"]).reshape(-1)[0])
                    velocity = float(np.asarray(jdata["velocities"]).reshape(-1)[0])
            except Exception:
                pass
            rows.append(
                {
                    "case": case.name,
                    "target_angle_deg": angle,
                    "simulation_time": step * timing["runtime_dt"],
                    "physics_step": step,
                    "theoretical_tau_Nm": theoretical_tau(angle),
                    "projected_joint_force_raw": projected,
                    "projected_joint_force_Nm_if_stage_torque": projected * case.meters_per_unit * case.meters_per_unit if isinstance(projected, float) else "unavailable",
                    "incoming_joint_torque_raw_z": incoming_torque,
                    "incoming_joint_torque_Nm_if_stage_torque": incoming_torque * case.meters_per_unit * case.meters_per_unit if isinstance(incoming_torque, float) else "unavailable",
                    "effort_sensor_value": joint_effort,
                    "joint_state_position_rad": position,
                    "joint_state_velocity_rad_s": velocity,
                    "drive_stiffness": drive.GetStiffnessAttr().Get(),
                    "drive_damping": drive.GetDampingAttr().Get(),
                    "drive_maxForce": drive.GetMaxForceAttr().Get(),
                    "drive_targetPosition_deg": drive.GetTargetPositionAttr().Get(),
                }
            )
    timeline.stop()
    with (out_dir / "measured.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    summaries = []
    for angle in ANGLES_DEG:
        tail = [r for r in rows if r["target_angle_deg"] == angle][-int(1.0 / DT) :]
        def mean_numeric(name):
            vals = [r[name] for r in tail if isinstance(r[name], float)]
            return float(np.mean(vals)) if vals else "unavailable"
        summaries.append(
            {
                "target_angle_deg": angle,
                "theoretical_tau_Nm": theoretical_tau(angle),
                "projected_mean_raw": mean_numeric("projected_joint_force_raw"),
                "projected_mean_Nm_if_stage_torque": mean_numeric("projected_joint_force_Nm_if_stage_torque"),
                "incoming_mean_Nm_if_stage_torque": mean_numeric("incoming_joint_torque_Nm_if_stage_torque"),
                "effort_sensor_mean": mean_numeric("effort_sensor_value"),
            }
        )
    write_json(out_dir / "summary.json", {"case": case.name, "usd": str(usd), "timing": timing, "summary": summaries})
    return summaries


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    app = SimulationApp({"headless": True})
    all_rows = []
    try:
        results = {}
        for case in CASES:
            try:
                results[case.name] = run_case(app, case)
            except Exception as exc:
                results[case.name] = {"status": "failed", "error": str(exc), "traceback_tail": traceback.format_exc()[-4000:]}
                write_json(OUT / f"torque_calibration_{case.name}/summary.json", results[case.name])
                break
        for case, rows in results.items():
            if isinstance(rows, list):
                for row in rows:
                    r = dict(row)
                    r["case"] = case
                    all_rows.append(r)
        if all_rows:
            with (OUT / "torque_api_comparison.csv").open("w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
                writer.writeheader()
                writer.writerows(all_rows)
        write_json(OUT / "torque_calibration_summary.json", results)
        return 0 if "U2" in results and isinstance(results["U2"], list) else 2
    finally:
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())
