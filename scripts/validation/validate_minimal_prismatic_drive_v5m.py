#!/usr/bin/env python3
"""v5m: minimal rigid body and prismatic drive validation.

No coupon, deformable, attachment, full finger, theta2, torque, contact,
kinematic runtime targets, CPU Tensor fallback, or articulation.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import subprocess
import sys
import traceback
from pathlib import Path

import numpy as np

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/validated/runtime_validation_v5m"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
SCENE = "/World/PhysicsScene"
DT = 0.002
TPS = 500
MPU = 0.001
MASS = 0.00375
INERTIA = (0.2825, 1.0625, 0.7825)
SMALL_DIMS = (2.0, 2.0, 2.0)
PLATE_DIMS = (50.0, 2.0, 30.0)
ANCHOR = "/World/Anchor"
MOVING = "/World/MovingBox"
FREE = "/World/FreeBox"
JOINT = "/World/PrismaticJoint"
V5L_USD = USD_DIR / "coupon_v5l_free_attempt3.usd"


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str))


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    keys: list[str] = []
    for row in rows:
        for key in row:
            if key not in keys:
                keys.append(key)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def npvalue(value):
    if isinstance(value, (tuple, list)):
        value = value[0]
    if hasattr(value, "numpy"):
        return np.asarray(value.numpy())
    try:
        import warp as wp

        return np.asarray(wp.to_torch(value).cpu().numpy())
    except Exception:
        return np.asarray(value)


def attr_info(prim, name: str):
    attr = prim.GetAttribute(name) if prim and prim.IsValid() else None
    out = {"exists": bool(attr), "authored": False, "value": None}
    if attr:
        try:
            out["authored"] = bool(attr.HasAuthoredValueOpinion())
            out["value"] = attr.Get()
        except Exception as exc:
            out["value"] = f"{type(exc).__name__}: {exc}"
    return out


def rel_targets(prim, name: str):
    rel = prim.GetRelationship(name) if prim and prim.IsValid() else None
    if not rel:
        return []
    try:
        return [str(x) for x in rel.GetTargets()]
    except Exception as exc:
        return [f"{type(exc).__name__}: {exc}"]


def smooth(u: float) -> float:
    u = min(max(float(u), 0.0), 1.0)
    return 10 * u**3 - 15 * u**4 + 6 * u**5


def make_stage(case: str):
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

    usd = USD_DIR / f"prismatic_v5m_{case}.usd"
    stage = Usd.Stage.CreateNew(str(usd))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, MPU)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(TPS)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, SCENE)
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0)
    px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    px.CreateTimeStepsPerSecondAttr().Set(TPS)
    try:
        px.CreateEnableGPUDynamicsAttr().Set(False)
    except Exception:
        scene.GetPrim().CreateAttribute("physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool).Set(False)
    scene.GetPrim().CreateAttribute("physxScene:broadphaseType", Sdf.ValueTypeNames.Token).Set("MBP")
    scene.GetPrim().CreateAttribute("physxScene:solverType", Sdf.ValueTypeNames.Token).Set("TGS")
    return stage, usd


def add_box_body(stage, path: str, pos=(0, 0, 0), dims=SMALL_DIMS, *, kinematic=False, velocity=(0, 0, 0)):
    from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics

    root = UsdGeom.Cube.Define(stage, path)
    root.CreateSizeAttr(1.0)
    root.AddTranslateOp().Set(Gf.Vec3d(*[float(x) for x in pos]))
    root.AddScaleOp().Set(Gf.Vec3d(*[float(x) for x in dims]))
    rb = UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    rb.CreateRigidBodyEnabledAttr().Set(True)
    rb.CreateKinematicEnabledAttr().Set(bool(kinematic))
    rb.CreateStartsAsleepAttr().Set(False)
    rb.CreateVelocityAttr().Set(Gf.Vec3f(*[float(x) for x in velocity]))
    rb.CreateAngularVelocityAttr().Set(Gf.Vec3f(0, 0, 0))
    PhysxSchema.PhysxRigidBodyAPI.Apply(root.GetPrim())
    root.GetPrim().CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    root.GetPrim().CreateAttribute("physxRigidBody:linearDamping", Sdf.ValueTypeNames.Float).Set(0.0)
    root.GetPrim().CreateAttribute("physxRigidBody:angularDamping", Sdf.ValueTypeNames.Float).Set(0.0)
    root.GetPrim().CreateAttribute("physxRigidBody:sleepThreshold", Sdf.ValueTypeNames.Float).Set(0.0)
    root.GetPrim().CreateAttribute("physxRigidBody:stabilizationThreshold", Sdf.ValueTypeNames.Float).Set(0.0)
    root.GetPrim().CreateRelationship("physics:simulationOwner").SetTargets([Sdf.Path(SCENE)])
    mass = UsdPhysics.MassAPI.Apply(root.GetPrim())
    mass.CreateMassAttr().Set(MASS)
    mass.CreateCenterOfMassAttr().Set(Gf.Vec3f(0, 0, 0))
    mass.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(*[float(x) for x in INERTIA]))
    UsdPhysics.CollisionAPI.Apply(root.GetPrim()).CreateCollisionEnabledAttr().Set(True)
    PhysxSchema.PhysxCollisionAPI.Apply(root.GetPrim())
    return root.GetPrim()


def add_prismatic(stage, drive=None, target=0.0, dims=SMALL_DIMS, initial_velocity=(0, 1, 0)):
    from pxr import Gf, PhysxSchema, Sdf, UsdPhysics

    add_box_body(stage, ANCHOR, pos=(0, 0, 0), dims=dims, kinematic=True, velocity=(0, 0, 0))
    add_box_body(stage, MOVING, pos=(0, 0, 0), dims=dims, kinematic=False, velocity=initial_velocity)
    joint = UsdPhysics.PrismaticJoint.Define(stage, JOINT)
    joint.CreateAxisAttr().Set(UsdPhysics.Tokens.y)
    joint.CreateBody0Rel().SetTargets([Sdf.Path(ANCHOR)])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(MOVING)])
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    joint.CreateLowerLimitAttr().Set(-1.0)
    joint.CreateUpperLimitAttr().Set(1.0)
    PhysxSchema.JointStateAPI.Apply(joint.GetPrim(), "linear")
    if drive:
        d = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), UsdPhysics.Tokens.linear)
        d.CreateTypeAttr().Set(UsdPhysics.Tokens.acceleration)
        d.CreateTargetPositionAttr().Set(float(target))
        d.CreateTargetVelocityAttr().Set(0.0)
        d.CreateStiffnessAttr().Set(float(drive["stiffness"]))
        d.CreateDampingAttr().Set(float(drive["damping"]))
        d.CreateMaxForceAttr().Set(float(drive["max_force"]))
    return joint.GetPrim()


def open_stage_for_physics(app, usd: Path):
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager

    tl = omni.timeline.get_timeline_interface()
    tl.stop()
    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd))
    for _ in range(10):
        app.update()
    ps = PhysxScene(SCENE)
    if hasattr(ps, "set_steps_per_second"):
        ps.set_steps_per_second(TPS)
    else:
        ps.set_dt(DT)
    SimulationManager.set_default_physics_scene(SCENE)
    SimulationManager.setup_simulation(dt=DT)
    SimulationManager.enable_fabric(True)
    tl.play()
    SimulationManager.step(steps=1, update_fabric=True)
    return ctx.get_stage(), tl


def step_once():
    from isaacsim.core.simulation_manager import SimulationManager

    local = {"n": 0}

    def cb(step, total_steps):
        local["n"] += 1

    before = int(SimulationManager.get_num_physics_steps())
    SimulationManager.step(steps=1, callback=cb, update_fabric=True)
    after = int(SimulationManager.get_num_physics_steps())
    return after - before, local["n"]


def pose(path: str):
    try:
        import omni.physx

        tr = omni.physx.get_physx_interface().get_rigidbody_transformation(path)
        p = np.array([tr["position"][0], tr["position"][1], tr["position"][2]], dtype=float)
        r = tr["rotation"]
        q = np.array([r[3], r[0], r[1], r[2]], dtype=float)
        return p, q
    except Exception:
        pass
    import isaacsim.core.experimental.utils.backend as backend_utils
    import isaacsim.core.experimental.utils.xform as xform_utils

    with backend_utils.use_backend("fabric"):
        p, q = xform_utils.get_world_pose(path, device="cpu")
    return npvalue(p).reshape(3).astype(float), npvalue(q).reshape(4).astype(float)


def create_rigid_view(path: str):
    import omni.physics.tensors as tensors
    import omni.usd

    sid = omni.usd.get_context().get_stage_id()
    sv = tensors.create_simulation_view("warp", stage_id=sid)
    try:
        sv.set_subspace_roots("/")
    except Exception:
        pass
    rv = sv.create_rigid_body_view(path)
    return rv


def rigid_transform(rv, fallback_path: str):
    try:
        t = npvalue(rv.get_transforms()).reshape(-1, 7)[0].astype(float)
        # Tensor order is x,y,z,qx,qy,qz,qw. Return pose() compatible q(w,x,y,z).
        return t[:3].copy(), np.array([t[6], t[3], t[4], t[5]], dtype=float)
    except Exception:
        return pose(fallback_path)


def rigid_velocity(rv):
    try:
        return npvalue(rv.get_velocities()).reshape(-1, 6)[0].astype(float)
    except Exception:
        return None


def set_rigid_velocity(rv, linear, angular=(0, 0, 0)):
    import warp as wp

    vel = np.array([[linear[0], linear[1], linear[2], angular[0], angular[1], angular[2]]], dtype=np.float32)
    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    rv.set_velocities(wp.array(vel, dtype=wp.float32, device="cuda"), idx)


def apply_rigid_force(rv, force):
    import warp as wp

    data = np.array([[force[0], force[1], force[2]]], dtype=np.float32)
    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    rv.apply_forces(wp.array(data, dtype=wp.float32, device="cuda"), idx, True)


def quat_angle(q):
    q = np.asarray(q, dtype=float)
    q = q / max(np.linalg.norm(q), 1e-12)
    return float(2.0 * np.arccos(min(1.0, abs(q[0]))))


def drive_inventory(stage, joint_prim):
    out = []
    applied = joint_prim.GetAppliedSchemas() if joint_prim and joint_prim.IsValid() else []
    names = []
    for schema in applied:
        text = str(schema)
        if text.startswith("PhysicsDriveAPI:"):
            names.append(text.split(":", 1)[1])
    if not names:
        for name in ("linear", "angular", "rotX", "rotY", "rotZ"):
            if joint_prim.GetAttribute(f"drive:{name}:physics:type"):
                names.append(name)
    for name in names:
        out.append(
            {
                "instance_name": name,
                "type": attr_info(joint_prim, f"drive:{name}:physics:type"),
                "stiffness": attr_info(joint_prim, f"drive:{name}:physics:stiffness"),
                "damping": attr_info(joint_prim, f"drive:{name}:physics:damping"),
                "maxForce": attr_info(joint_prim, f"drive:{name}:physics:maxForce"),
                "targetPosition": attr_info(joint_prim, f"drive:{name}:physics:targetPosition"),
                "targetVelocity": attr_info(joint_prim, f"drive:{name}:physics:targetVelocity"),
            }
        )
    return out


def joint_inventory(stage, path=JOINT):
    prim = stage.GetPrimAtPath(path)
    return {
        "joint_prim_path": str(prim.GetPath()) if prim and prim.IsValid() else path,
        "joint_prim_type": prim.GetTypeName() if prim and prim.IsValid() else None,
        "joint_enabled": attr_info(prim, "physics:jointEnabled"),
        "excludeFromArticulation": attr_info(prim, "physics:excludeFromArticulation"),
        "axis": attr_info(prim, "physics:axis"),
        "lowerLimit": attr_info(prim, "physics:lowerLimit"),
        "upperLimit": attr_info(prim, "physics:upperLimit"),
        "body0_targets": rel_targets(prim, "physics:body0"),
        "body1_targets": rel_targets(prim, "physics:body1"),
        "localPos0": attr_info(prim, "physics:localPos0"),
        "localPos1": attr_info(prim, "physics:localPos1"),
        "localRot0": attr_info(prim, "physics:localRot0"),
        "localRot1": attr_info(prim, "physics:localRot1"),
        "breakForce": attr_info(prim, "physics:breakForce"),
        "breakTorque": attr_info(prim, "physics:breakTorque"),
        "appliedSchemas": prim.GetAppliedSchemas() if prim and prim.IsValid() else [],
        "drives": drive_inventory(stage, prim) if prim and prim.IsValid() else [],
        "body0_exists": bool(stage.GetPrimAtPath(rel_targets(prim, "physics:body0")[0])) if rel_targets(prim, "physics:body0") else False,
        "body1_exists": bool(stage.GetPrimAtPath(rel_targets(prim, "physics:body1")[0])) if rel_targets(prim, "physics:body1") else False,
    }


def audit_v5l():
    from pxr import Usd

    d = OUT
    try:
        stage = Usd.Stage.Open(str(V5L_USD))
        data = joint_inventory(stage, "/World/PlateJoint")
        mp = stage.GetPrimAtPath("/World/MovingPlate")
        data["moving_plate"] = {
            "exists": bool(mp),
            "appliedSchemas": mp.GetAppliedSchemas() if mp and mp.IsValid() else [],
            "kinematicEnabled": attr_info(mp, "physics:kinematicEnabled"),
            "startsAsleep": attr_info(mp, "physics:startsAsleep"),
            "mass": attr_info(mp, "physics:mass"),
            "diagonalInertia": attr_info(mp, "physics:diagonalInertia"),
        }
        write_json(d / "schema_inventory.json", data)
        return data
    except Exception as exc:
        err = {"error": str(exc), "traceback": traceback.format_exc()}
        write_json(d / "schema_inventory.json", err)
        return err


def run_g00(app):
    from isaacsim.core.simulation_manager import SimulationManager

    d = OUT / "G00_free_rigid_body"
    try:
        stage, usd = make_stage("G00")
        add_box_body(stage, FREE, pos=(0, 0, 0), kinematic=False, velocity=(0, 1, 0))
        stage.GetRootLayer().Save()
        stage, tl = open_stage_for_physics(app, usd)
        p0, q0 = pose(FREE)
        prev = p0.copy()
        rows = []
        start = float(SimulationManager.get_simulation_time())
        for i in range(500):
            adv, cb = step_once()
            p, q = pose(FREE)
            vel = (p - prev) / DT
            prev = p.copy()
            rows.append({"step": i + 1, "time": float(SimulationManager.get_simulation_time()) - start, "motion_source": "usd_initial_velocity", "world_position": json.dumps(p.tolist()), "world_orientation": json.dumps(q.tolist()), "runtime_linear_velocity": json.dumps(vel.tolist()), "runtime_angular_velocity": json.dumps([0, 0, 0]), "COM_displacement": json.dumps((p - p0).tolist()), "callback_count": cb, "advanced_steps": adv, "all_finite": bool(np.all(np.isfinite(p)) and np.all(np.isfinite(q)) and np.all(np.isfinite(vel)))})
        tl.stop()
        write_csv(d / "trajectory.csv", rows)
        pf, qf = pose(FREE)
        disp = pf - p0
        prim = stage.GetPrimAtPath(FREE)
        summary = {"actual_displacement": disp.tolist(), "y_displacement_mm": float(disp[1]), "x_displacement_mm": float(disp[0]), "z_displacement_mm": float(disp[2]), "motion_source": "usd_initial_velocity", "kinematicEnabled": attr_info(prim, "physics:kinematicEnabled"), "startsAsleep": attr_info(prim, "physics:startsAsleep"), "all_finite": bool(all(r["all_finite"] for r in rows)), "passed": bool(abs(disp[1] - 1.0) < 0.05 and abs(disp[0]) < 0.02 and abs(disp[2]) < 0.02)}
        write_json(d / "summary.json", summary)
        return summary
    except Exception as exc:
        err = {"error": str(exc), "traceback": traceback.format_exc()}
        write_json(d / "error.json", err)
        return err


def run_joint_case(app, name: str, mode: str, dims=SMALL_DIMS):
    from isaacsim.core.simulation_manager import SimulationManager

    d = OUT / name
    try:
        stage, usd = make_stage(name)
        drive = None
        target0 = 0.0
        vel = (0, 1, 0)
        if mode in ("fixed", "runtime"):
            if mode == "fixed":
                drive = {"stiffness": 200.0, "damping": 30.0, "max_force": 1000.0}
            else:
                drive = {"stiffness": 90000.0, "damping": 600.0, "max_force": 1000.0}
            vel = (0, 0, 0)
            target0 = 0.8 if mode == "fixed" else 0.0
        joint_prim = add_prismatic(stage, drive=drive, target=target0, dims=dims, initial_velocity=vel)
        inv = joint_inventory(stage, JOINT)
        stage.GetRootLayer().Save()
        stage, tl = open_stage_for_physics(app, usd)
        target_attr = stage.GetPrimAtPath(JOINT).GetAttribute("drive:linear:physics:targetPosition")
        p_anchor0, q_anchor0 = pose(ANCHOR)
        p0, q0 = pose(MOVING)
        prev = p0.copy()
        rows = []
        steps = 750 if mode == "passive" else (700 if mode == "runtime" else 500)
        start = float(SimulationManager.get_simulation_time())
        first_target_change = None
        first_motion = None
        for i in range(steps):
            commanded = target0
            if mode == "runtime":
                if i <= 250:
                    commanded = 0.8 * smooth(i / 250)
                elif i <= 350:
                    commanded = 0.8
                elif i <= 600:
                    commanded = 0.8 * (1.0 - smooth((i - 350) / 250))
                else:
                    commanded = 0.0
                target_attr.Set(float(commanded))
                if first_target_change is None and abs(commanded) > 1e-8:
                    first_target_change = i + 1
            composed = target_attr.Get() if target_attr and target_attr.IsValid() else None
            adv, cb = step_once()
            p, q = pose(MOVING)
            pa, qa = pose(ANCHOR)
            actual = float(p[1] - pa[1])
            vel_est = (p - prev) / DT
            prev = p.copy()
            if first_motion is None and abs(actual) > 1e-5:
                first_motion = i + 1
            rows.append({"step": i + 1, "time": float(SimulationManager.get_simulation_time()) - start, "motion_source": "usd_initial_velocity" if mode == "passive" else "drive", "commanded_target": commanded, "composed_target_readback": composed, "actual_joint_position": actual, "actual_joint_velocity": float(vel_est[1]), "MovingBox_world_position": json.dumps(p.tolist()), "linear_velocity": json.dumps(vel_est.tolist()), "angular_error_rad": quat_angle(q), "constraint_error_xz": float(np.linalg.norm((p - pa)[[0, 2]])), "tracking_error": actual - commanded, "callback_count": cb, "advanced_steps": adv, "all_finite": bool(np.all(np.isfinite(p)) and np.all(np.isfinite(q)))})
        tl.stop()
        write_csv(d / "trajectory.csv", rows)
        actuals = np.array([r["actual_joint_position"] for r in rows], dtype=float)
        errs = np.array([abs(r["tracking_error"]) for r in rows], dtype=float)
        xz = np.array([r["constraint_error_xz"] for r in rows], dtype=float)
        rot = np.array([r["angular_error_rad"] for r in rows], dtype=float)
        summary = {"joint_inventory": inv, "drive_params": drive, "final_joint_position": float(actuals[-1]), "actual_y_displacement_mm": float(actuals[-1] - actuals[0]), "actual_total_displacement_mm": float(np.max(actuals) - np.min(actuals)), "max_tracking_error_mm": float(np.max(errs)), "return_residual_error_mm": float(actuals[-1]), "max_constraint_error_xz_mm": float(np.max(xz)), "max_rotation_error_rad": float(np.max(rot)), "first_target_change_step": first_target_change, "first_motion_step": first_motion, "all_finite": bool(all(r["all_finite"] for r in rows))}
        if mode == "passive":
            summary["passed"] = bool(actuals[-1] > 0.8 and np.max(actuals) <= 1.02 and np.max(xz) < 0.02 and np.max(rot) < 0.02 and summary["all_finite"])
        elif mode == "fixed":
            summary["final_error_mm"] = float(actuals[-1] - 0.8)
            summary["passed"] = bool(abs(actuals[-1] - 0.8) < 0.02 and np.max(xz) < 0.02 and np.max(rot) < 0.02 and summary["all_finite"])
        else:
            summary["passed"] = bool(abs(np.max(actuals) - 0.8) < 0.03 and np.max(errs) < 0.02 and abs(actuals[-1]) < 0.02 and np.max(xz) < 0.02 and summary["all_finite"])
        write_json(d / "summary.json", summary)
        return summary
    except Exception as exc:
        err = {"error": str(exc), "traceback": traceback.format_exc()}
        write_json(d / "error.json", err)
        return err


def read_json(path: Path):
    return json.loads(path.read_text()) if path.exists() else None


def aggregate(exit_codes):
    inv = read_json(OUT / "schema_inventory.json")
    g00 = read_json(OUT / "G00_free_rigid_body/summary.json") or read_json(OUT / "G00_free_rigid_body/error.json")
    g01 = read_json(OUT / "G01_passive_prismatic/summary.json") or read_json(OUT / "G01_passive_prismatic/error.json")
    g02 = read_json(OUT / "G02_official_constant_drive/summary.json") or read_json(OUT / "G02_official_constant_drive/error.json")
    g03 = read_json(OUT / "G03_runtime_target_drive/summary.json") or read_json(OUT / "G03_runtime_target_drive/error.json")
    g04 = read_json(OUT / "G04_project_plate/summary.json") or read_json(OUT / "G04_project_plate/error.json")
    first_fail = None
    for name, val in [("G00", g00), ("G01", g01), ("G02", g02), ("G03", g03), ("G04", g04)]:
        if not (val and val.get("passed")):
            first_fail = name
            break
    root = {
        "G00": "dynamic rigid body authoring/state initialization",
        "G01": "Prismatic Joint body relationship/frame/axis/limits",
        "G02": "Linear Drive authoring/instance/type/parameters",
        "G03": "runtime targetPosition update or physics sync",
        "G04": "project MovingPlate geometry/mass/inertia/collider structure",
        None: "none",
    }[first_fail]
    res = {"exit_codes": exit_codes, "schema_inventory": inv, "G00": g00, "G01": g01, "G02": g02, "G03": g03, "G04": g04, "first_failed_layer": first_fail, "root_cause": root, "final_report": str(OUT / "final_report.md")}
    write_json(OUT / "final_summary.json", res)
    write_report(res)
    return res


def write_report(r):
    inv = r.get("schema_inventory") or {}
    drives = inv.get("drives") or []
    drive_names = [d.get("instance_name") for d in drives]
    lines = [
        "# v5m Minimal Prismatic Drive Validation",
        "",
        "Scope: no coupon, no deformable, no attachment, no full finger, no contact, no kinematic target, no CPU Tensor fallback.",
        "",
        f"- v5l DriveAPI instances: `{drive_names}`.",
        f"- v5l appliedSchemas contains PhysicsDriveAPI:linear: `{'PhysicsDriveAPI:linear' in (inv.get('appliedSchemas') or [])}`.",
        f"- v5l limits: lower `{(inv.get('lowerLimit') or {}).get('value')}`, upper `{(inv.get('upperLimit') or {}).get('value')}`.",
        f"- v5l body0/body1 targets: `{inv.get('body0_targets')}` / `{inv.get('body1_targets')}`.",
        f"- G00 displacement: `{(r.get('G00') or {}).get('actual_displacement')}`; passed `{(r.get('G00') or {}).get('passed')}`.",
        f"- G01 Y displacement: `{(r.get('G01') or {}).get('actual_y_displacement_mm')}`; XZ max `{(r.get('G01') or {}).get('max_constraint_error_xz_mm')}`; rotation max `{(r.get('G01') or {}).get('max_rotation_error_rad')}`; passed `{(r.get('G01') or {}).get('passed')}`.",
        f"- G02 final joint position: `{(r.get('G02') or {}).get('final_joint_position')}`; final error `{(r.get('G02') or {}).get('final_error_mm')}`; passed `{(r.get('G02') or {}).get('passed')}`.",
        f"- G03 total displacement: `{(r.get('G03') or {}).get('actual_total_displacement_mm')}`; max tracking error `{(r.get('G03') or {}).get('max_tracking_error_mm')}`; residual `{(r.get('G03') or {}).get('return_residual_error_mm')}`; passed `{(r.get('G03') or {}).get('passed')}`.",
        f"- G04 total displacement: `{(r.get('G04') or {}).get('actual_total_displacement_mm')}`; max tracking error `{(r.get('G04') or {}).get('max_tracking_error_mm')}`; passed `{(r.get('G04') or {}).get('passed')}`.",
        f"- First failed layer: `{r.get('first_failed_layer')}`; root cause: `{r.get('root_cause')}`.",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")


def run_one(case: str):
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        if case == "G00":
            res = run_g00(app)
        elif case == "G01":
            res = run_joint_case(app, "G01_passive_prismatic", "passive")
        elif case == "G02":
            res = run_joint_case(app, "G02_official_constant_drive", "fixed")
        elif case == "G03":
            res = run_joint_case(app, "G03_runtime_target_drive", "runtime")
        elif case == "G04":
            res = run_joint_case(app, "G04_project_plate", "runtime", dims=PLATE_DIMS)
        else:
            raise ValueError(case)
        print(json.dumps({"status": "completed", "case": case, "result": res}, indent=2, default=str), flush=True)
    finally:
        app.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", choices=["G00", "G01", "G02", "G03", "G04"])
    parser.add_argument("--aggregate-only", action="store_true")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if args.aggregate_only:
        print(json.dumps({"status": "completed", **aggregate({"aggregate_only": 0})}, indent=2, default=str), flush=True)
        return
    if args.case:
        run_one(args.case)
        return
    exit_codes = {"inventory": 0}
    audit_v5l()
    for case in ("G00", "G01", "G02", "G03", "G04"):
        prev = aggregate(exit_codes)
        if case != "G00":
            gate = {"G01": "G00", "G02": "G01", "G03": "G02", "G04": "G03"}[case]
            if not (prev.get(gate) and prev[gate].get("passed")):
                write_json(OUT / {"G01": "G01_passive_prismatic", "G02": "G02_official_constant_drive", "G03": "G03_runtime_target_drive", "G04": "G04_project_plate"}[case] / "error.json", {"skipped": True, "reason": f"{gate} did not pass"})
                continue
        proc = subprocess.run([sys.executable, str(Path(__file__).resolve()), "--case", case], cwd=str(PROJECT))
        exit_codes[case] = proc.returncode
    result = aggregate(exit_codes)
    print(json.dumps({"status": "completed", **result}, indent=2, default=str), flush=True)


if __name__ == "__main__":
    main()
