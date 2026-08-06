#!/usr/bin/env python3
"""v5l: PhysxBase damping collision compatibility and prismatic plate checks.

Scope: H00 official coupon only. No full finger, attachment, theta2, torque,
-30 deg experiment, friction/solver scans, elasticity damping scan, or CPU
Tensor fallback.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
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
OUT = PROJECT / "results/diagnostic/runtime_validation_v5l"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
DT = 0.002
TPS = 500
MPU = 0.001
SCENE = "/World/PhysicsScene"
COUPON = "/World/Coupon"
STATIC_PLATE = "/World/StaticBoxPlate"
MOVING_PLATE = "/World/MovingPlate"
PLATE_JOINT = "/World/PlateJoint"

REST = np.array(
    [
        (0, 1, 0),
        (30, 1, 0),
        (30, 11, 0),
        (0, 11, 0),
        (0, 1, 10),
        (30, 1, 10),
        (30, 11, 10),
        (0, 11, 10),
    ],
    dtype=float,
)
TETS0 = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]
AXIS = int(np.argmax(np.ptp(REST, axis=0)))  # coupon length axis, X for H00
FIXED = np.where(np.isclose(REST[:, AXIS], np.min(REST[:, AXIS])))[0].astype(int).tolist()
DYNAMIC = np.where(np.isclose(REST[:, AXIS], np.max(REST[:, AXIS])))[0].astype(int).tolist()
REST_LEN = float(np.ptp(REST, axis=0)[AXIS])
REST_VOL = None
IMPACT_AXIS = 1  # v5h collision direction, Y in the current stage.
SPEED = -50.0
STATIC_PLATE_DIMS = np.array([50.0, 2.0, 30.0], dtype=float)
MOVING_PLATE_DIMS = np.array([50.0, 2.0, 30.0], dtype=float)
PLA_DENSITY = 1.25e-6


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


def flat_nodes(value) -> np.ndarray:
    arr = npvalue(value)
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=float).reshape(-1, 3)


def flat_indices(value) -> np.ndarray:
    arr = npvalue(value)
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=int)


def signed_tet_volume(points: np.ndarray, tet) -> float:
    p0, p1, p2, p3 = [points[i] for i in tet]
    return float(np.dot(p1 - p0, np.cross(p2 - p0, p3 - p0)) / 6.0)


TETS = []
for tet0 in TETS0:
    tet = list(tet0)
    if signed_tet_volume(REST, tet) < 0.0:
        tet[0], tet[1] = tet[1], tet[0]
    TETS.append(tuple(tet))
REST_VOL = float(sum(signed_tet_volume(REST, t) for t in TETS))


def tet_volumes(points: np.ndarray) -> tuple[np.ndarray, bool]:
    vols = np.array([signed_tet_volume(points, t) for t in TETS], dtype=float)
    return vols, bool(np.any(vols <= 0.0))


def attr_value(prim, name: str):
    attr = prim.GetAttribute(name) if prim and prim.IsValid() else None
    out = {"exists_on_prim": bool(attr), "authored": False, "composed": None}
    if attr:
        try:
            out["authored"] = bool(attr.HasAuthoredValueOpinion())
            out["composed"] = attr.Get()
        except Exception as exc:
            out["composed"] = f"{type(exc).__name__}: {exc}"
    return out


def smooth(u: float) -> float:
    u = min(max(float(u), 0.0), 1.0)
    return 10 * u**3 - 15 * u**4 + 6 * u**5


def make_base_stage(case: str):
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

    usd = USD_DIR / f"coupon_v5l_{case}.usd"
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
        px.CreateEnableGPUDynamicsAttr().Set(True)
    except Exception:
        scene.GetPrim().CreateAttribute("physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool).Set(True)
    scene.GetPrim().CreateAttribute("physxScene:broadphaseType", Sdf.ValueTypeNames.Token).Set("GPU")
    scene.GetPrim().CreateAttribute("physxScene:solverType", Sdf.ValueTypeNames.Token).Set("TGS")
    return stage, usd


def add_h00_coupon(stage, case: str, current_body: str | None = None):
    from omni.physx.scripts import deformableUtils
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

    mat_path = f"/World/Materials/Ecoflex_{case}"
    deformableUtils.add_deformable_material(
        stage,
        mat_path,
        density=1.04e-6,
        static_friction=0.0,
        dynamic_friction=0.0,
        youngs_modulus=55.0,
        poissons_ratio=0.42,
    )
    mat = stage.GetPrimAtPath(mat_path)
    mat.CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(0.0)

    tet = UsdGeom.TetMesh.Define(stage, COUPON)
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in REST])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in TETS])
    helper_ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path(COUPON))
    tet.GetSurfaceFaceVertexIndicesAttr().Set(UsdGeom.TetMesh.ComputeSurfaceFaces(tet, Usd.TimeCode.Default()))
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(mat))
    prim = tet.GetPrim()
    prim.CreateAttribute("omniphysics:startsAsleep", Sdf.ValueTypeNames.Bool).Set(False)
    prim.CreateAttribute("omniphysics:kinematicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    prim.CreateRelationship("omniphysics:simulationOwner").SetTargets([Sdf.Path(SCENE)])
    prim.CreateAttribute("physxDeformableBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    if current_body == "zero":
        prim.ApplyAPI("PhysxBaseDeformableBodyAPI")
        vals = {
            "physxDeformableBody:linearDamping": 0.0,
            "physxDeformableBody:settlingDamping": 0.0,
            "physxDeformableBody:settlingThreshold": 0.0,
            "physxDeformableBody:sleepThreshold": 0.0,
        }
        for name, value in vals.items():
            prim.CreateAttribute(name, Sdf.ValueTypeNames.Float).Set(value)
    elif current_body == "settling":
        prim.ApplyAPI("PhysxBaseDeformableBodyAPI")
        vals = {
            "physxDeformableBody:linearDamping": 0.0,
            "physxDeformableBody:settlingDamping": 10.0,
            "physxDeformableBody:settlingThreshold": 0.1,
            "physxDeformableBody:sleepThreshold": 0.0,
        }
        for name, value in vals.items():
            prim.CreateAttribute(name, Sdf.ValueTypeNames.Float).Set(value)
    return bool(helper_ok)


def add_static_plate(stage, path=STATIC_PLATE, center=None, dims=STATIC_PLATE_DIMS):
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

    if center is None:
        center = np.array([15.0, -100.0, 5.0], dtype=float)
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(*[float(x) for x in center]))
    cube.AddScaleOp().Set(Gf.Vec3d(*[float(x) for x in dims]))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim()).CreateCollisionEnabledAttr().Set(True)
    PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
    cube.GetPrim().CreateRelationship("physics:simulationOwner").SetTargets([SCENE])
    return cube.GetPrim()


def plate_mass_props(dims=MOVING_PLATE_DIMS):
    lx, ly, lz = [float(x) for x in dims]
    volume = lx * ly * lz
    mass = volume * PLA_DENSITY
    ixx = mass * (ly * ly + lz * lz) / 12.0
    iyy = mass * (lx * lx + lz * lz) / 12.0
    izz = mass * (lx * lx + ly * ly) / 12.0
    return {"volume_mm3": volume, "mass_kg": mass, "Ixx_kg_mm2": ixx, "Iyy_kg_mm2": iyy, "Izz_kg_mm2": izz}


def add_prismatic_plate(stage, initial_center, drive_params):
    from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics

    base = UsdGeom.Xform.Define(stage, "/World/PlateBase")
    base.AddTranslateOp().Set(Gf.Vec3d(*[float(x) for x in initial_center]))
    base_rb = UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
    base_rb.CreateRigidBodyEnabledAttr().Set(True)
    base_rb.CreateKinematicEnabledAttr().Set(True)
    PhysxSchema.PhysxRigidBodyAPI.Apply(base.GetPrim())
    base.GetPrim().CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    base.GetPrim().CreateRelationship("physics:simulationOwner").SetTargets([Sdf.Path(SCENE)])

    root = UsdGeom.Xform.Define(stage, MOVING_PLATE)
    root.AddTranslateOp().Set(Gf.Vec3d(*[float(x) for x in initial_center]))
    rb = UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    rb.CreateRigidBodyEnabledAttr().Set(True)
    rb.CreateKinematicEnabledAttr().Set(False)
    PhysxSchema.PhysxRigidBodyAPI.Apply(root.GetPrim())
    root.GetPrim().CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    root.GetPrim().CreateRelationship("physics:simulationOwner").SetTargets([Sdf.Path(SCENE)])
    mass_props = plate_mass_props()
    mass_api = UsdPhysics.MassAPI.Apply(root.GetPrim())
    mass_api.CreateMassAttr().Set(float(mass_props["mass_kg"]))
    mass_api.CreateCenterOfMassAttr().Set(Gf.Vec3f(0, 0, 0))
    mass_api.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(float(mass_props["Ixx_kg_mm2"]), float(mass_props["Iyy_kg_mm2"]), float(mass_props["Izz_kg_mm2"])))

    shape = UsdGeom.Cube.Define(stage, f"{MOVING_PLATE}/Shape")
    shape.CreateSizeAttr(1.0)
    shape.AddScaleOp().Set(Gf.Vec3d(*[float(x) for x in MOVING_PLATE_DIMS]))
    UsdPhysics.CollisionAPI.Apply(shape.GetPrim()).CreateCollisionEnabledAttr().Set(True)
    PhysxSchema.PhysxCollisionAPI.Apply(shape.GetPrim())

    joint = UsdPhysics.PrismaticJoint.Define(stage, PLATE_JOINT)
    joint.CreateAxisAttr().Set(UsdPhysics.Tokens.y)
    joint.CreateBody0Rel().SetTargets([Sdf.Path("/World/PlateBase")])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(MOVING_PLATE)])
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    joint.CreateLowerLimitAttr().Set(-0.05)
    joint.CreateUpperLimitAttr().Set(1.1)
    PhysxSchema.JointStateAPI.Apply(joint.GetPrim(), "linear")
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
    drive.CreateTargetPositionAttr().Set(0.0)
    drive.CreateTargetVelocityAttr().Set(0.0)
    drive.CreateStiffnessAttr().Set(float(drive_params["stiffness"]))
    drive.CreateDampingAttr().Set(float(drive_params["damping"]))
    drive.CreateMaxForceAttr().Set(float(drive_params["max_force"]))
    return mass_props, joint.GetPrim(), drive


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
    SimulationManager.set_backend("warp")
    SimulationManager.set_device("cuda:0")
    SimulationManager.set_default_physics_scene(SCENE)
    SimulationManager.setup_simulation(dt=DT, device="cuda:0")
    tl.play()
    SimulationManager.step(steps=1, update_fabric=False)
    return ctx.get_stage(), tl


def step_once():
    from isaacsim.core.simulation_manager import SimulationManager

    count = {"n": 0}

    def cb(step, total_steps):
        count["n"] += 1

    before = int(SimulationManager.get_num_physics_steps())
    SimulationManager.step(steps=1, callback=cb, update_fabric=False)
    after = int(SimulationManager.get_num_physics_steps())
    return after - before, count["n"]


def create_deformable_view(app):
    import omni.physics.tensors as tensors
    import omni.usd

    sid = omni.usd.get_context().get_stage_id()
    last = None
    for _ in range(30):
        try:
            sv = tensors.create_simulation_view("warp", stage_id=sid)
            try:
                sv.set_subspace_roots("/")
            except Exception:
                pass
            bv = sv.create_volume_deformable_body_view(COUPON)
            if int(getattr(bv, "count", 0)) == 1 and (not hasattr(bv, "check") or bv.check()):
                return bv
            last = f"count={getattr(bv, 'count', None)}"
        except Exception as exc:
            last = f"{type(exc).__name__}: {exc}"
        app.update()
    raise RuntimeError(f"failed to create deformable view: {last}")


def create_rigid_view(app):
    import omni.physics.tensors as tensors
    import omni.usd

    sid = omni.usd.get_context().get_stage_id()
    last = None
    for _ in range(30):
        try:
            sv = tensors.create_simulation_view("warp", stage_id=sid)
            rv = sv.create_rigid_body_view(MOVING_PLATE)
            ok = (not hasattr(rv, "check")) or rv.check()
            if int(getattr(rv, "count", 0)) == 1 and ok:
                return rv
            last = f"count={getattr(rv, 'count', None)}, check={ok}"
        except Exception as exc:
            last = f"{type(exc).__name__}: {exc}"
        app.update()
    raise RuntimeError(f"failed to create rigid view: {last}")


def set_nodes(view, positions=None, velocities=None, targets=None):
    import warp as wp

    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    if positions is not None:
        view.set_simulation_nodal_positions(wp.array(np.asarray(positions, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda"), idx)
    if velocities is not None:
        view.set_simulation_nodal_velocities(wp.array(np.asarray(velocities, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda"), idx)
    if targets is not None:
        view.set_simulation_nodal_kinematic_targets(wp.array(np.asarray(targets, dtype=np.float32).reshape(1, -1, 4), dtype=wp.float32, device="cuda"), idx)


def target_array(pos, fixed=(), dynamic=()):
    targets = np.zeros((len(pos), 4), dtype=np.float32)
    targets[:, :3] = pos.astype(np.float32)
    targets[:, 3] = 1.0
    for i in fixed:
        targets[i, :3] = REST[i].astype(np.float32)
        targets[i, 3] = 0.0
    for i in dynamic:
        targets[i, 3] = 1.0
    return targets


def cube_aabb_from_center(center, dims=MOVING_PLATE_DIMS):
    center = np.asarray(center, dtype=float)
    half = np.asarray(dims, dtype=float) * 0.5
    return center - half, center + half


def static_cube_corners(stage, path=STATIC_PLATE):
    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(path)
    half = float(UsdGeom.Cube(prim).GetSizeAttr().Get() or 1.0) * 0.5
    local = np.array([[x, y, z] for x in (-half, half) for y in (-half, half) for z in (-half, half)], dtype=float)
    mat = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
    return np.asarray([[*mat.Transform(Gf.Vec3d(*p))] for p in local], dtype=float)


def signed_gap_y(coupon_nodes, plate_min, plate_max) -> float:
    return float(np.min(coupon_nodes[:, IMPACT_AXIS]) - plate_max[IMPACT_AXIS])


def coupon_length(pos):
    fixed = np.mean(pos[FIXED], axis=0)
    dyn = np.mean(pos[DYNAMIC], axis=0)
    return float(dyn[AXIS] - fixed[AXIS])


def run_dc(app, case: str):
    from isaacsim.core.simulation_manager import SimulationManager

    d = OUT / "damping_collision_compatibility" / case
    try:
        current = {"DC0_baseline": None, "DC1_current_zero": "zero", "DC2_current_settling": "settling"}[case]
        stage, usd = make_base_stage(case)
        helper_ok = add_h00_coupon(stage, case, current_body=current)
        add_static_plate(stage)
        stage.GetRootLayer().Save()
        stage, tl = open_stage_for_physics(app, usd)
        view = create_deformable_view(app)
        rest = flat_nodes(view.get_rest_nodal_positions())
        set_nodes(view, positions=rest, velocities=np.zeros_like(rest), targets=target_array(rest, dynamic=list(range(len(rest)))))
        col0 = flat_nodes(view.get_collision_nodal_positions())
        mn = np.min(col0, axis=0)
        mx = np.max(col0, axis=0)
        center = (mn + mx) * 0.5
        center[IMPACT_AXIS] = float(mn[IMPACT_AXIS] - 2.0 - STATIC_PLATE_DIMS[IMPACT_AXIS] * 0.5)
        from pxr import Gf

        stage.GetPrimAtPath(STATIC_PLATE).GetAttribute("xformOp:translate").Set(Gf.Vec3d(*[float(x) for x in center]))
        corners = static_cube_corners(stage, STATIC_PLATE)
        pmin, pmax = np.min(corners, axis=0), np.max(corners, axis=0)
        vel0 = np.zeros_like(rest)
        vel0[:, IMPACT_AXIS] = SPEED
        set_nodes(view, velocities=vel0)
        pos0 = flat_nodes(view.get_simulation_nodal_positions()).copy()
        shape0 = pos0 - np.mean(pos0, axis=0)
        start = float(SimulationManager.get_simulation_time())
        rows = []
        for i in range(61):
            sim = flat_nodes(view.get_simulation_nodal_positions())
            vel = flat_nodes(view.get_simulation_nodal_velocities())
            col = flat_nodes(view.get_collision_nodal_positions())
            shape = sim - np.mean(sim, axis=0)
            g = signed_gap_y(col, pmin, pmax)
            rows.append(
                {
                    "physics_step": i,
                    "simulation_time": float(SimulationManager.get_simulation_time()) - start,
                    "signed_gap": g,
                    "mean_impact_velocity": float(np.mean(vel[:, IMPACT_AXIS])),
                    "minimum_impact_velocity": float(np.min(vel[:, IMPACT_AXIS])),
                    "maximum_penetration": max(0.0, -g),
                    "maximum_relative_node_deformation": float(np.max(np.linalg.norm(shape - shape0, axis=1))),
                    "all_finite": bool(np.all(np.isfinite(sim)) and np.all(np.isfinite(vel)) and np.all(np.isfinite(col))),
                }
            )
            if i < 60:
                adv, cb = step_once()
                rows[-1]["advanced_steps"] = adv
                rows[-1]["callback_count"] = cb
        tl.stop()
        write_csv(d / "trajectory.csv", rows)
        prim = stage.GetPrimAtPath(COUPON)
        col_idx = flat_indices(view.get_collision_element_indices())
        sim_idx = flat_indices(view.get_simulation_element_indices())
        v = np.array([float(r["mean_impact_velocity"]) for r in rows])
        pen = np.array([float(r["maximum_penetration"]) for r in rows])
        deform = np.array([float(r["maximum_relative_node_deformation"]) for r in rows])
        first_change = next((int(r["physics_step"]) for r in rows if abs(float(r["mean_impact_velocity"]) - v[0]) > 5.0), None)
        summary = {
            "case": case,
            "helper_ok": helper_ok,
            "appliedSchemas": prim.GetAppliedSchemas(),
            "collision_node_count": int(len(col0)),
            "collision_element_count": int(len(col_idx)),
            "simulation_element_count": int(len(sim_idx)),
            "active_deformable_collider_count": int(1 if len(col0) > 0 and len(col_idx) > 0 else 0),
            "deformableBodyEnabled": attr_value(prim, "physxDeformableBody:deformableBodyEnabled"),
            "collisionEnabled": attr_value(prim, "physics:collisionEnabled"),
            "first_velocity_change_step": first_change,
            "max_penetration_mm": float(np.max(pen)),
            "max_relative_deformation_mm": float(np.max(deform)),
            "final_mean_velocity_mm_s": float(v[-1]),
            "all_finite": bool(all(r["all_finite"] for r in rows)),
            "collided": bool(first_change is not None and np.max(deform) > 1e-7 and np.max(pen) < 4.0 and all(r["all_finite"] for r in rows)),
        }
        write_json(d / "summary.json", summary)
        return summary
    except Exception as exc:
        err = {"case": case, "error": str(exc), "traceback": traceback.format_exc()}
        write_json(d / "error.json", err)
        return err


def make_prismatic_stage(case: str, drive_params, include_coupon=False):
    stage, usd = make_base_stage(case)
    if include_coupon:
        add_h00_coupon(stage, case, current_body=None)
        initial = np.array([15.0, REST[:, IMPACT_AXIS].min() - 0.5 - MOVING_PLATE_DIMS[IMPACT_AXIS] * 0.5, 5.0], dtype=float)
    else:
        initial = np.array([0.0, 0.0, 0.0], dtype=float)
    mass_props, joint_prim, drive = add_prismatic_plate(stage, initial, drive_params)
    stage.GetRootLayer().Save()
    return usd, mass_props, joint_prim.GetAppliedSchemas(), {
        "drive_instance": "linear",
        "targetPosition": attr_value(joint_prim, "drive:linear:physics:targetPosition"),
        "targetVelocity": attr_value(joint_prim, "drive:linear:physics:targetVelocity"),
        "stiffness": attr_value(joint_prim, "drive:linear:physics:stiffness"),
        "damping": attr_value(joint_prim, "drive:linear:physics:damping"),
        "maxForce": attr_value(joint_prim, "drive:linear:physics:maxForce"),
    }


def rigid_transform(rv=None):
    if rv is not None:
        try:
            return npvalue(rv.get_transforms()).reshape(-1, 7)[0]
        except Exception:
            pass
    import isaacsim.core.experimental.utils.backend as backend_utils
    import isaacsim.core.experimental.utils.xform as xform_utils

    with backend_utils.use_backend("fabric"):
        pos, quat_wxyz = xform_utils.get_world_pose(MOVING_PLATE, device="cpu")
    p = npvalue(pos).reshape(3)
    q = npvalue(quat_wxyz).reshape(4)
    return np.array([p[0], p[1], p[2], q[1], q[2], q[3], q[0]], dtype=float)


def rigid_velocity(rv=None, prev_pos=None, cur_pos=None):
    if rv is not None:
        try:
            return npvalue(rv.get_velocities()).reshape(-1, 6)[0]
        except Exception:
            pass
    out = np.zeros(6, dtype=float)
    if prev_pos is not None and cur_pos is not None:
        out[:3] = (np.asarray(cur_pos, dtype=float) - np.asarray(prev_pos, dtype=float)) / DT
    return out


def run_prismatic_free(app, attempt_name: str, drive_params):
    from isaacsim.core.simulation_manager import SimulationManager

    d = OUT / "prismatic_plate_free_motion" / attempt_name
    try:
        usd, mass_props, joint_schemas, drive_info = make_prismatic_stage(f"free_{attempt_name}", drive_params, include_coupon=False)
        stage, tl = open_stage_for_physics(app, usd)
        rv = create_rigid_view(app)
        drive = stage.GetPrimAtPath(PLATE_JOINT).GetAttribute("drive:linear:physics:targetPosition")
        first = rigid_transform(rv).copy()
        start_y = float(first[IMPACT_AXIS])
        prev_pos = first[:3].copy()
        start = float(SimulationManager.get_simulation_time())
        rows = []
        for i in range(701):
            if i <= 250:
                target = 0.8 * smooth(i / 250.0)
            elif i <= 350:
                target = 0.8
            elif i <= 600:
                target = 0.8 * (1.0 - smooth((i - 350) / 250.0))
            else:
                target = 0.0
            drive.Set(float(target))
            adv, cb = step_once()
            rt = rigid_transform(rv)
            vel = rigid_velocity(rv, prev_pos=prev_pos, cur_pos=rt[:3])
            prev_pos = rt[:3].copy()
            actual = float(rt[IMPACT_AXIS] - start_y)
            pmin, pmax = cube_aabb_from_center(rt[:3])
            rows.append(
                {
                    "physics_step": i + 1,
                    "simulation_time": float(SimulationManager.get_simulation_time()) - start,
                    "commanded_joint_position": target,
                    "actual_joint_position": actual,
                    "joint_velocity": float(vel[IMPACT_AXIS]),
                    "plate_world_position": json.dumps([float(x) for x in rt[:3]]),
                    "plate_collision_AABB": json.dumps([[float(x) for x in pmin], [float(x) for x in pmax]]),
                    "tracking_error": actual - target,
                    "drive_target": float(drive.Get()),
                    "callback_count": cb,
                    "advanced_steps": adv,
                    "all_finite": bool(np.all(np.isfinite(rt)) and np.all(np.isfinite(vel))),
                }
            )
        tl.stop()
        write_csv(d / "trajectory.csv", rows)
        errs = np.array([abs(float(r["tracking_error"])) for r in rows])
        actuals = np.array([float(r["actual_joint_position"]) for r in rows])
        summary = {
            "case": attempt_name,
            "mass_props": mass_props,
            "joint_axis": "Y",
            "joint_appliedSchemas": joint_schemas,
            "drive_info": drive_info,
            "drive_params": drive_params,
            "max_tracking_error_mm": float(np.max(errs)),
            "actual_total_displacement_mm": float(np.max(actuals) - np.min(actuals)),
            "return_residual_error_mm": float(actuals[-1]),
            "callback_count_total": int(sum(int(r["callback_count"]) for r in rows)),
            "simulation_time_s": float(rows[-1]["simulation_time"]),
            "all_finite": bool(all(r["all_finite"] for r in rows)),
            "passed": bool(np.max(errs) < 0.02 and abs((np.max(actuals) - np.min(actuals)) - 0.8) < 0.03 and abs(actuals[-1]) < 0.02 and all(r["all_finite"] for r in rows)),
        }
        write_json(d / "summary.json", summary)
        return summary
    except Exception as exc:
        err = {"case": attempt_name, "drive_params": drive_params, "error": str(exc), "traceback": traceback.format_exc()}
        write_json(d / "error.json", err)
        return err


def run_prismatic_compression(app, drive_params):
    from isaacsim.core.simulation_manager import SimulationManager

    d = OUT / "prismatic_plate_compression"
    try:
        usd, mass_props, joint_schemas, drive_info = make_prismatic_stage("compression", drive_params, include_coupon=True)
        stage, tl = open_stage_for_physics(app, usd)
        rv = create_rigid_view(app)
        dv = create_deformable_view(app)
        rest = flat_nodes(dv.get_rest_nodal_positions())
        set_nodes(dv, positions=rest, velocities=np.zeros_like(rest), targets=target_array(rest, fixed=FIXED, dynamic=DYNAMIC))
        drive = stage.GetPrimAtPath(PLATE_JOINT).GetAttribute("drive:linear:physics:targetPosition")
        first = rigid_transform(rv).copy()
        start_y = float(first[IMPACT_AXIS])
        prev_pos = first[:3].copy()
        rest_length = coupon_length(rest)
        start = float(SimulationManager.get_simulation_time())
        rows = []
        first_contact_time = None
        for i in range(1250):
            if i <= 250:
                target = 0.5 * smooth(i / 250.0)
            elif i <= 500:
                target = 0.5 + 0.3 * smooth((i - 250) / 250.0)
            elif i <= 750:
                target = 0.8
            elif i <= 1000:
                target = 0.8 * (1.0 - smooth((i - 750) / 250.0))
            else:
                target = 0.0
            drive.Set(float(target))
            adv, cb = step_once()
            rt = rigid_transform(rv)
            vel = rigid_velocity(rv, prev_pos=prev_pos, cur_pos=rt[:3])
            prev_pos = rt[:3].copy()
            pos = flat_nodes(dv.get_simulation_nodal_positions())
            nodal_vel = flat_nodes(dv.get_simulation_nodal_velocities())
            col = flat_nodes(dv.get_collision_nodal_positions())
            pmin, pmax = cube_aabb_from_center(rt[:3])
            g = signed_gap_y(col, pmin, pmax)
            if first_contact_time is None and g <= 0.0:
                first_contact_time = float(SimulationManager.get_simulation_time()) - start
            length = coupon_length(pos)
            vols, neg = tet_volumes(pos)
            row = {
                "physics_step": i + 1,
                "simulation_time": float(SimulationManager.get_simulation_time()) - start,
                "drive_target_position": target,
                "actual_prismatic_position": float(rt[IMPACT_AXIS] - start_y),
                "plate_world_position": json.dumps([float(x) for x in rt[:3]]),
                "plate_velocity": json.dumps([float(x) for x in vel[:3]]),
                "plate_collision_AABB": json.dumps([[float(x) for x in pmin], [float(x) for x in pmax]]),
                "coupon_collision_surface": json.dumps({"min": [float(x) for x in np.min(col, axis=0)], "max": [float(x) for x in np.max(col, axis=0)]}),
                "signed_gap": g,
                "maximum_penetration": max(0.0, -g),
                "coupon_length": length,
                "coupon_length_change": length - rest_length,
                "dynamic_face_displacement": float(np.mean(pos[DYNAMIC, AXIS]) - np.mean(rest[DYNAMIC, AXIS])),
                "maximum_relative_node_deformation": float(np.max(np.linalg.norm(pos - rest, axis=1))),
                "maximum_node_speed": float(np.max(np.linalg.norm(nodal_vel, axis=1))),
                "all_tet_volumes": json.dumps([float(x) for x in vols]),
                "has_negative_tet": neg,
                "callback_count": cb,
                "advanced_steps": adv,
                "all_finite": bool(np.all(np.isfinite(rt)) and np.all(np.isfinite(pos)) and np.all(np.isfinite(nodal_vel))),
            }
            rows.append(row)
        tl.stop()
        write_csv(d / "trajectory.csv", rows)
        length_changes = np.array([float(r["coupon_length_change"]) for r in rows])
        deforms = np.array([float(r["maximum_relative_node_deformation"]) for r in rows])
        pens = np.array([float(r["maximum_penetration"]) for r in rows])
        summary = {
            "case": "prismatic_plate_compression",
            "mass_props": mass_props,
            "joint_axis": "Y",
            "joint_appliedSchemas": joint_schemas,
            "drive_info": drive_info,
            "drive_params": drive_params,
            "ran": True,
            "first_contact_time_s": first_contact_time,
            "max_coupon_length_shortening_mm": float(max(0.0, -np.min(length_changes))),
            "max_relative_node_deformation_mm": float(np.max(deforms)),
            "max_penetration_mm": float(np.max(pens)),
            "tet_flipped": bool(any(r["has_negative_tet"] for r in rows)),
            "withdraw_residual_deformation_mm": float(rows[-1]["maximum_relative_node_deformation"]),
            "all_finite": bool(all(r["all_finite"] for r in rows)),
            "passed": bool(first_contact_time is not None and max(0.0, -np.min(length_changes)) > 0.05 and np.max(deforms) > 0.05 and np.max(pens) < 4.0 and not any(r["has_negative_tet"] for r in rows) and all(r["all_finite"] for r in rows)),
        }
        write_json(d / "summary.json", summary)
        return summary
    except Exception as exc:
        err = {"case": "prismatic_plate_compression", "ran": False, "error": str(exc), "traceback": traceback.format_exc()}
        write_json(d / "error.json", err)
        return err


def read_json(path: Path):
    if path.exists():
        return json.loads(path.read_text())
    return None


def aggregate(exit_codes):
    results = {
        "exit_codes": exit_codes,
        "DC0": read_json(OUT / "damping_collision_compatibility/DC0_baseline/summary.json") or read_json(OUT / "damping_collision_compatibility/DC0_baseline/error.json"),
        "DC1": read_json(OUT / "damping_collision_compatibility/DC1_current_zero/summary.json") or read_json(OUT / "damping_collision_compatibility/DC1_current_zero/error.json"),
        "DC2": read_json(OUT / "damping_collision_compatibility/DC2_current_settling/summary.json") or read_json(OUT / "damping_collision_compatibility/DC2_current_settling/error.json"),
        "free_attempts": [],
        "compression": read_json(OUT / "prismatic_plate_compression/summary.json") or read_json(OUT / "prismatic_plate_compression/error.json"),
    }
    for name in ("attempt1", "attempt2", "attempt3"):
        val = read_json(OUT / f"prismatic_plate_free_motion/{name}/summary.json") or read_json(OUT / f"prismatic_plate_free_motion/{name}/error.json")
        if val:
            results["free_attempts"].append(val)
    passed_free = next((x for x in results["free_attempts"] if x.get("passed")), None)
    results["free_selected"] = passed_free or (results["free_attempts"][-1] if results["free_attempts"] else None)
    results["physxbase_breaks_collision"] = bool(results["DC1"] and results["DC1"].get("collided") is False or results["DC2"] and results["DC2"].get("collided") is False)
    results["current_settling_contact_allowed"] = bool(results["DC1"] and results["DC1"].get("collided") and results["DC2"] and results["DC2"].get("collided"))
    results["final_report"] = str(OUT / "final_report.md")
    write_json(OUT / "final_summary.json", results)
    write_report(results)
    return results


def write_report(r):
    dc0, dc1, dc2 = r.get("DC0", {}), r.get("DC1", {}), r.get("DC2", {})
    free = r.get("free_selected") or {}
    comp = r.get("compression") or {}
    mass = free.get("mass_props") or comp.get("mass_props") or plate_mass_props()
    lines = [
        "# v5l Damping Collision and Prismatic Plate Validation",
        "",
        "Scope: no full finger, no attachment, no theta2, no torque calibration, no -30 deg experiment, no friction/solver scan, no CPU Tensor fallback.",
        "",
        f"- DC0 collided: `{dc0.get('collided')}`; max penetration `{dc0.get('max_penetration_mm')}` mm.",
        f"- DC1 collided: `{dc1.get('collided')}`; max penetration `{dc1.get('max_penetration_mm')}` mm.",
        f"- DC2 collided: `{dc2.get('collided')}`; max penetration `{dc2.get('max_penetration_mm')}` mm.",
        f"- PhysxBaseDeformableBodyAPI breaks collision: `{r.get('physxbase_breaks_collision')}`.",
        f"- Current settling damping allowed for contact model: `{r.get('current_settling_contact_allowed')}`.",
        f"- MovingPlate mass/inertia: `{mass}`.",
        f"- Prismatic Joint axis: `{free.get('joint_axis') or comp.get('joint_axis')}`.",
        f"- Free motion selected attempt: `{free.get('case')}`; max tracking error `{free.get('max_tracking_error_mm')}` mm.",
        f"- Free motion actual total displacement: `{free.get('actual_total_displacement_mm')}` mm.",
        f"- Free motion return residual error: `{free.get('return_residual_error_mm')}` mm.",
        f"- Compression ran: `{comp.get('ran', False)}`; passed `{comp.get('passed')}`.",
        f"- First contact time: `{comp.get('first_contact_time_s')}` s.",
        f"- Max coupon length shortening: `{comp.get('max_coupon_length_shortening_mm')}` mm.",
        f"- Max relative node deformation: `{comp.get('max_relative_node_deformation_mm')}` mm.",
        f"- Max penetration: `{comp.get('max_penetration_mm')}` mm.",
        f"- Tet flipped: `{comp.get('tet_flipped')}`.",
        f"- Withdraw residual deformation: `{comp.get('withdraw_residual_deformation_mm')}` mm.",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")


def run_one(case: str):
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        if case.startswith("DC"):
            mapping = {"DC0": "DC0_baseline", "DC1": "DC1_current_zero", "DC2": "DC2_current_settling"}
            res = run_dc(app, mapping[case])
        elif case == "free1":
            res = run_prismatic_free(app, "attempt1", {"stiffness": 40.0, "damping": 1.0, "max_force": 2.0})
        elif case == "free2":
            res = run_prismatic_free(app, "attempt2", {"stiffness": 120.0, "damping": 1.0, "max_force": 2.0})
        elif case == "free3":
            res = run_prismatic_free(app, "attempt3", {"stiffness": 120.0, "damping": 4.0, "max_force": 5.0})
        elif case == "compression":
            selected = aggregate({}).get("free_selected") or {}
            params = selected.get("drive_params") or {"stiffness": 120.0, "damping": 4.0, "max_force": 5.0}
            res = run_prismatic_compression(app, params)
        else:
            raise ValueError(case)
        print(json.dumps({"status": "completed", "case": case, "result": res}, indent=2, default=str), flush=True)
    finally:
        app.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", choices=["DC0", "DC1", "DC2", "free1", "free2", "free3", "compression"])
    parser.add_argument("--aggregate-only", action="store_true")
    args = parser.parse_args()
    if args.aggregate_only:
        print(json.dumps({"status": "completed", **aggregate({"aggregate_only": 0})}, indent=2, default=str), flush=True)
        return
    if args.case:
        run_one(args.case)
        return
    OUT.mkdir(parents=True, exist_ok=True)
    exit_codes = {}
    for case in ("DC0", "DC1", "DC2"):
        proc = subprocess.run([sys.executable, str(Path(__file__).resolve()), "--case", case], cwd=str(PROJECT))
        exit_codes[case] = proc.returncode
    for case in ("free1", "free2", "free3"):
        proc = subprocess.run([sys.executable, str(Path(__file__).resolve()), "--case", case], cwd=str(PROJECT))
        exit_codes[case] = proc.returncode
        summary = aggregate(exit_codes).get("free_selected") or {}
        if summary.get("passed"):
            break
    if (aggregate(exit_codes).get("free_selected") or {}).get("passed"):
        proc = subprocess.run([sys.executable, str(Path(__file__).resolve()), "--case", "compression"], cwd=str(PROJECT))
        exit_codes["compression"] = proc.returncode
    else:
        write_json(OUT / "prismatic_plate_compression/error.json", {"case": "prismatic_plate_compression", "ran": False, "reason": "free prismatic motion did not pass"})
    result = aggregate(exit_codes)
    print(json.dumps({"status": "completed", **result}, indent=2, default=str), flush=True)


if __name__ == "__main__":
    main()
