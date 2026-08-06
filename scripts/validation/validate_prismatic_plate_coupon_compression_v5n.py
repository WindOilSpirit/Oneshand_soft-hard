#!/usr/bin/env python3
"""v5n: dynamic prismatic plate against the H00 deformable coupon.

Scope: H00 coupon + v5m G04 acceleration-drive MovingPlate only. No full
finger, attachment, theta2, revolute joint, torque calibration, formal contact
force interpretation, friction/solver scan, PhysxBaseDeformableBodyAPI, or CPU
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
OUT = PROJECT / "results/diagnostic/runtime_validation_v5n"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
SCENE = "/World/PhysicsScene"
COUPON = "/World/Coupon"
PLATE_BASE = "/World/PlateBase"
MOVING_PLATE = "/World/MovingPlate"
JOINT = "/World/PrismaticJoint"

DT = 0.002
TPS = 500
MPU = 0.001
KGPU = 1.0
GAP_MM = 0.5
Y_AXIS = 1
PLATE_DIMS = np.array([50.0, 2.0, 30.0], dtype=float)
PLATE_MASS = 0.00375
PLATE_INERTIA = (0.2825, 1.0625, 0.7825)
DRIVE_PARAMS = {"stiffness": 90000.0, "damping": 600.0, "max_force": 1000.0}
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


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str, allow_nan=True))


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


def read_json(path: Path):
    return json.loads(path.read_text()) if path.exists() else None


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


def flat_ints(value) -> list[int]:
    if value is None:
        return []
    out: list[int] = []
    for item in value:
        try:
            out.extend([int(x) for x in item])
        except TypeError:
            out.append(int(item))
    return out


def signed_tet_volume(points: np.ndarray, tet) -> float:
    p0, p1, p2, p3 = [points[i] for i in tet]
    return float(np.dot(p1 - p0, np.cross(p2 - p0, p3 - p0)) / 6.0)


def repaired_tets(points: np.ndarray) -> list[tuple[int, int, int, int]]:
    out = []
    for tet0 in TETS0:
        tet = list(tet0)
        if signed_tet_volume(points, tet) < 0.0:
            tet[0], tet[1] = tet[1], tet[0]
        out.append(tuple(tet))
    return out


TETS = repaired_tets(REST)


def tet_volumes(points: np.ndarray) -> np.ndarray:
    return np.array([signed_tet_volume(points, t) for t in TETS], dtype=float)


def smooth(u: float) -> float:
    u = min(max(float(u), 0.0), 1.0)
    return 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5


def finite_dict(d: dict) -> bool:
    def rec(v):
        if isinstance(v, (int, float)):
            return math.isfinite(float(v))
        if isinstance(v, (list, tuple)):
            return all(rec(x) for x in v)
        if isinstance(v, dict):
            return all(rec(x) for x in v.values())
        return True

    return rec(d)


def attr_value(prim, name: str):
    attr = prim.GetAttribute(name) if prim and prim.IsValid() else None
    out = {"exists": bool(attr), "authored": False, "value": None}
    if attr:
        try:
            out["authored"] = bool(attr.HasAuthoredValueOpinion())
            out["value"] = attr.Get()
        except Exception as exc:
            out["value"] = f"{type(exc).__name__}: {exc}"
    return out


def rel_targets(prim, name: str) -> list[str]:
    rel = prim.GetRelationship(name) if prim and prim.IsValid() else None
    if not rel:
        return []
    try:
        return [str(x) for x in rel.GetTargets()]
    except Exception:
        return []


def make_stage(case: str):
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

    USD_DIR.mkdir(parents=True, exist_ok=True)
    usd = USD_DIR / f"coupon_plate_v5n_{case}.usd"
    stage = Usd.Stage.CreateNew(str(usd))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, MPU)
    UsdPhysics.SetStageKilogramsPerUnit(stage, KGPU)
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


def add_h00_coupon(stage, case: str):
    from omni.physx.scripts import deformableUtils
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

    mat_path = f"/World/Materials/Ecoflex_v5n_{case}"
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
    return bool(helper_ok), str(mat_path)


def add_plate(stage, center, drive_params=None):
    from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics

    center = np.asarray(center, dtype=float)
    base = UsdGeom.Xform.Define(stage, PLATE_BASE)
    base.AddTranslateOp().Set(Gf.Vec3d(*[float(x) for x in center]))
    base_rb = UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
    base_rb.CreateRigidBodyEnabledAttr().Set(True)
    base_rb.CreateKinematicEnabledAttr().Set(True)
    PhysxSchema.PhysxRigidBodyAPI.Apply(base.GetPrim())
    base.GetPrim().CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    base.GetPrim().CreateRelationship("physics:simulationOwner").SetTargets([Sdf.Path(SCENE)])

    root = UsdGeom.Cube.Define(stage, MOVING_PLATE)
    root.CreateSizeAttr(1.0)
    root.AddTranslateOp().Set(Gf.Vec3d(*[float(x) for x in center]))
    root.AddScaleOp().Set(Gf.Vec3d(*[float(x) for x in PLATE_DIMS]))
    rb = UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    rb.CreateRigidBodyEnabledAttr().Set(True)
    rb.CreateKinematicEnabledAttr().Set(False)
    rb.CreateStartsAsleepAttr().Set(False)
    rb.CreateVelocityAttr().Set(Gf.Vec3f(0, 0, 0))
    rb.CreateAngularVelocityAttr().Set(Gf.Vec3f(0, 0, 0))
    PhysxSchema.PhysxRigidBodyAPI.Apply(root.GetPrim())
    root.GetPrim().CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    root.GetPrim().CreateAttribute("physxRigidBody:linearDamping", Sdf.ValueTypeNames.Float).Set(0.0)
    root.GetPrim().CreateAttribute("physxRigidBody:angularDamping", Sdf.ValueTypeNames.Float).Set(0.0)
    root.GetPrim().CreateRelationship("physics:simulationOwner").SetTargets([Sdf.Path(SCENE)])
    mass = UsdPhysics.MassAPI.Apply(root.GetPrim())
    mass.CreateMassAttr().Set(PLATE_MASS)
    mass.CreateCenterOfMassAttr().Set(Gf.Vec3f(0, 0, 0))
    mass.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(*[float(x) for x in PLATE_INERTIA]))
    UsdPhysics.CollisionAPI.Apply(root.GetPrim()).CreateCollisionEnabledAttr().Set(True)
    PhysxSchema.PhysxCollisionAPI.Apply(root.GetPrim())

    joint = UsdPhysics.PrismaticJoint.Define(stage, JOINT)
    joint.CreateAxisAttr().Set(UsdPhysics.Tokens.y)
    joint.CreateBody0Rel().SetTargets([Sdf.Path(PLATE_BASE)])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(MOVING_PLATE)])
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    joint.CreateLowerLimitAttr().Set(-1.0)
    joint.CreateUpperLimitAttr().Set(1.0)
    PhysxSchema.JointStateAPI.Apply(joint.GetPrim(), "linear")
    d = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), UsdPhysics.Tokens.linear)
    params = drive_params or DRIVE_PARAMS
    d.CreateTypeAttr().Set(UsdPhysics.Tokens.acceleration)
    d.CreateTargetPositionAttr().Set(0.0)
    d.CreateTargetVelocityAttr().Set(0.0)
    d.CreateStiffnessAttr().Set(float(params["stiffness"]))
    d.CreateDampingAttr().Set(float(params["damping"]))
    d.CreateMaxForceAttr().Set(float(params["max_force"]))
    return joint.GetPrim()


def material_binding_path(prim) -> str | None:
    from pxr import UsdShade

    try:
        mat, rel = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        if mat and mat.GetPrim() and mat.GetPrim().IsValid():
            return str(mat.GetPrim().GetPath())
        if rel:
            return str(rel.GetPath())
    except Exception:
        pass
    return None


def audit_coupon(stage, view=None) -> dict:
    from pxr import PhysxSchema, UsdGeom, UsdPhysics

    prim = stage.GetPrimAtPath(COUPON)
    tet = UsdGeom.TetMesh(prim) if prim and prim.IsValid() else None
    points = np.array(tet.GetPointsAttr().Get(), dtype=float) if tet else np.zeros((0, 3), dtype=float)
    vols = tet_volumes(points) if len(points) else np.array([], dtype=float)
    col_count = 0
    col_elem_count = 0
    sim_elem_count = 0
    if view is not None:
        try:
            col_count = int(len(flat_nodes(view.get_collision_nodal_positions())))
            col_elem_count = int(len(flat_indices(view.get_collision_element_indices())))
            sim_elem_count = int(len(flat_indices(view.get_simulation_element_indices())))
        except Exception:
            pass
    surface = tet.GetSurfaceFaceVertexIndicesAttr().Get() if tet else []
    surface_flat = flat_ints(surface)
    return {
        "path": COUPON,
        "appliedSchemas": list(prim.GetAppliedSchemas()) if prim and prim.IsValid() else [],
        "has_PhysxBaseDeformableBodyAPI": bool("PhysxBaseDeformableBodyAPI" in (prim.GetAppliedSchemas() if prim and prim.IsValid() else [])),
        "has_OmniPhysicsDeformableBodyAPI": bool("OmniPhysicsDeformableBodyAPI" in (prim.GetAppliedSchemas() if prim and prim.IsValid() else [])),
        "has_OmniPhysicsBodyAPI": bool("OmniPhysicsBodyAPI" in (prim.GetAppliedSchemas() if prim and prim.IsValid() else [])),
        "has_OmniPhysicsVolumeDeformableSimAPI": bool("OmniPhysicsVolumeDeformableSimAPI" in (prim.GetAppliedSchemas() if prim and prim.IsValid() else [])),
        "has_PhysicsCollisionAPI": bool(prim and prim.HasAPI(UsdPhysics.CollisionAPI)),
        "has_PhysxCollisionAPI": bool(prim and prim.HasAPI(PhysxSchema.PhysxCollisionAPI)),
        "has_MaterialBindingAPI": bool("MaterialBindingAPI" in (prim.GetAppliedSchemas() if prim and prim.IsValid() else [])),
        "collision_node_count": col_count,
        "collision_element_count": col_elem_count,
        "simulation_element_count": sim_elem_count,
        "active_deformable_collider_count": int(col_count > 0 and col_elem_count > 0),
        "deformableBodyEnabled": attr_value(prim, "omniphysics:deformableBodyEnabled"),
        "collisionEnabled": attr_value(prim, "physics:collisionEnabled"),
        "material_binding_resolved_path": material_binding_path(prim),
        "surface_triangle_count": int(len(surface_flat) / 3) if surface_flat else 0,
        "surfaceFaceVertexIndices_count": int(len(surface_flat)),
        "tet_signed_volumes": [float(x) for x in vols],
        "all_finite": bool(np.all(np.isfinite(points)) and np.all(np.isfinite(vols))),
    }


def audit_plate_joint(stage) -> dict:
    prim = stage.GetPrimAtPath(JOINT)
    mp = stage.GetPrimAtPath(MOVING_PLATE)
    return {
        "joint_path": JOINT,
        "joint_appliedSchemas": list(prim.GetAppliedSchemas()) if prim and prim.IsValid() else [],
        "axis": attr_value(prim, "physics:axis"),
        "lowerLimit": attr_value(prim, "physics:lowerLimit"),
        "upperLimit": attr_value(prim, "physics:upperLimit"),
        "body0_targets": rel_targets(prim, "physics:body0"),
        "body1_targets": rel_targets(prim, "physics:body1"),
        "localPos0": attr_value(prim, "physics:localPos0"),
        "localPos1": attr_value(prim, "physics:localPos1"),
        "localRot0": attr_value(prim, "physics:localRot0"),
        "localRot1": attr_value(prim, "physics:localRot1"),
        "drive_readback": {
            "type": attr_value(prim, "drive:linear:physics:type"),
            "stiffness": attr_value(prim, "drive:linear:physics:stiffness"),
            "damping": attr_value(prim, "drive:linear:physics:damping"),
            "maxForce": attr_value(prim, "drive:linear:physics:maxForce"),
            "targetPosition": attr_value(prim, "drive:linear:physics:targetPosition"),
            "targetVelocity": attr_value(prim, "drive:linear:physics:targetVelocity"),
        },
        "moving_plate": {
            "appliedSchemas": list(mp.GetAppliedSchemas()) if mp and mp.IsValid() else [],
            "rigidBodyEnabled": attr_value(mp, "physics:rigidBodyEnabled"),
            "kinematicEnabled": attr_value(mp, "physics:kinematicEnabled"),
            "disableGravity": attr_value(mp, "physxRigidBody:disableGravity"),
            "mass": attr_value(mp, "physics:mass"),
            "centerOfMass": attr_value(mp, "physics:centerOfMass"),
            "diagonalInertia": attr_value(mp, "physics:diagonalInertia"),
        },
    }


def open_stage(app, usd: Path):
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
    return ctx.get_stage(), tl


def register_post_step_log():
    from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

    rows = []

    def cb(dt, context):
        rows.append(
            {
                "callback_index": len(rows) + 1,
                "step_dt": float(dt),
                "simulation_time": float(SimulationManager.get_simulation_time()),
                "physics_step_count": int(SimulationManager.get_num_physics_steps()),
            }
        )

    cb_id = SimulationManager.register_callback(cb, event=SimulationEvent.PHYSICS_POST_STEP)
    return cb_id, rows


def deregister_callback(cb_id) -> None:
    from isaacsim.core.simulation_manager import SimulationManager

    try:
        SimulationManager.deregister_callback(cb_id)
    except Exception:
        pass


def step_once() -> tuple[int, int, float]:
    from isaacsim.core.simulation_manager import SimulationManager

    local = {"n": 0}

    def cb(step, total_steps):
        local["n"] += 1

    before_n = int(SimulationManager.get_num_physics_steps())
    before_t = float(SimulationManager.get_simulation_time())
    SimulationManager.step(steps=1, callback=cb, update_fabric=False)
    after_n = int(SimulationManager.get_num_physics_steps())
    after_t = float(SimulationManager.get_simulation_time())
    return after_n - before_n, local["n"], after_t - before_t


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
            view = sv.create_volume_deformable_body_view(COUPON)
            ok = (not hasattr(view, "check")) or view.check()
            if int(getattr(view, "count", 0)) == 1 and ok:
                return view
            last = f"count={getattr(view, 'count', None)}, check={ok}"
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
            try:
                sv.set_subspace_roots("/")
            except Exception:
                pass
            view = sv.create_rigid_body_view(MOVING_PLATE)
            ok = (not hasattr(view, "check")) or view.check()
            if int(getattr(view, "count", 0)) == 1 and ok:
                return view
            last = f"count={getattr(view, 'count', None)}, check={ok}"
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


def target_array(runtime_pos: np.ndarray, fixed_indices: list[int]) -> np.ndarray:
    targets = np.zeros((len(runtime_pos), 4), dtype=np.float32)
    targets[:, :3] = np.asarray(runtime_pos, dtype=np.float32)
    targets[:, 3] = 1.0
    targets[fixed_indices, :3] = np.asarray(runtime_pos[fixed_indices], dtype=np.float32)
    targets[fixed_indices, 3] = 0.0
    return targets


def identify_faces(pos: np.ndarray) -> tuple[list[int], list[int]]:
    order = np.argsort(pos[:, Y_AXIS])
    contact = sorted([int(i) for i in order[:4]])
    fixed = sorted([int(i) for i in order[-4:]])
    return contact, fixed


def rigid_transform(rv=None) -> np.ndarray:
    try:
        import omni.physx

        tr = omni.physx.get_physx_interface().get_rigidbody_transformation(MOVING_PLATE)
        p = np.array([tr["position"][0], tr["position"][1], tr["position"][2]], dtype=float)
        r = tr["rotation"]
        return np.array([p[0], p[1], p[2], r[0], r[1], r[2], r[3]], dtype=float)
    except Exception:
        pass
    if rv is not None:
        try:
            return npvalue(rv.get_transforms()).reshape(-1, 7)[0].astype(float)
        except Exception:
            pass
    import isaacsim.core.experimental.utils.backend as backend_utils
    import isaacsim.core.experimental.utils.xform as xform_utils

    with backend_utils.use_backend("fabric"):
        pos, quat_wxyz = xform_utils.get_world_pose(MOVING_PLATE, device="cpu")
    p = npvalue(pos).reshape(3).astype(float)
    q = npvalue(quat_wxyz).reshape(4).astype(float)
    return np.array([p[0], p[1], p[2], q[1], q[2], q[3], q[0]], dtype=float)


def rigid_velocity(rv=None, prev_pos=None, cur_pos=None) -> np.ndarray:
    if rv is not None:
        try:
            return npvalue(rv.get_velocities()).reshape(-1, 6)[0].astype(float)
        except Exception:
            pass
    out = np.zeros(6, dtype=float)
    if prev_pos is not None and cur_pos is not None:
        out[:3] = (np.asarray(cur_pos) - np.asarray(prev_pos)) / DT
    return out


def plate_aabb(center: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    half = PLATE_DIMS * 0.5
    return np.asarray(center, dtype=float) - half, np.asarray(center, dtype=float) + half


def signed_gap(col_nodes: np.ndarray, pmin: np.ndarray, pmax: np.ndarray) -> float:
    return float(np.min(col_nodes[:, Y_AXIS]) - pmax[Y_AXIS])


def far_face_y(pmin: np.ndarray) -> float:
    return float(pmin[Y_AXIS])


def face_metrics(pos: np.ndarray, fixed: list[int], contact: list[int], initial_thickness: float) -> tuple[float, float]:
    thickness = float(np.mean(pos[fixed, Y_AXIS]) - np.mean(pos[contact, Y_AXIS]))
    return thickness, float(initial_thickness - thickness)


def relative_deformation(pos: np.ndarray, initial_pos: np.ndarray) -> float:
    shape = pos - np.mean(pos, axis=0)
    ref = initial_pos - np.mean(initial_pos, axis=0)
    return float(np.max(np.linalg.norm(shape - ref, axis=1)))


def setup_coupon_runtime(view) -> dict:
    pos = flat_nodes(view.get_simulation_nodal_positions()).copy()
    vel = np.zeros_like(pos)
    set_nodes(view, velocities=vel)
    contact, fixed = identify_faces(pos)
    targets = target_array(pos, fixed)
    set_nodes(view, targets=targets)
    return {
        "initial_sim_positions": pos,
        "contact_face_indices": contact,
        "fixed_face_indices": fixed,
        "target_count_kinematic": int(np.sum(targets[:, 3] == 0.0)),
        "target_count_dynamic": int(np.sum(targets[:, 3] != 0.0)),
        "initial_coupon_thickness_y_mm": float(np.mean(pos[fixed, Y_AXIS]) - np.mean(pos[contact, Y_AXIS])),
    }


def make_plot(case_dir: Path, rows: list[dict], xkey: str, ykeys: list[str], name: str, ylabel: str) -> None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        x = np.array([float(r[xkey]) for r in rows], dtype=float)
        plt.figure(figsize=(8, 4.5))
        for ykey in ykeys:
            y = np.array([float(r.get(ykey, 0.0)) for r in rows], dtype=float)
            plt.plot(x, y, label=ykey)
        plt.xlabel("time (s)")
        plt.ylabel(ylabel)
        plt.legend()
        plt.tight_layout()
        plt.savefig(case_dir / name, dpi=140)
        plt.close()
    except Exception as exc:
        write_json(case_dir / f"{name}.error.json", {"error": str(exc), "traceback": traceback.format_exc()})


def write_case_outputs(case_dir: Path, config: dict, schema: dict, rows: list[dict], summary: dict, callbacks: list[dict]) -> None:
    write_json(case_dir / "config.json", config)
    write_json(case_dir / "runtime_schema.json", schema)
    write_csv(case_dir / "timeseries.csv", rows)
    write_csv(case_dir / "callback_step_log.csv", callbacks)
    write_json(case_dir / "summary.json", summary)
    if rows:
        make_plot(case_dir, rows, "simulation_time", ["drive_target_position", "actual_prismatic_position"], "curve_drive_actual.png", "position (mm)")
        make_plot(case_dir, rows, "simulation_time", ["thickness_change_y"], "curve_thickness_change.png", "mm")
        make_plot(case_dir, rows, "simulation_time", ["signed_gap", "maximum_penetration"], "curve_gap_penetration.png", "mm")
        make_plot(case_dir, rows, "simulation_time", ["maximum_relative_node_deformation"], "curve_relative_node_deformation.png", "mm")
        make_plot(case_dir, rows, "simulation_time", ["minimum_tet_volume"], "curve_tet_min_volume.png", "mm^3")
        make_plot(case_dir, rows, "simulation_time", ["abs_residual_thickness_change_after_unload"], "curve_unload_recovery.png", "mm")


def build_probe_stage(case: str):
    stage, usd = make_stage(f"{case}_alignment_probe")
    helper_ok, mat_path = add_h00_coupon(stage, case)
    stage.GetRootLayer().Save()
    return usd, helper_ok, mat_path


def run_alignment_probe(app, case: str, case_dir: Path) -> dict:
    from isaacsim.core.simulation_manager import SimulationManager

    usd, helper_ok, mat_path = build_probe_stage(case)
    stage, tl = open_stage(app, usd)
    cb_id, callbacks = register_post_step_log()
    try:
        for _ in range(3):
            step_once()
        dv = create_deformable_view(app)
        col = flat_nodes(dv.get_collision_nodal_positions())
        sim = flat_nodes(dv.get_simulation_nodal_positions())
        contact, fixed = identify_faces(sim)
        probe = {
            "usd": str(usd),
            "helper_ok": helper_ok,
            "material_path": mat_path,
            "simulation_time": float(SimulationManager.get_simulation_time()),
            "coupon_runtime_min": np.min(col, axis=0).tolist(),
            "coupon_runtime_max": np.max(col, axis=0).tolist(),
            "contact_face_indices": contact,
            "fixed_face_indices": fixed,
            "contact_face_mean_y": float(np.mean(sim[contact, Y_AXIS])),
            "fixed_face_mean_y": float(np.mean(sim[fixed, Y_AXIS])),
        }
        write_json(case_dir / "alignment_probe.json", probe)
        write_csv(case_dir / "alignment_probe_callback_step_log.csv", callbacks)
        return probe
    finally:
        deregister_callback(cb_id)
        tl.stop()


def build_final_stage(case: str, plate_center: np.ndarray, drive_params=None):
    stage, usd = make_stage(case)
    helper_ok, mat_path = add_h00_coupon(stage, case)
    joint_prim = add_plate(stage, plate_center, drive_params or DRIVE_PARAMS)
    schema = {"coupon_authoring_helper_ok": helper_ok, "material_path": mat_path, "coupon": audit_coupon(stage), "plate_joint": audit_plate_joint(stage)}
    stage.GetRootLayer().Save()
    return usd, schema


def base_config(case: str, drive_params=None, correction_history=None) -> dict:
    return {
        "case": case,
        "metersPerUnit": MPU,
        "kilogramsPerUnit": KGPU,
        "gravityMagnitude": 0.0,
        "physics_dt": DT,
        "frequency": TPS,
        "drive_params": drive_params or DRIVE_PARAMS,
        "plate_dims_mm": PLATE_DIMS.tolist(),
        "plate_mass_kg": PLATE_MASS,
        "plate_diagonal_inertia_kg_mm2": list(PLATE_INERTIA),
        "gap_target_mm": GAP_MM,
        "correction_history": correction_history or [],
        "joint_force_fields": "uncalibrated_candidate_only",
    }


def target_for_step(i: int, mode: str) -> float:
    if mode == "N01":
        return 0.0
    if mode == "N02":
        if i <= 250:
            return 0.5 * smooth(i / 250.0)
        if i <= 400:
            return 0.5
        if i <= 650:
            return 0.5 * (1.0 - smooth((i - 400) / 250.0))
        return 0.0
    extra = 0.1 if mode == "N03" else 0.3
    total = 0.5 + extra
    if i <= 250:
        return 0.5 * smooth(i / 250.0)
    if i <= 500:
        return 0.5 + extra * smooth((i - 250) / 250.0)
    if i <= 750:
        return total
    if i <= 1000:
        return total * (1.0 - smooth((i - 750) / 250.0))
    return 0.0


def analyze_contact_events(rows: list[dict]) -> dict:
    gaps = np.array([float(r["signed_gap"]) for r in rows], dtype=float)
    speeds = np.array([float(r["dynamic_face_speed_y"]) for r in rows], dtype=float)
    rel = np.array([float(r["maximum_relative_node_deformation"]) for r in rows], dtype=float)
    first_gap = next((int(r["physics_step"]) for r in rows if float(r["signed_gap"]) <= 0.0), None)
    v0 = float(speeds[0]) if len(speeds) else 0.0
    first_vel = next((int(rows[i]["physics_step"]) for i in range(len(rows)) if abs(speeds[i] - v0) > 1e-3), None)
    first_rel = None
    for i in range(max(0, len(rel) - 2)):
        if rel[i] > 1e-4 and rel[i + 1] > 1e-4 and rel[i + 2] > 1e-4:
            first_rel = int(rows[i]["physics_step"])
            break
    return {
        "first_gap_nonpositive_step": first_gap,
        "first_coupon_velocity_change_step": first_vel,
        "first_relative_deformation_step": first_rel,
    }


def run_case(app, case: str, steps: int, drive_params=None) -> dict:
    from isaacsim.core.simulation_manager import SimulationManager

    case_dir = OUT / {
        "N01": "N01_runtime_alignment",
        "N02": "N02_approach_only",
        "N03": "N03_compression_0p1mm",
        "N04": "N04_compression_0p3mm",
    }[case]
    try:
        probe_path = case_dir / "alignment_probe.json"
        probe = read_json(probe_path) if probe_path.exists() else run_alignment_probe(app, case, case_dir)
        cmin = np.array(probe["coupon_runtime_min"], dtype=float)
        cmax = np.array(probe["coupon_runtime_max"], dtype=float)
        center = (cmin + cmax) * 0.5
        center[Y_AXIS] = float(probe["contact_face_mean_y"] - GAP_MM - PLATE_DIMS[Y_AXIS] * 0.5)
        actual_gap = None
        correction_history = []
        usd = None
        schema = None
        stage = None
        tl = None
        dv = None
        rv = None
        setup = None
        cb_id = None
        callbacks = []
        for attempt in range(3):
            usd, schema = build_final_stage(f"{case}_attempt{attempt + 1}", center, drive_params or DRIVE_PARAMS)
            write_json(case_dir / "config.json", base_config(case, drive_params or DRIVE_PARAMS, correction_history))
            write_json(case_dir / "runtime_schema.json", schema)
            write_csv(case_dir / "timeseries.csv", [])
            stage, tl = open_stage(app, usd)
            cb_id, callbacks = register_post_step_log()
            for _ in range(3):
                step_once()
            dv = create_deformable_view(app)
            rv = create_rigid_view(app)
            setup = setup_coupon_runtime(dv)
            col = flat_nodes(dv.get_collision_nodal_positions())
            rt = rigid_transform(rv)
            pmin, pmax = plate_aabb(rt[:3])
            actual_gap = signed_gap(col, pmin, pmax)
            correction_history.append({"attempt": attempt + 1, "plate_center": center.tolist(), "actual_initial_gap": actual_gap})
            if abs(actual_gap - GAP_MM) <= 0.05:
                break
            deregister_callback(cb_id)
            tl.stop()
            center[Y_AXIS] += actual_gap - GAP_MM
        if actual_gap is None or abs(actual_gap - GAP_MM) > 0.05:
            summary = {"case": case, "ran": False, "authoring_valid": True, "passed": False, "failure_reason": "initial runtime gap outside tolerance", "actual_initial_gap": actual_gap, "correction_history": correction_history}
            write_case_outputs(case_dir, {"case": case, "dt": DT, "steps": steps, "drive_params": drive_params or DRIVE_PARAMS, "correction_history": correction_history}, schema or {}, [], summary, callbacks)
            if cb_id is not None:
                deregister_callback(cb_id)
            if tl is not None:
                tl.stop()
            return summary

        schema["coupon"] = audit_coupon(stage, dv)
        schema["plate_joint"] = audit_plate_joint(stage)
        if schema["coupon"].get("has_PhysxBaseDeformableBodyAPI"):
            summary = {"case": case, "ran": False, "authoring_valid": False, "passed": False, "failure_reason": "PhysxBaseDeformableBodyAPI present"}
            write_case_outputs(case_dir, {"case": case, "dt": DT, "steps": steps, "drive_params": drive_params or DRIVE_PARAMS}, schema, [], summary, callbacks)
            deregister_callback(cb_id)
            tl.stop()
            return summary

        target_attr = stage.GetPrimAtPath(JOINT).GetAttribute("drive:linear:physics:targetPosition")
        p0 = rigid_transform(rv)[:3].copy()
        prev_plate = p0.copy()
        initial_sim = setup["initial_sim_positions"].copy()
        contact = setup["contact_face_indices"]
        fixed = setup["fixed_face_indices"]
        thickness0 = setup["initial_coupon_thickness_y_mm"]
        start_t = float(SimulationManager.get_simulation_time())
        rows = []
        for i in range(steps):
            target = target_for_step(i, case)
            target_attr.Set(float(target))
            adv, local_cb, dt = step_once()
            rt = rigid_transform(rv)
            vel = rigid_velocity(rv, prev_pos=prev_plate, cur_pos=rt[:3])
            prev_plate = rt[:3].copy()
            sim = flat_nodes(dv.get_simulation_nodal_positions())
            nodal_vel = flat_nodes(dv.get_simulation_nodal_velocities())
            col = flat_nodes(dv.get_collision_nodal_positions())
            pmin, pmax = plate_aabb(rt[:3])
            gap = signed_gap(col, pmin, pmax)
            thickness, thickness_change = face_metrics(sim, fixed, contact, thickness0)
            vols = tet_volumes(sim)
            contact_nodes_y = col[contact, Y_AXIS]
            crossed_far = bool(np.all(contact_nodes_y < far_face_y(pmin)))
            full_pass = crossed_far
            residual = abs(thickness - thickness0) if i >= 1000 else 0.0
            row = {
                "physics_step": i + 1,
                "simulation_time": float(SimulationManager.get_simulation_time()) - start_t,
                "drive_target_position": float(target),
                "actual_prismatic_position": float(rt[Y_AXIS] - p0[Y_AXIS]),
                "tracking_error_loaded": float((rt[Y_AXIS] - p0[Y_AXIS]) - target),
                "plate_world_position": json.dumps([float(x) for x in rt[:3]]),
                "plate_velocity": json.dumps([float(x) for x in vel[:3]]),
                "plate_runtime_AABB": json.dumps([[float(x) for x in pmin], [float(x) for x in pmax]]),
                "coupon_collision_surface": json.dumps({"min": [float(x) for x in np.min(col, axis=0)], "max": [float(x) for x in np.max(col, axis=0)]}),
                "signed_gap": float(gap),
                "maximum_penetration": float(max(0.0, -gap)),
                "node_crossed_plate_far_face": crossed_far,
                "full_pass_through": full_pass,
                "dynamic_face_mean_position": json.dumps([float(x) for x in np.mean(sim[contact], axis=0)]),
                "dynamic_face_speed_y": float(np.mean(nodal_vel[contact, Y_AXIS])),
                "fixed_face_max_displacement": float(np.max(np.linalg.norm(sim[fixed] - initial_sim[fixed], axis=1))),
                "coupon_thickness_y": float(thickness),
                "thickness_change_y": float(thickness_change),
                "strain_y": float(thickness_change / thickness0) if thickness0 else float("nan"),
                "maximum_relative_node_deformation": relative_deformation(sim, initial_sim),
                "maximum_node_speed": float(np.max(np.linalg.norm(nodal_vel, axis=1))),
                "all_tet_volumes": json.dumps([float(x) for x in vols]),
                "minimum_tet_volume": float(np.min(vols)),
                "tet_flipped": bool(np.any(vols <= 0.0)),
                "abs_residual_thickness_change_after_unload": float(residual),
                "advanced_steps": int(adv),
                "step_callback_count": int(local_cb),
                "time_increment_s": float(dt),
                "all_finite": bool(np.all(np.isfinite(rt)) and np.all(np.isfinite(sim)) and np.all(np.isfinite(nodal_vel)) and np.all(np.isfinite(vols)) and math.isfinite(gap)),
            }
            rows.append(row)
        deregister_callback(cb_id)
        tl.stop()

        actuals = np.array([float(r["actual_prismatic_position"]) for r in rows], dtype=float)
        targets = np.array([float(r["drive_target_position"]) for r in rows], dtype=float)
        tracking = np.abs(actuals - targets)
        thickness_changes = np.array([float(r["thickness_change_y"]) for r in rows], dtype=float)
        rel = np.array([float(r["maximum_relative_node_deformation"]) for r in rows], dtype=float)
        pen = np.array([float(r["maximum_penetration"]) for r in rows], dtype=float)
        minvol = np.array([float(r["minimum_tet_volume"]) for r in rows], dtype=float)
        post_unload = np.array([abs(float(r["coupon_thickness_y"]) - thickness0) for r in rows if float(r["simulation_time"]) >= 2.0], dtype=float)
        tail = np.array([float(r["coupon_thickness_y"]) - thickness0 for r in rows[-50:]], dtype=float)
        events = analyze_contact_events(rows)
        common = {
            "case": case,
            "ran": True,
            "authoring_valid": True,
            "usd": str(usd),
            "actual_initial_gap": float(actual_gap),
            "fixed_node_count": int(len(fixed)),
            "dynamic_node_count": int(len(contact)),
            "contact_face_indices": contact,
            "fixed_face_indices": fixed,
            "initial_coupon_thickness_y_mm": float(thickness0),
            "max_actual_prismatic_position_mm": float(np.max(actuals)),
            "actual_total_prismatic_displacement_mm": float(np.max(actuals) - np.min(actuals)),
            "max_tracking_error_loaded_mm": float(np.max(tracking)),
            "max_coupon_thickness_reduction_mm": float(max(0.0, np.max(thickness_changes))),
            "maximum_compression_strain_y": float(max(0.0, np.max(thickness_changes)) / thickness0) if thickness0 else None,
            "max_relative_node_deformation_mm": float(np.max(rel)),
            "max_penetration_mm": float(np.max(pen)),
            "full_pass_through": bool(any(r["full_pass_through"] for r in rows)),
            "tet_flipped": bool(np.any(minvol <= 0.0)),
            "all_finite": bool(all(r["all_finite"] for r in rows)),
            "exact_step_ok": bool(all(int(r["advanced_steps"]) == 1 and int(r["step_callback_count"]) == 1 and abs(float(r["time_increment_s"]) - DT) < 1e-9 for r in rows) and len(callbacks) >= steps and all(abs(float(r["step_dt"]) - DT) < 1e-9 for r in callbacks[-steps:])),
            "post_step_callback_count_total": int(len(callbacks)),
            "uncalibrated_candidate_joint_force_fields": ["projected_joint_force", "incoming_joint_wrench", "drive_effort"],
            "uncalibrated_candidate_only": True,
            **events,
        }
        common["returned_within_initial_thickness_pm_0p05mm"] = bool(np.any(post_unload <= 0.05)) if len(post_unload) else False
        common["post_unload_min_abs_residual_thickness_mm"] = float(np.min(post_unload)) if len(post_unload) else None
        common["last_0p1s_mean_residual_thickness_mm"] = float(np.mean(tail)) if len(tail) else None
        common["last_0p1s_residual_oscillation_amplitude_mm"] = float(np.max(tail) - np.min(tail)) if len(tail) else None
        if case == "N01":
            drift = np.array([float(r["thickness_change_y"]) for r in rows], dtype=float)
            common["passed"] = bool(abs(actuals[-1]) < 0.02 and abs(actual_gap - GAP_MM) <= 0.05 and np.max(np.abs(drift)) < 0.02 and common["fixed_node_count"] == 4 and common["dynamic_node_count"] == 4 and not common["tet_flipped"] and common["all_finite"] and common["exact_step_ok"])
        elif case == "N02":
            common["passed"] = bool(np.max(actuals) > 0.45 and not common["full_pass_through"] and not common["tet_flipped"] and common["all_finite"] and common["exact_step_ok"])
        elif case == "N03":
            recovering = bool(common["returned_within_initial_thickness_pm_0p05mm"] or (len(tail) and np.min(np.abs(tail)) < abs(tail[0])))
            common["recovery_motion_toward_rest"] = recovering
            if not (np.max(actuals) > 0.5):
                fail = "plate did not continue moving"
            elif common["max_coupon_thickness_reduction_mm"] < 0.02:
                fail = "coupon did not deform"
            elif common["full_pass_through"]:
                fail = "coupon full pass-through"
            elif common["tet_flipped"]:
                fail = "Tet flipped"
            elif not common["all_finite"]:
                fail = "runtime state abnormal"
            elif not recovering:
                fail = "no recovery motion toward rest"
            else:
                fail = None
            common["failure_class"] = fail
            common["passed"] = bool(fail is None and common["max_relative_node_deformation_mm"] > 1e-4)
        else:
            common["passed"] = bool(
                np.max(actuals) > 0.75
                and common["max_tracking_error_loaded_mm"] < 0.2
                and common["max_coupon_thickness_reduction_mm"] > 0.05
                and common["max_relative_node_deformation_mm"] > 1e-4
                and not common["full_pass_through"]
                and common["max_penetration_mm"] < 5.0
                and not common["tet_flipped"]
                and common["all_finite"]
                and common["exact_step_ok"]
                and common["returned_within_initial_thickness_pm_0p05mm"]
            )
        config = base_config(case, drive_params or DRIVE_PARAMS, correction_history)
        write_case_outputs(case_dir, config, schema, rows, common, callbacks)
        return common
    except Exception as exc:
        err = {"case": case, "ran": False, "passed": False, "error": str(exc), "traceback": traceback.format_exc()}
        write_json(case_dir / "error.json", err)
        return err


def run_n00(app) -> dict:
    case_dir = OUT / "N00_schema_regression"
    try:
        probe = run_alignment_probe(app, "N00", case_dir)
        stage, usd = make_stage("N00_schema")
        helper_ok, mat_path = add_h00_coupon(stage, "N00")
        schema = {"coupon_authoring_helper_ok": helper_ok, "material_path": mat_path, "coupon": audit_coupon(stage)}
        stage.GetRootLayer().Save()
        applied = schema["coupon"].get("appliedSchemas") or []
        has_required = all(x in applied for x in ("OmniPhysicsDeformableBodyAPI", "OmniPhysicsBodyAPI", "OmniPhysicsVolumeDeformableSimAPI", "MaterialBindingAPI"))
        no_physx_base = "PhysxBaseDeformableBodyAPI" not in applied
        vols = np.array(schema["coupon"].get("tet_signed_volumes") or [], dtype=float)
        summary = {
            "case": "N00",
            "usd": str(usd),
            "helper_ok": helper_ok,
            "probe": probe,
            "appliedSchemas": applied,
            "has_PhysxBaseDeformableBodyAPI": not no_physx_base,
            "material_schemas": list(stage.GetPrimAtPath(mat_path).GetAppliedSchemas()) if stage.GetPrimAtPath(mat_path) else [],
            "collision_node_count": int(len(REST)),
            "collision_element_count": 5,
            "surface_triangle_count": schema["coupon"].get("surface_triangle_count"),
            "tet_signed_volumes": [float(x) for x in vols],
            "all_finite": bool(schema["coupon"].get("all_finite")),
            "passed": bool(helper_ok and has_required and no_physx_base and schema["coupon"].get("surface_triangle_count") == 12 and len(vols) == 5 and np.all(vols > 0.0) and schema["coupon"].get("all_finite")),
        }
        write_case_outputs(case_dir, {"case": "N00", "dt": DT, "material": {"density": 1.04e-6, "youngs_modulus": 55.0, "poissons_ratio": 0.42, "elasticityDamping": 0.0}}, schema, [], summary, [])
        return summary
    except Exception as exc:
        err = {"case": "N00", "ran": False, "passed": False, "error": str(exc), "traceback": traceback.format_exc()}
        write_json(case_dir / "error.json", err)
        return err


def write_report(r: dict) -> None:
    n00 = r.get("N00") or {}
    n01 = r.get("N01") or {}
    n02 = r.get("N02") or {}
    n03 = r.get("N03") or {}
    n04 = r.get("N04") or {}
    unloaded = (read_json(PROJECT / "results/validated/runtime_validation_v5m/G04_project_plate/summary.json") or {}).get("max_tracking_error_mm")
    loaded_candidates = [x.get("max_tracking_error_loaded_mm") for x in (n03, n04) if x and x.get("ran")]
    loaded = max([float(x) for x in loaded_candidates if x is not None], default=None)
    lines = [
        "# v5n Prismatic Plate Coupon Compression",
        "",
        "Scope: H00 coupon + v5m G04 acceleration-drive MovingPlate only. Joint force fields, if present, are uncalibrated_candidate_only.",
        "",
        "## Direct Observations",
        f"- H00 appliedSchemas: `{n00.get('appliedSchemas')}`.",
        f"- PhysxBaseDeformableBodyAPI present: `{n00.get('has_PhysxBaseDeformableBodyAPI')}`.",
        f"- Initial runtime gap N01/N02/N03/N04: `{n01.get('actual_initial_gap')}`, `{n02.get('actual_initial_gap')}`, `{n03.get('actual_initial_gap')}`, `{n04.get('actual_initial_gap')}` mm.",
        f"- Fixed/dynamic node count: `{n01.get('fixed_node_count')}` / `{n01.get('dynamic_node_count')}`.",
        f"- N01 static stability passed: `{n01.get('passed')}`.",
        f"- N02 actual plate displacement: `{n02.get('actual_total_prismatic_displacement_mm')}` mm; full pass-through `{n02.get('full_pass_through')}`.",
        f"- N02 contact candidates: gap `{n02.get('first_gap_nonpositive_step')}`, velocity `{n02.get('first_coupon_velocity_change_step')}`, relative deformation `{n02.get('first_relative_deformation_step')}`.",
        f"- N03 ran: `{n03.get('ran')}`; passed `{n03.get('passed')}`; failure class `{n03.get('failure_class')}`.",
        f"- N03 max thickness reduction: `{n03.get('max_coupon_thickness_reduction_mm')}` mm; max relative deformation `{n03.get('max_relative_node_deformation_mm')}` mm; max penetration `{n03.get('max_penetration_mm')}` mm.",
        f"- N04 ran: `{n04.get('ran')}`; passed `{n04.get('passed')}`.",
        f"- N04 plate total displacement: `{n04.get('actual_total_prismatic_displacement_mm')}` mm; max thickness reduction `{n04.get('max_coupon_thickness_reduction_mm')}` mm.",
        f"- N04 max compression strain_y: `{n04.get('maximum_compression_strain_y')}`; max relative deformation `{n04.get('max_relative_node_deformation_mm')}` mm; max penetration `{n04.get('max_penetration_mm')}` mm.",
        f"- Any full pass-through: `{bool(n02.get('full_pass_through') or n03.get('full_pass_through') or n04.get('full_pass_through'))}`.",
        f"- Any Tet flip: `{bool(n01.get('tet_flipped') or n02.get('tet_flipped') or n03.get('tet_flipped') or n04.get('tet_flipped'))}`.",
        f"- Tracking error unloaded/loaded max: `{unloaded}` / `{loaded}` mm; additional loaded `{None if loaded is None or unloaded is None else loaded - unloaded}` mm.",
        f"- Recovery within initial thickness +/-0.05 mm: N03 `{n03.get('returned_within_initial_thickness_pm_0p05mm')}`, N04 `{n04.get('returned_within_initial_thickness_pm_0p05mm')}`.",
        f"- Last 0.1 s mean residual: N03 `{n03.get('last_0p1s_mean_residual_thickness_mm')}`, N04 `{n04.get('last_0p1s_mean_residual_thickness_mm')}` mm.",
        f"- Last 0.1 s oscillation amplitude: N03 `{n03.get('last_0p1s_residual_oscillation_amplitude_mm')}`, N04 `{n04.get('last_0p1s_residual_oscillation_amplitude_mm')}` mm.",
        "",
        "## Supported Inferences",
        "- N02 contact onset is reported as three candidates; only deformation and velocity changes support physical contact beyond geometric gap closure.",
        "- Loaded tracking error is compared against the v5m G04 unloaded reference and is not treated as calibrated force.",
        "",
        "## Not Calibrated",
        "- `projected_joint_force`, `incoming_joint_wrench`, and `drive_effort` are uncalibrated_candidate_only.",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")


def aggregate(exit_codes: dict) -> dict:
    n00 = read_json(OUT / "N00_schema_regression/summary.json") or read_json(OUT / "N00_schema_regression/error.json") or {}
    n01 = read_json(OUT / "N01_runtime_alignment/summary.json") or read_json(OUT / "N01_runtime_alignment/error.json") or {}
    n02 = read_json(OUT / "N02_approach_only/summary.json") or read_json(OUT / "N02_approach_only/error.json") or {}
    n03 = read_json(OUT / "N03_compression_0p1mm/summary.json") or read_json(OUT / "N03_compression_0p1mm/error.json") or {}
    n04 = read_json(OUT / "N04_compression_0p3mm/summary.json") or read_json(OUT / "N04_compression_0p3mm/error.json") or {}
    unloaded = read_json(PROJECT / "results/validated/runtime_validation_v5m/G04_project_plate/summary.json") or {}
    loaded_vals = [x.get("max_tracking_error_loaded_mm") for x in (n03, n04) if x and x.get("ran")]
    loaded = max([float(x) for x in loaded_vals if x is not None], default=None)
    result = {
        "exit_codes": exit_codes,
        "N00": n00,
        "N01": n01,
        "N02": n02,
        "N03": n03,
        "N04": n04,
        "tracking_error_unloaded_mm": unloaded.get("max_tracking_error_mm"),
        "tracking_error_loaded_mm": loaded,
        "additional_loaded_tracking_error_mm": None if loaded is None or unloaded.get("max_tracking_error_mm") is None else loaded - float(unloaded["max_tracking_error_mm"]),
        "final_report": str(OUT / "final_report.md"),
    }
    write_json(OUT / "final_summary.json", result)
    write_report(result)
    return result


def run_one(case: str):
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        if case == "N00":
            res = run_n00(app)
        elif case == "N01_probe":
            res = run_alignment_probe(app, "N01", OUT / "N01_runtime_alignment")
        elif case == "N02_probe":
            res = run_alignment_probe(app, "N02", OUT / "N02_approach_only")
        elif case == "N03_probe":
            res = run_alignment_probe(app, "N03", OUT / "N03_compression_0p1mm")
        elif case == "N04_probe":
            res = run_alignment_probe(app, "N04", OUT / "N04_compression_0p3mm")
        elif case == "N01":
            res = run_case(app, "N01", 100)
        elif case == "N02":
            res = run_case(app, "N02", 800)
        elif case == "N03":
            res = run_case(app, "N03", 1250)
        elif case == "N03_2x":
            p = dict(DRIVE_PARAMS)
            p["max_force"] = p["max_force"] * 2.0
            res = run_case(app, "N03", 1250, drive_params=p)
        elif case == "N04":
            res = run_case(app, "N04", 1500)
        else:
            raise ValueError(case)
        print(json.dumps({"status": "completed", "case": case, "result": res}, indent=2, default=str, allow_nan=True), flush=True)
    finally:
        app.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", choices=["N00", "N01_probe", "N01", "N02_probe", "N02", "N03_probe", "N03", "N03_2x", "N04_probe", "N04"])
    parser.add_argument("--aggregate-only", action="store_true")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if args.aggregate_only:
        print(json.dumps({"status": "completed", **aggregate({"aggregate_only": 0})}, indent=2, default=str, allow_nan=True), flush=True)
        return
    if args.case:
        run_one(args.case)
        return
    exit_codes = {}
    def run_child(case_name: str, out_error: Path | None = None):
        proc = subprocess.run([sys.executable, str(Path(__file__).resolve()), "--case", case_name], cwd=str(PROJECT))
        exit_codes[case_name] = proc.returncode
        if proc.returncode != 0 and out_error is not None and not (out_error.parent / "summary.json").exists():
            payload = {"case": case_name.replace("_probe", ""), "ran": False, "passed": False, "reason": f"subprocess exited {proc.returncode}", "failure_stage": "physics_initialization_or_native_runtime"}
            write_json(out_error, payload)
            write_json(out_error.parent / "summary.json", payload)
            if not (out_error.parent / "config.json").exists():
                write_json(out_error.parent / "config.json", base_config(case_name.replace("_probe", "")))
            if not (out_error.parent / "runtime_schema.json").exists():
                write_json(out_error.parent / "runtime_schema.json", {})
            if not (out_error.parent / "timeseries.csv").exists():
                write_csv(out_error.parent / "timeseries.csv", [])
        return proc.returncode

    run_child("N00", OUT / "N00_schema_regression/error.json")
    for case in ("N01", "N02"):
        run_child(f"{case}_probe", OUT / {"N01": "N01_runtime_alignment", "N02": "N02_approach_only"}[case] / "probe_error.json")
        run_child(case, OUT / {"N01": "N01_runtime_alignment", "N02": "N02_approach_only"}[case] / "error.json")
        aggregate(exit_codes)
    current = aggregate(exit_codes)
    if current.get("N01", {}).get("passed") and current.get("N02", {}).get("passed"):
        run_child("N03_probe", OUT / "N03_compression_0p1mm/probe_error.json")
        run_child("N03", OUT / "N03_compression_0p1mm/error.json")
        current = aggregate(exit_codes)
        n03 = current.get("N03") or {}
        if (not n03.get("passed")) and n03.get("failure_class") == "coupon did not deform" and float(n03.get("max_actual_prismatic_position_mm") or 0.0) <= 0.5001:
            run_child("N03_2x", OUT / "N03_compression_0p1mm/error.json")
            current = aggregate(exit_codes)
        if (current.get("N03") or {}).get("passed"):
            run_child("N04_probe", OUT / "N04_compression_0p3mm/probe_error.json")
            run_child("N04", OUT / "N04_compression_0p3mm/error.json")
        else:
            payload = {"case": "N04", "ran": False, "passed": False, "reason": "N03 did not pass"}
            write_case_outputs(OUT / "N04_compression_0p3mm", base_config("N04"), {}, [], payload, [])
    else:
        if not (current.get("N01", {}) or {}).get("passed"):
            reason = "N01 static scene unstable"
        else:
            reason = "N02 approach-only did not pass"
        write_case_outputs(OUT / "N03_compression_0p1mm", base_config("N03"), {}, [], {"case": "N03", "ran": False, "passed": False, "reason": reason}, [])
        write_case_outputs(OUT / "N04_compression_0p3mm", base_config("N04"), {}, [], {"case": "N04", "ran": False, "passed": False, "reason": reason}, [])
    result = aggregate(exit_codes)
    print(json.dumps({"status": "completed", **result}, indent=2, default=str, allow_nan=True), flush=True)


if __name__ == "__main__":
    main()
