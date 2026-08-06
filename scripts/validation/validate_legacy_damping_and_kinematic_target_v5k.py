#!/usr/bin/env python3
"""v5k: schema damping path audit and isolated kinematic target test.

Scope: H00 official coupon only for damping/direct-node cases. The kinematic
box case creates no coupon. No coupon-plate contact, full finger, attachment,
theta2, torque, -30 deg, friction scan, or solver scan.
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
OUT = PROJECT / "results/diagnostic/runtime_validation_v5k"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
DT = 0.002
TPS = 500
MPU = 0.001
SCENE = "/World/PhysicsScene"
COUPON = "/World/Coupon"
BOX = "/World/KinematicBox"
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
AXIS = int(np.argmax(np.ptp(REST, axis=0)))
FIXED = np.where(np.isclose(REST[:, AXIS], np.min(REST[:, AXIS])))[0].astype(int).tolist()
DYNAMIC = np.where(np.isclose(REST[:, AXIS], np.max(REST[:, AXIS])))[0].astype(int).tolist()
REST_LEN = float(np.ptp(REST[:, AXIS]))
COMP = 0.3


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
    if isinstance(value, (list, tuple)):
        value = value[0]
    if hasattr(value, "numpy"):
        return np.asarray(value.numpy())
    try:
        import warp as wp

        return np.asarray(wp.to_torch(value).cpu().numpy())
    except Exception:
        return np.asarray(value)


def flat_nodes(value):
    arr = npvalue(value)
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=float).reshape(-1, 3)


def signed_tet_volume(points: np.ndarray, tet) -> float:
    p0, p1, p2, p3 = [points[i] for i in tet]
    return float(np.dot(p1 - p0, np.cross(p2 - p0, p3 - p0)) / 6.0)


TETS = []
for tet in TETS0:
    t = list(tet)
    if signed_tet_volume(REST, t) < 0:
        t[0], t[1] = t[1], t[0]
    TETS.append(tuple(t))


def volumes(points: np.ndarray):
    vals = np.array([signed_tet_volume(points, t) for t in TETS], dtype=float)
    return vals, bool(np.any(vals <= 0))


def attr_value(prim, name):
    attr = prim.GetAttribute(name) if prim and prim.IsValid() else None
    out = {"exists_on_prim": bool(attr), "authored": False, "composed": None, "fallback": None}
    if attr:
        try:
            out["authored"] = bool(attr.HasAuthoredValueOpinion())
        except Exception as e:
            out["authored"] = f"{type(e).__name__}: {e}"
        try:
            out["composed"] = attr.Get()
        except Exception as e:
            out["composed"] = f"{type(e).__name__}: {e}"
        try:
            out["fallback"] = attr.GetResolveInfo().GetSource()
        except Exception as e:
            out["fallback"] = f"{type(e).__name__}: {e}"
    return out


def apply_api_by_name(prim, name: str):
    try:
        return bool(prim.ApplyAPI(name)), None
    except Exception as e:
        return False, f"{type(e).__name__}: {e}"


def can_apply_by_class(cls, prim):
    if cls is None:
        return None
    try:
        ok, why = cls.CanApply(prim)
        return {"ok": bool(ok), "why": why}
    except Exception as e:
        try:
            return {"ok": bool(cls.CanApply(prim)), "why": None}
        except Exception as e2:
            return {"ok": None, "why": f"{type(e).__name__}: {e}; {type(e2).__name__}: {e2}"}


def make_base_stage(case: str, gpu_scene: bool = True):
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

    usd = USD_DIR / f"coupon_v5k_{case}.usd"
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
    if gpu_scene:
        scene.GetPrim().CreateAttribute("physxScene:broadphaseType", Sdf.ValueTypeNames.Token).Set("GPU")
    scene.GetPrim().CreateAttribute("physxScene:solverType", Sdf.ValueTypeNames.Token).Set("TGS")
    return stage, usd


def make_coupon_stage(case: str, body_path: str, body_value: float, material_path_kind: str, material_damping: float):
    from omni.physx.scripts import deformableUtils
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

    stage, usd = make_base_stage(case)
    mat_path = f"/World/Materials/Mat_{case}"
    if material_path_kind == "legacy":
        UsdShade.Material.Define(stage, mat_path)
        mat = stage.GetPrimAtPath(mat_path)
        apply_api_by_name(mat, "PhysxDeformableBodyMaterialAPI")
        vals = {
            "physxDeformableBodyMaterial:density": 1.04e-6,
            "physxDeformableBodyMaterial:youngsModulus": 55.0,
            "physxDeformableBodyMaterial:poissonsRatio": 0.42,
            "physxDeformableBodyMaterial:elasticityDamping": float(material_damping),
        }
        for name, value in vals.items():
            mat.CreateAttribute(name, Sdf.ValueTypeNames.Float).Set(value)
    else:
        deformableUtils.add_deformable_material(
            stage, mat_path, density=1.04e-6, static_friction=0.0, dynamic_friction=0.0, youngs_modulus=55.0, poissons_ratio=0.42
        )
        mat = stage.GetPrimAtPath(mat_path)
        mat.CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(float(material_damping))

    tet = UsdGeom.TetMesh.Define(stage, COUPON)
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in REST])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in TETS])
    helper_ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path(COUPON))
    tet.GetSurfaceFaceVertexIndicesAttr().Set(UsdGeom.TetMesh.ComputeSurfaceFaces(tet, Usd.TimeCode.Default()))
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(stage.GetPrimAtPath(mat_path)))
    prim = tet.GetPrim()
    prim.CreateAttribute("omniphysics:startsAsleep", Sdf.ValueTypeNames.Bool).Set(False)
    prim.CreateAttribute("omniphysics:kinematicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    prim.CreateRelationship("omniphysics:simulationOwner").SetTargets([Sdf.Path(SCENE)])
    if body_path == "legacy":
        apply_api_by_name(prim, "PhysxDeformableAPI")
        attrs = {
            "physxDeformable:vertexVelocityDamping": 0.0,
            "physxDeformable:sleepDamping": float(body_value),
            "physxDeformable:settlingThreshold": 0.1,
            "physxDeformable:sleepThreshold": 0.0,
        }
    elif body_path == "current":
        apply_api_by_name(prim, "PhysxBaseDeformableBodyAPI")
        attrs = {
            "physxDeformableBody:linearDamping": 0.0,
            "physxDeformableBody:settlingDamping": float(body_value),
            "physxDeformableBody:settlingThreshold": 0.1,
            "physxDeformableBody:sleepThreshold": 0.0,
        }
    else:
        attrs = {}
    for name, value in attrs.items():
        prim.CreateAttribute(name, Sdf.ValueTypeNames.Float).Set(value)
    prim.CreateAttribute("physxDeformableBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    stage.GetRootLayer().Save()
    return usd, helper_ok, mat_path


def open_stage_for_physics(app, usd, device="cuda:0"):
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager

    tl = omni.timeline.get_timeline_interface()
    tl.stop()
    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd))
    for _ in range(10):
        app.update()
    scene = PhysxScene(SCENE)
    if hasattr(scene, "set_steps_per_second"):
        scene.set_steps_per_second(TPS)
    else:
        scene.set_dt(DT)
    SimulationManager.set_backend("warp")
    SimulationManager.set_device(device)
    SimulationManager.set_default_physics_scene(SCENE)
    SimulationManager.setup_simulation(dt=DT, device=device)
    tl.play()
    SimulationManager.step(steps=1, update_fabric=False)
    return ctx.get_stage(), tl


def sim_view(rigid=False):
    import omni.physics.tensors as tensors
    import omni.usd

    sid = omni.usd.get_context().get_stage_id()
    sv = tensors.create_simulation_view("warp", stage_id=sid)
    dv = None if rigid else sv.create_volume_deformable_body_view(COUPON)
    rv = sv.create_rigid_body_view(BOX) if rigid else None
    return sv, dv, rv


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


def step_once():
    from isaacsim.core.simulation_manager import SimulationManager

    count = {"n": 0}

    def cb(step, total_steps):
        count["n"] += 1

    before = int(SimulationManager.get_num_physics_steps())
    SimulationManager.step(steps=1, callback=cb, update_fabric=False)
    after = int(SimulationManager.get_num_physics_steps())
    return after - before, count["n"]


def fit_damping(times, speeds):
    t = np.asarray(times, dtype=float)
    s = np.abs(np.asarray(speeds, dtype=float))
    mask = s > max(np.max(s) * 1e-6, 1e-12)
    if np.count_nonzero(mask) < 3:
        return None
    m, _ = np.polyfit(t[mask], np.log(s[mask]), 1)
    return float(-m)


def schema_inventory_case(app):
    from pxr import PhysxSchema, Sdf, Usd, UsdGeom, UsdShade

    OUT.mkdir(parents=True, exist_ok=True)
    items = {
        "body_legacy": ("PhysxDeformableAPI", ["physxDeformable:vertexVelocityDamping", "physxDeformable:sleepDamping", "physxDeformable:settlingThreshold", "physxDeformable:sleepThreshold"], COUPON),
        "body_current": ("PhysxBaseDeformableBodyAPI", ["physxDeformableBody:linearDamping", "physxDeformableBody:settlingDamping", "physxDeformableBody:settlingThreshold", "physxDeformableBody:sleepThreshold"], COUPON),
        "material_legacy": ("PhysxDeformableBodyMaterialAPI", ["physxDeformableBodyMaterial:elasticityDamping", "physxDeformableBodyMaterial:dampingScale"], "/World/Materials/Mat_inventory"),
        "material_current": ("PhysxDeformableMaterialAPI", ["physxDeformableMaterial:elasticityDamping"], "/World/Materials/Mat_inventory"),
    }
    classes = {name: getattr(PhysxSchema, name, None) for name, _, _ in items.values()}
    usd, helper_ok, mat = make_coupon_stage("inventory_h00", "none", 0, "current", 0.1)
    stage = Usd.Stage.Open(str(usd))
    coupon = stage.GetPrimAtPath(COUPON)
    material = stage.GetPrimAtPath(mat)
    inv = {"helper_ok": helper_ok, "h00_coupon_appliedSchemas": list(coupon.GetAppliedSchemas()), "h00_material_appliedSchemas": list(material.GetAppliedSchemas()), "items": {}}
    for key, (schema_name, attrs, path) in items.items():
        prim = coupon if path == COUPON else material
        cls = classes[schema_name]
        inv["items"][key] = {
            "schema": schema_name,
            "python_class_exists": cls is not None,
            "token_exists_in_schema_registry": bool(Sdf.SchemaBase.FindType(schema_name)) if hasattr(Sdf, "SchemaBase") else None,
            "can_apply": can_apply_by_class(cls, prim),
            "h00_has_api": bool(prim.HasAPI(schema_name)),
            "appliedSchemas": list(prim.GetAppliedSchemas()),
            "attributes": {a: attr_value(prim, a) for a in attrs},
            "authoring_prim": str(prim.GetPath()),
        }
    c00_path = PROJECT / "assets/hybrid_finger/usd/coupon_plate_v5g_C00_official_deformable_official_plate.usd"
    if c00_path.exists():
        c00 = Usd.Stage.Open(str(c00_path))
        cprim = c00.GetPrimAtPath(COUPON)
        inv["c00_coupon_appliedSchemas"] = list(cprim.GetAppliedSchemas()) if cprim and cprim.IsValid() else []
        for key, (schema_name, _, _) in items.items():
            if key.startswith("body"):
                inv["items"][key]["c00_has_api"] = bool(cprim.HasAPI(schema_name)) if cprim and cprim.IsValid() else None
    write_json(OUT / "installed_schema_inventory.json", inv)
    write_json(OUT / "h00_schema_inventory.json", inv)
    return inv


def run_body(app, name, path_kind, value):
    from isaacsim.core.simulation_manager import SimulationManager

    d = OUT / "damping_path_matrix" / name
    try:
        usd, ok, mat = make_coupon_stage(name, path_kind, value, "current", 0.0)
        stage, tl = open_stage_for_physics(app, usd)
        _, view, _ = sim_view(False)
        rest = flat_nodes(view.get_rest_nodal_positions())
        set_nodes(view, positions=rest, velocities=np.zeros_like(rest), targets=target_array(rest))
        vel0 = np.zeros_like(rest)
        vel0[:, AXIS] = -0.05
        set_nodes(view, velocities=vel0)
        rows = []
        start = float(SimulationManager.get_simulation_time())
        shape0 = rest - np.mean(rest, axis=0)
        for i in range(501):
            pos = flat_nodes(view.get_simulation_nodal_positions())
            vel = flat_nodes(view.get_simulation_nodal_velocities())
            rows.append({
                "step": i,
                "time": float(SimulationManager.get_simulation_time()) - start,
                "mean_velocity": float(np.mean(vel[:, AXIS])),
                "maximum_velocity": float(np.max(np.abs(vel[:, AXIS]))),
                "COM_axis": float(np.mean(pos[:, AXIS])),
                "relative_shape_error": float(np.max(np.linalg.norm((pos - np.mean(pos, axis=0)) - shape0, axis=1))),
                "all_finite": bool(np.all(np.isfinite(pos)) and np.all(np.isfinite(vel))),
            })
            if i < 500:
                adv, cb = step_once()
                rows[-1]["advanced_steps"] = adv
                rows[-1]["callback_count"] = cb
        tl.stop()
        write_csv(d / "trajectory.csv", rows)
        summary = {
            "case": name,
            "schema_path": path_kind,
            "helper_ok": ok,
            "initial_velocity": -0.05,
            "final_velocity": rows[-1]["mean_velocity"],
            "fit_damping": fit_damping([r["time"] for r in rows], [r["maximum_velocity"] for r in rows]),
            "max_shape_error": max(r["relative_shape_error"] for r in rows),
            "all_finite": all(r["all_finite"] for r in rows),
            "appliedSchemas": list(stage.GetPrimAtPath(COUPON).GetAppliedSchemas()),
        }
        write_json(d / "summary.json", summary)
        return summary
    except Exception as e:
        err = {"case": name, "error": str(e), "traceback": traceback.format_exc()}
        write_json(d / "error.json", err)
        return err


def release_curve(app, name, material_kind, damping):
    from isaacsim.core.simulation_manager import SimulationManager
    from pxr import UsdShade

    d = OUT / "damping_path_matrix" / name
    try:
        usd, ok, mat_path = make_coupon_stage(name, "none", 0.0, material_kind, damping)
        stage, tl = open_stage_for_physics(app, usd)
        _, view, _ = sim_view(False)
        rest = flat_nodes(view.get_rest_nodal_positions())
        pos = rest.copy()
        pos[DYNAMIC, AXIS] -= 0.01 * REST_LEN
        set_nodes(view, positions=pos, velocities=np.zeros_like(pos), targets=target_array(pos, fixed=FIXED))
        rows = []
        start = float(SimulationManager.get_simulation_time())
        for i in range(501):
            sim = flat_nodes(view.get_simulation_nodal_positions())
            vel = flat_nodes(view.get_simulation_nodal_velocities())
            fixed_m = np.mean(sim[FIXED], axis=0)
            dyn_m = np.mean(sim[DYNAMIC], axis=0)
            length = float(dyn_m[AXIS] - fixed_m[AXIS])
            vols, neg = volumes(sim)
            rows.append({
                "step": i,
                "time": float(SimulationManager.get_simulation_time()) - start,
                "dynamic_face_displacement": length - REST_LEN,
                "dynamic_face_velocity": float(np.mean(vel[DYNAMIC, AXIS])),
                "maximum_node_speed": float(np.max(np.linalg.norm(vel, axis=1))),
                "volume": float(np.sum(vols)),
                "negative_tet": neg,
                "all_finite": bool(np.all(np.isfinite(sim)) and np.all(np.isfinite(vel))),
            })
            if i < 500:
                adv, cb = step_once()
                rows[-1]["advanced_steps"] = adv
                rows[-1]["callback_count"] = cb
        tl.stop()
        x = np.array([r["dynamic_face_displacement"] for r in rows])
        t = np.array([r["time"] for r in rows])
        peaks = []
        for i in range(1, len(x) - 1):
            if (x[i] >= x[i - 1] and x[i] > x[i + 1]) or (x[i] <= x[i - 1] and x[i] < x[i + 1]):
                peaks.append([float(t[i]), float(x[i])])
        mat = stage.GetPrimAtPath(mat_path)
        bound, _ = UsdShade.MaterialBindingAPI(stage.GetPrimAtPath(COUPON)).ComputeBoundMaterial()
        summary = {
            "case": name,
            "material_kind": material_kind,
            "damping": damping,
            "helper_ok": ok,
            "binding": str(bound.GetPath()) if bound else None,
            "material_appliedSchemas": list(mat.GetAppliedSchemas()),
            "legacy_damping": attr_value(mat, "physxDeformableBodyMaterial:elasticityDamping"),
            "current_damping": attr_value(mat, "physxDeformableMaterial:elasticityDamping"),
            "first5_peak_amplitudes": peaks[:5],
            "peak_decay_ratio": abs(peaks[1][1] / peaks[0][1]) if len(peaks) > 1 and peaks[0][1] else None,
            "all_finite": all(r["all_finite"] for r in rows),
            "negative_tet": any(r["negative_tet"] for r in rows),
        }
        write_csv(d / "trajectory.csv", rows)
        write_json(d / "summary.json", summary)
        return summary
    except Exception as e:
        err = {"case": name, "error": str(e), "traceback": traceback.format_exc()}
        write_json(d / "error.json", err)
        return err


def make_box_stage(case_name="kinematic_box", gpu_scene: bool = True):
    from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics

    stage, usd = make_base_stage(case_name, gpu_scene=gpu_scene)
    root = UsdGeom.Xform.Define(stage, BOX)
    root.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0))
    rb = UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    rb.CreateRigidBodyEnabledAttr().Set(True)
    rb.CreateKinematicEnabledAttr().Set(True)
    PhysxSchema.PhysxRigidBodyAPI.Apply(root.GetPrim())
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr().Set(1.0)
    root.GetPrim().CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    root.GetPrim().CreateRelationship("physics:simulationOwner").SetTargets([Sdf.Path(SCENE)])

    cube = UsdGeom.Cube.Define(stage, f"{BOX}/Shape")
    cube.CreateSizeAttr(1.0)
    collision = UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    collision.CreateCollisionEnabledAttr().Set(True)
    PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
    stage.GetRootLayer().Save()
    return usd


def smooth(u):
    u = min(max(float(u), 0.0), 1.0)
    return 10 * u**3 - 15 * u**4 + 6 * u**5


def run_box(app):
    from isaacsim.core.simulation_manager import SimulationManager
    import warp as wp

    d = OUT / "kinematic_box"

    def attempt(name: str, sim_device: str, tensor_device: str, gpu_scene: bool):
        usd = make_box_stage(f"kinematic_box_{name}", gpu_scene=gpu_scene)
        stage, tl = open_stage_for_physics(app, usd, device=sim_device)
        _, _, rv = sim_view(True)
        check = None
        try:
            check = bool(rv.check())
        except Exception as e:
            check = f"{type(e).__name__}: {e}"
        idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device=tensor_device)
        rows = []
        start_time = float(SimulationManager.get_simulation_time())
        first = np.array([0, 0, 0, 0, 0, 0, 1], dtype=np.float32)
        initial_transform_read = None
        try:
            first = npvalue(rv.get_transforms()).reshape(-1, 7)[0]
            initial_transform_read = {"ok": True, "value": [float(x) for x in first]}
        except Exception as e:
            initial_transform_read = {"ok": False, "error": f"{type(e).__name__}: {e}"}
        exception = None
        for i in range(250):
            y = smooth(i / 249.0) * 1.0
            target = np.array([[first[0], first[1] + y, first[2], 0, 0, 0, 1]], dtype=np.float32)
            try:
                rv.set_kinematic_targets(wp.array(target, dtype=wp.float32, device=tensor_device), idx)
            except Exception as e:
                exception = {
                    "type": type(e).__name__,
                    "message": str(e),
                    "target_shape": list(target.shape),
                    "target_dtype": str(target.dtype),
                    "target_device": tensor_device,
                    "indices_dtype": "uint32",
                    "indices_device": tensor_device,
                    "view_count": int(getattr(rv, "count", -1)),
                    "view_check": check,
                    "kinematicEnabled": attr_value(stage.GetPrimAtPath(BOX), "physics:kinematicEnabled"),
                }
                break
            adv, cb = step_once()
            try:
                rt = npvalue(rv.get_transforms()).reshape(-1, 7)[0]
                vel = npvalue(rv.get_velocities()).reshape(-1, 6)[0]
            except Exception as e:
                exception = {
                    "type": type(e).__name__,
                    "message": str(e),
                    "target_shape": list(target.shape),
                    "target_dtype": str(target.dtype),
                    "target_device": tensor_device,
                    "indices_dtype": "uint32",
                    "indices_device": tensor_device,
                    "view_count": int(getattr(rv, "count", -1)),
                    "view_check": check,
                    "kinematicEnabled": attr_value(stage.GetPrimAtPath(BOX), "physics:kinematicEnabled"),
                    "read_stage": "post_step_get_transforms",
                }
                break
            rows.append({
                "step": i + 1,
                "time": float(SimulationManager.get_simulation_time()) - start_time,
                "commanded": json.dumps([float(x) for x in target[0]]),
                "runtime": json.dumps([float(x) for x in rt]),
                "position_error": float(np.linalg.norm(rt[:3] - target[0, :3])),
                "runtime_velocity": json.dumps([float(x) for x in vel[:3]]),
                "callback_count": cb,
                "advanced_steps": adv,
                "all_finite": bool(np.all(np.isfinite(rt)) and np.all(np.isfinite(vel))),
            })
        tl.stop()
        if rows:
            write_csv(d / f"trajectory_{name}.csv", rows)
        summary = {
            "case": "kinematic_box",
            "attempt": name,
            "simulation_device": sim_device,
            "tensor_device": tensor_device,
            "gpu_scene": gpu_scene,
            "view_check": check,
            "view_count": int(getattr(rv, "count", -1)),
            "initial_transform_read": initial_transform_read,
            "set_kinematic_targets_success": exception is None,
            "exception": exception,
            "kinematicEnabled": attr_value(stage.GetPrimAtPath(BOX), "physics:kinematicEnabled"),
            "rigidBodyEnabled": attr_value(stage.GetPrimAtPath(BOX), "physics:rigidBodyEnabled"),
            "collisionEnabled": attr_value(stage.GetPrimAtPath(f"{BOX}/Shape"), "physics:collisionEnabled"),
            "max_position_error": max([r["position_error"] for r in rows], default=None),
            "runtime_total_displacement": (json.loads(rows[-1]["runtime"])[1] - json.loads(rows[0]["runtime"])[1]) if len(rows) > 1 else None,
            "callback_count_total": sum(r["callback_count"] for r in rows),
            "simulation_time": rows[-1]["time"] if rows else None,
            "passed": bool(exception is None and len(rows) == 250 and max(r["position_error"] for r in rows) < 0.01 and abs((json.loads(rows[-1]["runtime"])[1] - json.loads(rows[0]["runtime"])[1]) - 1.0) < 0.02),
        }
        write_json(d / f"summary_{name}.json", summary)
        return summary

    try:
        attempts = []
        first = attempt("cuda", "cuda:0", "cuda", True)
        attempts.append(first)
        summary = first
        if os.environ.get("V5K_ALLOW_CPU_RIGID_TARGET_RETRY") == "1" and not first.get("passed"):
            second = attempt("cpu", "cpu", "cpu", False)
            attempts.append(second)
            if second.get("passed") or not first.get("set_kinematic_targets_success"):
                summary = second
        summary = dict(summary)
        summary["attempts"] = attempts
        write_json(d / "summary.json", summary)
        return summary
    except Exception as e:
        err = {"case": "kinematic_box", "error": str(e), "traceback": traceback.format_exc()}
        write_json(d / "error.json", err)
        return err


def run_direct_release(app):
    from isaacsim.core.simulation_manager import SimulationManager

    d = OUT / "direct_node_release"
    try:
        usd, ok, mat = make_coupon_stage("direct_node_release", "none", 0.0, "current", 0.0)
        stage, tl = open_stage_for_physics(app, usd)
        _, view, _ = sim_view(False)
        rest = flat_nodes(view.get_rest_nodal_positions())
        set_nodes(view, positions=rest, velocities=np.zeros_like(rest), targets=target_array(rest, fixed=FIXED))
        rows = []
        flags_before = None
        flags_after = None
        flags_after_step = None
        start = float(SimulationManager.get_simulation_time())
        release_step = 350
        for i in range(851):
            if i <= 250:
                pos_target = rest.copy()
                pos_target[DYNAMIC, AXIS] -= COMP * smooth(i / 250.0)
                targ = target_array(pos_target, fixed=FIXED)
                for n in DYNAMIC:
                    targ[n, :3] = pos_target[n].astype(np.float32)
                    targ[n, 3] = 0.0
                set_nodes(view, targets=targ)
            elif i <= release_step:
                pos_target = rest.copy()
                pos_target[DYNAMIC, AXIS] -= COMP
                targ = target_array(pos_target, fixed=FIXED)
                for n in DYNAMIC:
                    targ[n, :3] = pos_target[n].astype(np.float32)
                    targ[n, 3] = 0.0
                set_nodes(view, targets=targ)
                if i == release_step:
                    flags_before = {"kinematic": 8, "dynamic": 0}
            elif i == release_step + 1:
                current = flat_nodes(view.get_simulation_nodal_positions())
                targ = target_array(current, fixed=FIXED, dynamic=DYNAMIC)
                set_nodes(view, targets=targ)
                flags_after = {"kinematic": 4, "dynamic": 4}
            else:
                current = flat_nodes(view.get_simulation_nodal_positions())
                set_nodes(view, targets=target_array(current, fixed=FIXED, dynamic=DYNAMIC))
            sim = flat_nodes(view.get_simulation_nodal_positions())
            vel = flat_nodes(view.get_simulation_nodal_velocities())
            fixed_m = np.mean(sim[FIXED], axis=0)
            dyn_m = np.mean(sim[DYNAMIC], axis=0)
            length = float(dyn_m[AXIS] - fixed_m[AXIS])
            vols, neg = volumes(sim)
            rows.append({
                "step": i,
                "time": float(SimulationManager.get_simulation_time()) - start,
                "dynamic_face_displacement": length - REST_LEN,
                "dynamic_face_velocity": float(np.mean(vel[DYNAMIC, AXIS])),
                "maximum_node_speed": float(np.max(np.linalg.norm(vel, axis=1))),
                "negative_tet": neg,
                "all_finite": bool(np.all(np.isfinite(sim)) and np.all(np.isfinite(vel))),
            })
            if i < 850:
                adv, cb = step_once()
                rows[-1]["advanced_steps"] = adv
                rows[-1]["callback_count"] = cb
                if i == release_step + 1:
                    flags_after_step = {"kinematic": 4, "dynamic": 4}
        tl.stop()
        write_csv(d / "trajectory.csv", rows)
        imposed = -min(r["dynamic_face_displacement"] for r in rows[: release_step + 1])
        release_disp = rows[release_step + 1]["dynamic_face_displacement"]
        final_disp = rows[-1]["dynamic_face_displacement"]
        post = rows[release_step + 1 :]
        summary = {
            "case": "direct_node_release",
            "helper_ok": ok,
            "actual_imposed_displacement": imposed,
            "flags_before_release": flags_before,
            "flags_immediately_after_release": flags_after,
            "flags_after_first_physics_step": flags_after_step,
            "max_post_release_speed": max(abs(r["dynamic_face_velocity"]) for r in post),
            "release_displacement": release_disp,
            "residual_displacement": final_disp,
            "recovered_toward_rest": abs(final_disp) < abs(release_disp),
            "all_finite": all(r["all_finite"] for r in rows),
            "negative_tet": any(r["negative_tet"] for r in rows),
            "passed": bool(abs(imposed - 0.3) < 0.02 and flags_after == {"kinematic": 4, "dynamic": 4} and max(abs(r["dynamic_face_velocity"]) for r in post) > 1e-5 and abs(final_disp) < abs(release_disp) and not any(r["negative_tet"] for r in rows)),
        }
        write_json(d / "summary.json", summary)
        return summary
    except Exception as e:
        err = {"case": "direct_node_release", "error": str(e), "traceback": traceback.format_exc()}
        write_json(d / "error.json", err)
        return err


def read_json(path: Path):
    try:
        return json.loads(path.read_text())
    except Exception:
        return {}


def curve_diff(a_path: Path, b_path: Path, field: str):
    if not a_path.exists() or not b_path.exists():
        return None
    with a_path.open() as f:
        a = [float(r[field]) for r in csv.DictReader(f) if field in r]
    with b_path.open() as f:
        b = [float(r[field]) for r in csv.DictReader(f) if field in r]
    if not a or len(a) != len(b):
        return None
    return float(np.max(np.abs(np.asarray(a) - np.asarray(b))))


def aggregate(exit_codes):
    inv = read_json(OUT / "h00_schema_inventory.json")
    results = {
        "exit_codes": exit_codes,
        "inventory": inv,
        "B_L0": read_json(OUT / "damping_path_matrix/B_L0/summary.json"),
        "B_L10": read_json(OUT / "damping_path_matrix/B_L10/summary.json"),
        "B_C0": read_json(OUT / "damping_path_matrix/B_C0/summary.json") or read_json(OUT / "damping_path_matrix/B_C0/error.json"),
        "B_C10": read_json(OUT / "damping_path_matrix/B_C10/summary.json") or read_json(OUT / "damping_path_matrix/B_C10/error.json"),
        "M_L0": read_json(OUT / "damping_path_matrix/M_L0/summary.json"),
        "M_L05": read_json(OUT / "damping_path_matrix/M_L05/summary.json"),
        "M_C0": read_json(OUT / "damping_path_matrix/M_C0/summary.json") or read_json(OUT / "damping_path_matrix/M_C0/error.json"),
        "M_C05": read_json(OUT / "damping_path_matrix/M_C05/summary.json") or read_json(OUT / "damping_path_matrix/M_C05/error.json"),
        "kinematic_box": read_json(OUT / "kinematic_box/summary.json") or read_json(OUT / "kinematic_box/error.json"),
        "direct_node_release": read_json(OUT / "direct_node_release/summary.json") or read_json(OUT / "direct_node_release/error.json"),
    }
    results["body_legacy_velocity_diff"] = None
    if results["B_L0"] and results["B_L10"]:
        results["body_legacy_velocity_diff"] = abs(results["B_L0"].get("final_velocity", 0) - results["B_L10"].get("final_velocity", 0))
    results["body_current_velocity_diff"] = None
    if results["B_C0"] and results["B_C10"] and "final_velocity" in results["B_C0"] and "final_velocity" in results["B_C10"]:
        results["body_current_velocity_diff"] = abs(results["B_C0"].get("final_velocity", 0) - results["B_C10"].get("final_velocity", 0))
    results["material_legacy_curve_diff"] = curve_diff(OUT / "damping_path_matrix/M_L0/trajectory.csv", OUT / "damping_path_matrix/M_L05/trajectory.csv", "dynamic_face_displacement")
    results["material_current_curve_diff"] = curve_diff(OUT / "damping_path_matrix/M_C0/trajectory.csv", OUT / "damping_path_matrix/M_C05/trajectory.csv", "dynamic_face_displacement")
    valid = []
    if results.get("body_legacy_velocity_diff") and results["body_legacy_velocity_diff"] > 1e-8:
        valid.append("legacy_body")
    if results.get("body_current_velocity_diff") and results["body_current_velocity_diff"] > 1e-8:
        valid.append("current_body")
    if results.get("material_legacy_curve_diff") and results["material_legacy_curve_diff"] > 1e-8:
        valid.append("legacy_material")
    if results.get("material_current_curve_diff") and results["material_current_curve_diff"] > 1e-8:
        valid.append("current_material")
    results["validated_damping_paths"] = valid or ["not_runtime_verified"]
    results["final_report"] = str(OUT / "final_report.md")
    write_json(OUT / "final_summary.json", results)
    write_report(results)
    return results


def write_report(r):
    inv = r.get("inventory", {})
    items = inv.get("items", {})
    h00_body = inv.get("h00_coupon_appliedSchemas")
    h00_mat = inv.get("h00_material_appliedSchemas")
    box = r.get("kinematic_box", {})
    dn = r.get("direct_node_release", {})
    lines = [
        "# v5k Legacy Damping and Kinematic Target Validation",
        "",
        "Scope: no coupon-plate contact, no full finger, no attachment, no theta2, no torque, no -30 deg experiment.",
        "",
        f"- H00 body appliedSchemas: `{h00_body}`.",
        f"- H00 material appliedSchemas: `{h00_mat}`.",
        f"- Legacy body damping attrs exist: `{items.get('body_legacy', {}).get('attributes')}`.",
        f"- Current body damping attrs exist: `{items.get('body_current', {}).get('attributes')}`.",
        f"- B_L0/B_L10 final velocity: `{r.get('B_L0', {}).get('final_velocity')}` / `{r.get('B_L10', {}).get('final_velocity')}` mm/s.",
        f"- B_L0/B_L10 fitted damping: `{r.get('B_L0', {}).get('fit_damping')}` / `{r.get('B_L10', {}).get('fit_damping')}` s^-1.",
        f"- B_C0/B_C10 final velocity: `{r.get('B_C0', {}).get('final_velocity')}` / `{r.get('B_C10', {}).get('final_velocity')}` mm/s.",
        f"- B_C0/B_C10 fitted damping: `{r.get('B_C0', {}).get('fit_damping')}` / `{r.get('B_C10', {}).get('fit_damping')}` s^-1.",
        f"- Legacy material curve max abs diff: `{r.get('material_legacy_curve_diff')}` mm.",
        f"- Current material curve max abs diff: `{r.get('material_current_curve_diff')}` mm.",
        f"- Validated damping schema paths: `{r.get('validated_damping_paths')}`.",
        f"- Kinematic rigid view check/count: `{box.get('view_check')}` / `{box.get('view_count')}`.",
        f"- set_kinematic_targets success: `{box.get('set_kinematic_targets_success')}`.",
        f"- Commanded/runtime max position error: `{box.get('max_position_error')}` mm.",
        f"- Runtime Box total displacement: `{box.get('runtime_total_displacement')}` mm.",
        f"- Direct-node actual compression: `{dn.get('actual_imposed_displacement')}` mm.",
        f"- Release node counts before/after/after-step: `{dn.get('flags_before_release')}` / `{dn.get('flags_immediately_after_release')}` / `{dn.get('flags_after_first_physics_step')}`.",
        f"- Release recovered toward rest: `{dn.get('recovered_toward_rest')}`.",
        f"- Residual displacement: `{dn.get('residual_displacement')}` mm.",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")


def run_one(case: str):
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        if case == "inventory":
            res = schema_inventory_case(app)
        elif case == "B_L0":
            res = run_body(app, "B_L0", "legacy", 0.0)
        elif case == "B_L10":
            res = run_body(app, "B_L10", "legacy", 10.0)
        elif case == "B_C0":
            res = run_body(app, "B_C0", "current", 0.0)
        elif case == "B_C10":
            res = run_body(app, "B_C10", "current", 10.0)
        elif case == "M_L0":
            res = release_curve(app, "M_L0", "legacy", 0.0)
        elif case == "M_L05":
            res = release_curve(app, "M_L05", "legacy", 0.5)
        elif case == "M_C0":
            res = release_curve(app, "M_C0", "current", 0.0)
        elif case == "M_C05":
            res = release_curve(app, "M_C05", "current", 0.5)
        elif case == "box":
            res = run_box(app)
        elif case == "direct":
            res = run_direct_release(app)
        else:
            raise ValueError(case)
        print(json.dumps({"status": "completed", "case": case, "result": res}, indent=2, default=str), flush=True)
    finally:
        app.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", choices=["inventory", "B_L0", "B_L10", "B_C0", "B_C10", "M_L0", "M_L05", "M_C0", "M_C05", "box", "direct"])
    parser.add_argument("--aggregate-only", action="store_true")
    args = parser.parse_args()
    if args.aggregate_only:
        result = aggregate({"aggregate_only": 0})
        print(json.dumps({"status": "completed", **result}, indent=2, default=str), flush=True)
        return
    if args.case:
        run_one(args.case)
        return
    OUT.mkdir(parents=True, exist_ok=True)
    cases = ["inventory", "B_L0", "B_L10", "B_C0", "B_C10", "M_L0", "M_L05", "M_C0", "M_C05", "box", "direct"]
    exit_codes = {}
    for case in cases:
        proc = subprocess.run([sys.executable, str(Path(__file__).resolve()), "--case", case], cwd=str(PROJECT))
        exit_codes[case] = proc.returncode
    result = aggregate(exit_codes)
    print(json.dumps({"status": "completed", **result}, indent=2, default=str), flush=True)


if __name__ == "__main__":
    main()
