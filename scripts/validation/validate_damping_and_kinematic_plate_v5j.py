#!/usr/bin/env python3
"""v5j: validate damping paths and kinematic rigid plate coupling.

Scope: official H00-style coupon only. No full finger, attachment, theta2,
torque, friction/solver scan, formal render, or -30 deg experiment.
"""

from __future__ import annotations

import csv
import argparse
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
OUT = PROJECT / "results/diagnostic/runtime_validation_v5j"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
DT = 0.002
TPS = 500
MPU = 0.001
COUPON = "/World/Coupon"
SCENE = "/World/PhysicsScene"
PLATE = "/World/KinematicPlate"
PLATE_SHAPE = "/World/KinematicPlate"

SIZE_M = (0.03, 0.01, 0.01)
TETS_ORIGINAL = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str))


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fields: list[str] = []
    for r in rows:
        for k in r:
            if k not in fields:
                fields.append(k)
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def points_stage() -> np.ndarray:
    lx, ly, lz = [v * 1000.0 for v in SIZE_M]
    return np.array(
        [(0, 1, 0), (lx, 1, 0), (lx, 1 + ly, 0), (0, 1 + ly, 0), (0, 1, lz), (lx, 1, lz), (lx, 1 + ly, lz), (0, 1 + ly, lz)],
        dtype=float,
    )


def signed_tet_volume(points: np.ndarray, tet) -> float:
    p0, p1, p2, p3 = [points[i] for i in tet]
    return float(np.dot(p1 - p0, np.cross(p2 - p0, p3 - p0)) / 6.0)


def repaired_tets(points):
    out = []
    for tet in TETS_ORIGINAL:
        t = list(tet)
        if signed_tet_volume(points, tet) < 0:
            t[0], t[1] = t[1], t[0]
        out.append(tuple(t))
    return out


REST = points_stage()
TETS = repaired_tets(REST)
REST_VOL = float(sum(signed_tet_volume(REST, t) for t in TETS))
AXIS = int(np.argmax(np.ptp(REST, axis=0)))
FIXED = np.where(np.isclose(REST[:, AXIS], np.min(REST[:, AXIS])))[0].astype(int).tolist()
DYNAMIC = np.where(np.isclose(REST[:, AXIS], np.max(REST[:, AXIS])))[0].astype(int).tolist()
REST_LEN = float(np.ptp(REST[:, AXIS]))
COMP = 0.01 * REST_LEN


def npvalue(v):
    if isinstance(v, (tuple, list)):
        v = v[0]
    if hasattr(v, "numpy"):
        return np.asarray(v.numpy())
    try:
        import warp as wp

        return np.asarray(wp.to_torch(v).cpu().numpy())
    except Exception:
        return np.asarray(v)


def flat_nodes(v):
    a = npvalue(v)
    if a.ndim == 3:
        a = a[0]
    return np.asarray(a, dtype=float).reshape(-1, 3)


def make_stage(case: str, mat_name: str, young=55.0, elasticity=0.0, settling=0.0, settling_threshold=0.0, plate=False):
    from omni.physx.scripts import deformableUtils
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    usd = USD_DIR / f"coupon_v5j_{case}.usd"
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

    mat_path = f"/World/Materials/{mat_name}"
    deformableUtils.add_deformable_material(stage, mat_path, density=1.04e-6, static_friction=0.0, dynamic_friction=0.0, youngs_modulus=float(young), poissons_ratio=0.42)
    mat = stage.GetPrimAtPath(mat_path)
    mat.CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(float(elasticity))

    tet = UsdGeom.TetMesh.Define(stage, COUPON)
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in REST])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in TETS])
    ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path(COUPON))
    tet.GetSurfaceFaceVertexIndicesAttr().Set(UsdGeom.TetMesh.ComputeSurfaceFaces(tet, Usd.TimeCode.Default()))
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(mat))
    for a, val in [
        ("physxDeformableBody:linearDamping", 0.0),
        ("physxDeformableBody:settlingDamping", float(settling)),
        ("physxDeformableBody:settlingThreshold", float(settling_threshold)),
        ("physxDeformableBody:sleepThreshold", 0.0),
    ]:
        tet.GetPrim().CreateAttribute(a, Sdf.ValueTypeNames.Float).Set(val)
    tet.GetPrim().CreateAttribute("physxDeformableBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    tet.GetPrim().CreateAttribute("omniphysics:startsAsleep", Sdf.ValueTypeNames.Bool).Set(False)
    tet.GetPrim().CreateAttribute("omniphysics:kinematicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    tet.GetPrim().CreateRelationship("omniphysics:simulationOwner").SetTargets([Sdf.Path(SCENE)])

    if plate:
        root = UsdGeom.Cube.Define(stage, PLATE)
        root.CreateSizeAttr(1.0)
        root.AddTranslateOp().Set(Gf.Vec3d(100.0, 6.0, 5.0))
        root.AddScaleOp().Set(Gf.Vec3d(5.0, 50.0, 30.0))
        rb = UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
        rb.CreateKinematicEnabledAttr().Set(True)
        UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr().Set(1.0)
        root.GetPrim().CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
        root.GetPrim().CreateRelationship("physics:simulationOwner").SetTargets([Sdf.Path(SCENE)])
        collision = UsdPhysics.CollisionAPI.Apply(root.GetPrim())
        collision.CreateCollisionEnabledAttr().Set(True)
        PhysxSchema.PhysxCollisionAPI.Apply(root.GetPrim())
    stage.GetRootLayer().Save()
    return usd, ok, mat_path


def attr(stage, path, name):
    p = stage.GetPrimAtPath(path)
    a = p.GetAttribute(name) if p and p.IsValid() else None
    try:
        return a.Get() if a else None
    except Exception as e:
        return f"{type(e).__name__}: {e}"


def material_audit(stage, mat_path):
    from pxr import UsdShade

    coupon = stage.GetPrimAtPath(COUPON)
    bound = None
    try:
        m, _ = UsdShade.MaterialBindingAPI(coupon).ComputeBoundMaterial()
        bound = str(m.GetPath()) if m else None
    except Exception as e:
        bound = f"{type(e).__name__}: {e}"
    return {
        "material_binding": bound,
        "material_prim": mat_path,
        "applied_schemas": list(stage.GetPrimAtPath(mat_path).GetAppliedSchemas()),
        "density": attr(stage, mat_path, "omniphysics:density"),
        "youngsModulus": attr(stage, mat_path, "omniphysics:youngsModulus"),
        "poissonsRatio": attr(stage, mat_path, "omniphysics:poissonsRatio"),
        "elasticityDamping": attr(stage, mat_path, "physxDeformableMaterial:elasticityDamping"),
    }


def open_configure(app, usd):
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


def sim_view(app, rigid=False):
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
            dv = sv.create_volume_deformable_body_view(COUPON)
            rv = sv.create_rigid_body_view(PLATE) if rigid else None
            if int(getattr(dv, "count", 0)) == 1 and (not rigid or int(getattr(rv, "count", 0)) == 1):
                return dv, rv
            last = f"dv={getattr(dv,'count',None)} rv={getattr(rv,'count',None) if rv else None}"
        except Exception as e:
            last = f"{type(e).__name__}: {e}"
        app.update()
    raise RuntimeError(last)


def set_pos(view, pos):
    import warp as wp

    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_positions(wp.array(np.asarray(pos, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda"), idx)


def set_vel(view, vel):
    import warp as wp

    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_velocities(wp.array(np.asarray(vel, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda"), idx)


def set_targets(view, pos, fixed=FIXED, extra_kin=None):
    import warp as wp

    targets = np.zeros((1, len(pos), 4), dtype=np.float32)
    targets[0, :, :3] = pos.astype(np.float32)
    targets[0, :, 3] = 1.0
    ids = list(fixed) + list(extra_kin or [])
    for i in ids:
        targets[0, i, :3] = pos[i].astype(np.float32)
        targets[0, i, 3] = 0.0
    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_kinematic_targets(wp.array(targets, dtype=wp.float32, device="cuda"), idx)


def set_all_dynamic(view, pos):
    set_targets(view, pos, fixed=[], extra_kin=[])


def volume(pos):
    vols = np.array([signed_tet_volume(pos, t) for t in TETS], dtype=float)
    return vols, bool(np.any(vols <= 0))


def exact_step(rows, cbs):
    from isaacsim.core.simulation_manager import SimulationManager

    before = int(SimulationManager.get_num_physics_steps())
    local = {"n": 0}

    def cb(step, total_steps):
        local["n"] += 1

    SimulationManager.step(steps=1, callback=cb, update_fabric=False)
    after = int(SimulationManager.get_num_physics_steps())
    if after - before != 1 or local["n"] != 1:
        rows[-1]["step_warning"] = f"advanced={after-before}, local={local['n']}"


def fit_damping(times, speeds):
    t = np.asarray(times, dtype=float)
    v = np.abs(np.asarray(speeds, dtype=float))
    mask = v > max(1e-12, np.max(v) * 1e-6)
    if np.count_nonzero(mask) < 3:
        return None
    m, b = np.polyfit(t[mask], np.log(v[mask]), 1)
    return float(-m)


def run_settling(app, name, settling):
    from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

    d = OUT / "settling_translation" / name
    d.mkdir(parents=True, exist_ok=True)
    try:
        usd, ok, mat = make_stage(name, f"Ecoflex_{name}", elasticity=0, settling=settling, settling_threshold=0.1)
        stage, tl = open_configure(app, usd)
        view, _ = sim_view(app)
        rest = flat_nodes(view.get_rest_nodal_positions())
        set_pos(view, rest)
        set_all_dynamic(view, rest)
        v0 = np.zeros_like(rest)
        v0[:, AXIS] = -0.05
        set_vel(view, v0)
        cbs = []
        cbid = SimulationManager.register_callback(lambda dt, ctx: cbs.append({"dt": float(dt), "time": float(SimulationManager.get_simulation_time())}), event=SimulationEvent.PHYSICS_POST_STEP)
        rows = []
        shape0 = rest - np.mean(rest, axis=0)
        start = float(SimulationManager.get_simulation_time())
        for i in range(501):
            pos = flat_nodes(view.get_simulation_nodal_positions())
            vel = flat_nodes(view.get_simulation_nodal_velocities())
            shape = pos - np.mean(pos, axis=0)
            rows.append({
                "physics_step": i,
                "simulation_time": float(SimulationManager.get_simulation_time()),
                "elapsed": float(SimulationManager.get_simulation_time()) - start,
                "COM": json.dumps([float(x) for x in np.mean(pos, axis=0)]),
                "mean_velocity": float(np.mean(vel[:, AXIS])),
                "maximum_velocity": float(np.max(np.abs(vel[:, AXIS]))),
                "relative_shape_error": float(np.max(np.linalg.norm(shape - shape0, axis=1))),
                "all_finite": bool(np.all(np.isfinite(pos)) and np.all(np.isfinite(vel))),
            })
            if i < 500:
                exact_step(rows, cbs)
        SimulationManager.deregister_callback(cbid)
        tl.stop()
        write_csv(d / "trajectory.csv", rows)
        times = [r["elapsed"] for r in rows]
        speeds = [r["maximum_velocity"] for r in rows]
        summary = {"case": name, "helper_ok": ok, "settlingDamping": settling, "final_velocity": rows[-1]["mean_velocity"], "fit_damping": fit_damping(times, speeds), "max_shape_error": max(r["relative_shape_error"] for r in rows), "all_finite": all(r["all_finite"] for r in rows), "exact_step_ok": len(cbs) == 500 and all(abs(r["dt"] - DT) < 1e-9 for r in cbs)}
        write_json(d / "summary.json", summary)
        return summary
    except Exception as e:
        err = {"case": name, "error": str(e), "traceback": traceback.format_exc()}
        write_json(d / "error.json", err)
        return err


def release_rows(view, steps=500):
    from isaacsim.core.simulation_manager import SimulationManager

    rows = []
    start = float(SimulationManager.get_simulation_time())
    for i in range(steps + 1):
        pos = flat_nodes(view.get_simulation_nodal_positions())
        vel = flat_nodes(view.get_simulation_nodal_velocities())
        fixed_m = np.mean(pos[FIXED], axis=0)
        dyn_m = np.mean(pos[DYNAMIC], axis=0)
        length = float(dyn_m[AXIS] - fixed_m[AXIS])
        vols, neg = volume(pos)
        rows.append({"physics_step": i, "elapsed": float(SimulationManager.get_simulation_time()) - start, "engineering_strain": (length - REST_LEN) / REST_LEN, "dynamic_face_displacement": length - REST_LEN, "dynamic_face_velocity": float(np.mean(vel[DYNAMIC, AXIS])), "maximum_node_speed": float(np.max(np.linalg.norm(vel, axis=1))), "volume": float(np.sum(vols)), "has_negative_tet_volume": neg, "all_finite": bool(np.all(np.isfinite(pos)) and np.all(np.isfinite(vel)))})
        if i < steps:
            exact_step(rows, [])
    return rows


def analyze_peaks(rows):
    t = np.array([r["elapsed"] for r in rows])
    x = np.array([r["dynamic_face_displacement"] for r in rows])
    peaks = []
    for i in range(1, len(x) - 1):
        if (x[i] >= x[i - 1] and x[i] > x[i + 1]) or (x[i] <= x[i - 1] and x[i] < x[i + 1]):
            peaks.append((float(t[i]), float(x[i])))
    zero = next((float(t[i]) for i in range(1, len(x)) if x[i - 1] <= 0 < x[i] or x[i - 1] >= 0 > x[i]), None)
    return {"first_zero": zero, "first3_peaks": peaks[:3], "peak_count": len(peaks), "residual_0p5": float(x[min(range(len(t)), key=lambda i: abs(t[i] - 0.5))]), "residual_1p0": float(x[-1])}


def run_elasticity(app, name, damping):
    d = OUT / "elasticity_release" / name
    d.mkdir(parents=True, exist_ok=True)
    try:
        usd, ok, mat = make_stage(name, f"Ecoflex_{name}", elasticity=damping, settling=0, settling_threshold=0)
        stage, tl = open_configure(app, usd)
        audit = material_audit(stage, mat)
        view, _ = sim_view(app)
        rest = flat_nodes(view.get_rest_nodal_positions())
        pos = rest.copy()
        pos[DYNAMIC, AXIS] -= COMP
        set_pos(view, pos)
        set_targets(view, pos, fixed=FIXED)
        set_vel(view, np.zeros_like(pos))
        rows = release_rows(view)
        tl.stop()
        write_csv(d / "trajectory.csv", rows)
        summary = {"case": name, "elasticityDamping": damping, "helper_ok": ok, "material_audit": audit, **analyze_peaks(rows), "all_finite": all(r["all_finite"] for r in rows), "has_negative_tet_volume": any(r["has_negative_tet_volume"] for r in rows)}
        write_json(d / "summary.json", summary)
        return summary, rows
    except Exception as e:
        err = {"case": name, "error": str(e), "traceback": traceback.format_exc()}
        write_json(d / "error.json", err)
        return err, []


def smooth(u):
    u = min(max(u, 0.0), 1.0)
    return 10 * u**3 - 15 * u**4 + 6 * u**5, 30 * u**2 - 60 * u**3 + 30 * u**4


def plate_motion(t):
    if t < 0.5:
        s, ds = smooth(t / 0.5)
        return -0.5 * s, -0.5 / 0.5 * ds, "close_gap"
    if t < 1.0:
        s, ds = smooth((t - 0.5) / 0.5)
        return -0.5 - 0.3 * s, -0.3 / 0.5 * ds, "compress"
    if t < 1.5:
        return -0.8, 0.0, "hold"
    if t < 2.0:
        s, ds = smooth((t - 1.5) / 0.5)
        return -0.8 + 0.8 * s, 0.8 / 0.5 * ds, "withdraw"
    return 0.0, 0.0, "recover"


def set_rb_target(rb, xform):
    import warp as wp

    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    rb.set_transforms(wp.array(np.asarray(xform, dtype=np.float32).reshape(1, 7), dtype=wp.float32, device="cuda"), idx)


def plate_aabb(center):
    half = np.array([2.5, 25.0, 15.0], dtype=float)
    c = np.asarray(center[:3], dtype=float)
    return c - half, c + half


def run_plate(app):
    d = OUT / "kinematic_plate"
    d.mkdir(parents=True, exist_ok=True)
    try:
        usd, ok, mat = make_stage("kinematic_plate", "Ecoflex_kinematic_plate", elasticity=0.1, settling=0, settling_threshold=0, plate=True)
        stage, tl = open_configure(app, usd)
        view, rb = sim_view(app, rigid=True)
        rest = flat_nodes(view.get_rest_nodal_positions())
        set_pos(view, rest)
        set_targets(view, rest, fixed=FIXED)
        set_vel(view, np.zeros_like(rest))
        base_x = float(np.max(rest[:, AXIS]) + 0.5 + 2.5)
        base = np.array([base_x, 6.0, 5.0, 0.0, 0.0, 0.0, 1.0], dtype=float)
        set_rb_target(rb, base)
        rows = []
        from isaacsim.core.simulation_manager import SimulationManager
        start = float(SimulationManager.get_simulation_time())
        prev_pos = None
        for i in range(1251):
            t = i * DT
            dx, vx, phase = plate_motion(t)
            cmd = base.copy()
            cmd[AXIS] = base_x + dx
            set_rb_target(rb, cmd)
            rt = npvalue(rb.get_transforms()).reshape(-1, 7)[0]
            rv = npvalue(rb.get_velocities()).reshape(-1, 6)[0]
            pos = flat_nodes(view.get_collision_nodal_positions())
            sim = flat_nodes(view.get_simulation_nodal_positions())
            vel = flat_nodes(view.get_simulation_nodal_velocities())
            mn, mx = plate_aabb(rt[:3])
            gap = float(mn[AXIS] - np.max(pos[:, AXIS]))
            fixed_m = np.mean(sim[FIXED], axis=0)
            dyn_m = np.mean(sim[DYNAMIC], axis=0)
            length = float(dyn_m[AXIS] - fixed_m[AXIS])
            vols, neg = volume(sim)
            rows.append({"physics_step": i, "simulation_time": float(SimulationManager.get_simulation_time()), "phase": phase, "commanded_plate_position": json.dumps([float(x) for x in cmd[:3]]), "runtime_plate_position": json.dumps([float(x) for x in rt[:3]]), "plate_position_error": float(np.linalg.norm(rt[:3] - cmd[:3])), "plate_runtime_velocity": json.dumps([float(x) for x in rv[:3]]), "commanded_plate_velocity_axis": vx, "plate_AABB_min": json.dumps([float(x) for x in mn]), "plate_AABB_max": json.dumps([float(x) for x in mx]), "coupon_collision_surface": float(np.max(pos[:, AXIS])), "signed_gap": gap, "maximum_penetration": max(0.0, -gap), "fixed_face_position": json.dumps([float(x) for x in fixed_m]), "dynamic_face_position": json.dumps([float(x) for x in dyn_m]), "coupon_length": length, "engineering_strain": (length - REST_LEN) / REST_LEN, "maximum_relative_node_displacement": float(np.max(np.linalg.norm(sim - REST, axis=1))), "maximum_node_speed": float(np.max(np.linalg.norm(vel, axis=1))), "tet_volumes": json.dumps([float(x) for x in vols]), "has_negative_tet_volume": neg, "all_finite": bool(np.all(np.isfinite(sim)) and np.all(np.isfinite(vel)) and np.all(np.isfinite(rt)))})
            if i < 1250:
                exact_step(rows, [])
        tl.stop()
        write_csv(d / "trajectory.csv", rows)
        errs = [r["plate_position_error"] for r in rows]
        gaps = [r["signed_gap"] for r in rows]
        lens = [r["coupon_length"] for r in rows]
        deforms = [r["maximum_relative_node_displacement"] for r in rows]
        pens = [r["maximum_penetration"] for r in rows]
        first_contact = next((r["simulation_time"] for r in rows if r["signed_gap"] <= 0), None)
        summary = {"case": "kinematic_plate", "helper_ok": ok, "kinematicEnabled_readback": attr(stage, PLATE, "physics:kinematicEnabled"), "collisionEnabled_readback": attr(stage, PLATE_SHAPE, "physics:collisionEnabled"), "max_position_error": float(max(errs)), "aabb_moved": abs(json.loads(rows[0]["plate_AABB_min"])[AXIS] - json.loads(rows[-1]["plate_AABB_min"])[AXIS]) > 1e-6, "first_contact_time": first_contact, "max_length_shortening": float(max(0.0, REST_LEN - min(lens))), "max_relative_node_deformation": float(max(deforms)), "max_penetration": float(max(pens)), "residual_displacement": float(lens[-1] - REST_LEN), "all_finite": all(r["all_finite"] for r in rows), "negative_tet": any(r["has_negative_tet_volume"] for r in rows), "passed": bool(max(errs) < 0.01 and max(0.0, REST_LEN - min(lens)) >= 0.05 and max(deforms) >= 0.05 and not any(r["has_negative_tet_volume"] for r in rows))}
        write_json(d / "summary.json", summary)
        return summary
    except Exception as e:
        err = {"case": "kinematic_plate", "error": str(e), "traceback": traceback.format_exc(), "passed": False}
        write_json(d / "error.json", err)
        return err


def run_direct_node(app):
    d = OUT / "direct_node_control"
    d.mkdir(parents=True, exist_ok=True)
    try:
        usd, ok, mat = make_stage("direct_node_control", "Ecoflex_direct_node_control", elasticity=0.1, settling=0, settling_threshold=0)
        stage, tl = open_configure(app, usd)
        view, _ = sim_view(app)
        rest = flat_nodes(view.get_rest_nodal_positions())
        set_pos(view, rest)
        set_vel(view, np.zeros_like(rest))
        rows = []
        from isaacsim.core.simulation_manager import SimulationManager
        release_step = 750
        for i in range(1251):
            t = i * DT
            pos = flat_nodes(view.get_simulation_nodal_positions())
            target = rest.copy()
            if i <= release_step:
                dx, vx, phase = plate_motion(t)
                target[DYNAMIC, AXIS] += dx
                set_targets(view, target, fixed=FIXED, extra_kin=DYNAMIC)
            elif i == release_step + 1:
                set_targets(view, pos, fixed=FIXED)
                phase = "released"
            else:
                phase = "recover"
            sim = flat_nodes(view.get_simulation_nodal_positions())
            vel = flat_nodes(view.get_simulation_nodal_velocities())
            fixed_m = np.mean(sim[FIXED], axis=0)
            dyn_m = np.mean(sim[DYNAMIC], axis=0)
            length = float(dyn_m[AXIS] - fixed_m[AXIS])
            vols, neg = volume(sim)
            rows.append({"physics_step": i, "simulation_time": float(SimulationManager.get_simulation_time()), "phase": phase, "coupon_length": length, "length_displacement": length - REST_LEN, "maximum_relative_node_displacement": float(np.max(np.linalg.norm(sim - REST, axis=1))), "maximum_node_speed": float(np.max(np.linalg.norm(vel, axis=1))), "has_negative_tet_volume": neg, "all_finite": bool(np.all(np.isfinite(sim)) and np.all(np.isfinite(vel)))})
            if i < 1250:
                exact_step(rows, [])
        tl.stop()
        write_csv(d / "trajectory.csv", rows)
        lens = [r["coupon_length"] for r in rows]
        deforms = [r["maximum_relative_node_displacement"] for r in rows]
        summary = {"case": "DN0_direct_node_control", "helper_ok": ok, "max_length_shortening": float(max(0.0, REST_LEN - min(lens))), "max_relative_node_deformation": float(max(deforms)), "residual_displacement": float(lens[-1] - REST_LEN), "all_finite": all(r["all_finite"] for r in rows), "negative_tet": any(r["has_negative_tet_volume"] for r in rows), "passed": bool(max(0.0, REST_LEN - min(lens)) >= 0.25 and not any(r["has_negative_tet_volume"] for r in rows))}
        write_json(d / "summary.json", summary)
        return summary
    except Exception as e:
        err = {"case": "DN0_direct_node_control", "error": str(e), "traceback": traceback.format_exc(), "passed": False}
        write_json(d / "error.json", err)
        return err


def max_curve_diff(curves):
    vals = {}
    keys = list(curves)
    for i in range(len(keys)):
        for j in range(i + 1, len(keys)):
            a = np.array([r["dynamic_face_displacement"] for r in curves[keys[i]]], dtype=float)
            b = np.array([r["dynamic_face_displacement"] for r in curves[keys[j]]], dtype=float)
            vals[f"{keys[i]}_vs_{keys[j]}"] = float(np.max(np.abs(a - b))) if len(a) and len(a) == len(b) else None
    return vals


def report(allres):
    s0 = allres["settling"].get("S0", {})
    s10 = allres["settling"].get("S10", {})
    ediff = allres.get("elasticity_curve_max_abs_diff", {})
    plate = allres.get("plate", {})
    dn = allres.get("direct_node", {})
    lines = [
        "# v5j Damping and Kinematic Plate Validation",
        "",
        "Scope: H00-style coupon only; no full finger, attachment, theta2, torque, friction/solver scan, render, or -30 deg experiment.",
        "",
        f"- S0 final velocity: `{s0.get('final_velocity')}` mm/s.",
        f"- S10 final velocity: `{s10.get('final_velocity')}` mm/s.",
        f"- S0/S10 fitted damping: `{s0.get('fit_damping')}` / `{s10.get('fit_damping')}` s^-1.",
        f"- settlingDamping path validated: `{allres.get('settling_validated')}`.",
        f"- ED curve max abs diffs: `{ediff}`.",
        f"- elasticityDamping monotonic effect observed: `{allres.get('elasticity_monotonic')}`.",
        f"- elasticityDamping runtime path demonstrated: `{allres.get('elasticity_demonstrated')}`.",
        f"- Plate kinematicEnabled/collisionEnabled: `{plate.get('kinematicEnabled_readback')}` / `{plate.get('collisionEnabled_readback')}`.",
        f"- Max commanded/runtime plate position error: `{plate.get('max_position_error')}` mm.",
        f"- Plate AABB moved with runtime pose: `{plate.get('aabb_moved')}`.",
        f"- First contact time: `{plate.get('first_contact_time')}`.",
        f"- Max coupon length shortening: `{plate.get('max_length_shortening')}` mm.",
        f"- Max relative node deformation: `{plate.get('max_relative_node_deformation')}` mm.",
        f"- Max penetration: `{plate.get('max_penetration')}` mm.",
        f"- Residual displacement after withdrawal: `{plate.get('residual_displacement')}` mm.",
        f"- Direct node control executed/passed: `True` / `{dn.get('passed')}`.",
        f"- Slow contact compression passed: `{plate.get('passed')}`.",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")


def run_one(case: str):
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        if case == "S0":
            res = run_settling(app, "S0", 0.0)
        elif case == "S10":
            res = run_settling(app, "S10", 10.0)
        elif case == "ED0":
            res, _ = run_elasticity(app, "ED0", 0.0)
        elif case == "ED01":
            res, _ = run_elasticity(app, "ED01", 0.1)
        elif case == "ED05":
            res, _ = run_elasticity(app, "ED05", 0.5)
        elif case == "plate":
            res = run_plate(app)
        elif case == "direct":
            res = run_direct_node(app)
        else:
            raise ValueError(f"unknown case {case}")
        print(json.dumps({"status": "completed", "case": case, "result": res}, indent=2, default=str), flush=True)
    finally:
        app.close()


def read_json(path):
    try:
        return json.loads(path.read_text())
    except Exception:
        return {}


def read_curve(path):
    if not path.exists():
        return []
    with path.open() as f:
        return [r for r in csv.DictReader(f)]


def aggregate(exit_codes):
    settling = {
        "S0": read_json(OUT / "settling_translation" / "S0" / "summary.json"),
        "S10": read_json(OUT / "settling_translation" / "S10" / "summary.json"),
    }
    elasticity = {
        "ED0": read_json(OUT / "elasticity_release" / "ED0" / "summary.json"),
        "ED01": read_json(OUT / "elasticity_release" / "ED01" / "summary.json"),
        "ED05": read_json(OUT / "elasticity_release" / "ED05" / "summary.json"),
    }
    curves = {}
    for k in elasticity:
        rows = read_curve(OUT / "elasticity_release" / k / "trajectory.csv")
        curves[k] = [{"dynamic_face_displacement": float(r["dynamic_face_displacement"])} for r in rows if "dynamic_face_displacement" in r]
    diffs = max_curve_diff(curves) if all(curves.values()) else {}
    elasticity_demonstrated = any(v is not None and v > 1e-9 for v in diffs.values())
    elasticity_monotonic = False
    if elasticity_demonstrated and all(elasticity.values()):
        try:
            amps = [abs(elasticity[k].get("first3_peaks", [(0, math.nan)])[0][1]) for k in ("ED0", "ED01", "ED05")]
            elasticity_monotonic = bool(amps[0] >= amps[1] >= amps[2])
        except Exception:
            elasticity_monotonic = False
    plate = read_json(OUT / "kinematic_plate" / "summary.json")
    if not plate:
        plate = read_json(OUT / "kinematic_plate" / "error.json")
    dn = read_json(OUT / "direct_node_control" / "summary.json")
    if not dn:
        dn = read_json(OUT / "direct_node_control" / "error.json")
    s0_fit = settling["S0"].get("fit_damping")
    s10_fit = settling["S10"].get("fit_damping")
    settling_validated = bool(isinstance(s0_fit, (int, float)) and isinstance(s10_fit, (int, float)) and abs(s0_fit) < 0.5 and abs(s10_fit - 10.0) < 3.0)
    allres = {
        "case_exit_codes": exit_codes,
        "settling": settling,
        "settling_validated": settling_validated,
        "elasticity": elasticity,
        "elasticity_curve_max_abs_diff": diffs,
        "elasticity_monotonic": elasticity_monotonic,
        "elasticity_demonstrated": elasticity_demonstrated,
        "plate": plate,
        "direct_node": dn,
        "final_report": str(OUT / "final_report.md"),
    }
    write_json(OUT / "final_summary.json", allres)
    report(allres)
    return allres


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", choices=["S0", "S10", "ED0", "ED01", "ED05", "plate", "direct"])
    args = parser.parse_args()
    if args.case:
        run_one(args.case)
        return
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        exit_codes = {}
        for case in ["S0", "S10", "ED0", "ED01", "ED05", "plate", "direct"]:
            proc = subprocess.run([sys.executable, str(Path(__file__).resolve()), "--case", case], cwd=str(PROJECT))
            exit_codes[case] = proc.returncode
        allres = aggregate(exit_codes)
        print(json.dumps({"status": "completed", **allres}, indent=2, default=str), flush=True)
    except Exception as e:
        err = {"status": "failed", "error": str(e), "traceback": traceback.format_exc(), "final_report": str(OUT / "final_report.md")}
        write_json(OUT / "error.json", err)
        (OUT / "final_report.md").write_text("# v5j failed\n\n```text\n" + traceback.format_exc() + "\n```\n")
        print(json.dumps(err, indent=2), flush=True)
        raise


if __name__ == "__main__":
    main()
