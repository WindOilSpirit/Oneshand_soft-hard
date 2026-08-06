#!/usr/bin/env python3
"""v5i Ecoflex material and damping validation.

Scope: official H00-style coupon only. No full finger, attachment, theta2,
torque, -30 deg bending, friction scan, solver scan, or formal render.
"""

from __future__ import annotations

import csv
import json
import math
import os
import traceback
from pathlib import Path

import numpy as np

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp


PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/diagnostic/runtime_validation_v5i_material_damping"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"

DT = 0.002
TPS = 500
MPU = 0.001
COUPON = "/World/Coupon"
PLATE = "/World/SlowCompressionPlate_v5i"
SCENE = "/World/PhysicsScene"
MAT_PATH = "/World/Materials/Ecoflex_v5i"

SIZE_M = (0.03, 0.01, 0.01)
TETS_ORIGINAL = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str))


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fields: list[str] = []
    for row in rows:
        for key in row:
            if key not in fields:
                fields.append(key)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def points_stage() -> np.ndarray:
    lx, ly, lz = [v * 1000.0 for v in SIZE_M]
    return np.array(
        [
            (0, 1, 0),
            (lx, 1, 0),
            (lx, 1 + ly, 0),
            (0, 1 + ly, 0),
            (0, 1, lz),
            (lx, 1, lz),
            (lx, 1 + ly, lz),
            (0, 1 + ly, lz),
        ],
        dtype=float,
    )


def signed_tet_volume(points: np.ndarray, tet) -> float:
    p0, p1, p2, p3 = [points[i] for i in tet]
    return float(np.dot(p1 - p0, np.cross(p2 - p0, p3 - p0)) / 6.0)


def repaired_tets(points: np.ndarray) -> list[tuple[int, int, int, int]]:
    out = []
    for tet in TETS_ORIGINAL:
        t = list(tet)
        if signed_tet_volume(points, tet) < 0:
            t[0], t[1] = t[1], t[0]
        out.append(tuple(t))
    return out


REST_POINTS = points_stage()
TETS = repaired_tets(REST_POINTS)
REST_VOLUMES = np.array([signed_tet_volume(REST_POINTS, t) for t in TETS], dtype=float)
REST_VOLUME = float(np.sum(REST_VOLUMES))


def axis_faces(rest: np.ndarray):
    spans = np.ptp(rest, axis=0)
    axis = int(np.argmax(spans))
    mn = float(np.min(rest[:, axis]))
    mx = float(np.max(rest[:, axis]))
    fixed = np.where(np.isclose(rest[:, axis], mn))[0].astype(int).tolist()
    dynamic = np.where(np.isclose(rest[:, axis], mx))[0].astype(int).tolist()
    return axis, fixed, dynamic, float(spans[axis])


AXIS, FIXED_IDS, DYNAMIC_IDS, REST_LENGTH = axis_faces(REST_POINTS)
INITIAL_COMPRESSION = 0.01 * REST_LENGTH


def arr(value):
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
    a = arr(value)
    if a.ndim == 3:
        a = a[0]
    return np.asarray(a, dtype=float).reshape(-1, 3)


def attr_info(prim, name: str, stage_to_si=None):
    attr = prim.GetAttribute(name) if prim and prim.IsValid() else None
    info = {
        "attribute": name,
        "is_authored": False,
        "authored_prim": None,
        "composed_value": None,
        "stage_value": None,
        "si_value": None,
    }
    if not attr:
        info["error"] = "attribute_unavailable"
        return info
    try:
        info["is_authored"] = bool(attr.HasAuthoredValueOpinion())
        stack = attr.GetPropertyStack()
        info["authored_prim"] = str(stack[0].layer.identifier) if stack else None
        val = attr.Get()
        info["composed_value"] = val
        info["stage_value"] = val
        info["si_value"] = stage_to_si(val) if stage_to_si and isinstance(val, (int, float)) else val
    except Exception as exc:
        info["error"] = f"{type(exc).__name__}: {exc}"
    return info


def make_stage(case: str, young: float, elasticity_damping: float, settling_damping: float, settling_threshold, include_plate=False):
    from omni.physx.scripts import deformableUtils
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    usd = USD_DIR / f"coupon_v5i_{case}.usd"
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
    px_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    px_scene.CreateTimeStepsPerSecondAttr().Set(TPS)
    try:
        px_scene.CreateEnableGPUDynamicsAttr().Set(True)
    except Exception:
        scene.GetPrim().CreateAttribute("physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool).Set(True)
    for name, value in (("physxScene:broadphaseType", "GPU"), ("physxScene:solverType", "TGS")):
        scene.GetPrim().CreateAttribute(name, Sdf.ValueTypeNames.Token).Set(value)

    deformableUtils.add_deformable_material(
        stage,
        MAT_PATH,
        density=1.04e-6,
        static_friction=0.0,
        dynamic_friction=0.0,
        youngs_modulus=float(young),
        poissons_ratio=0.42,
    )
    mat = stage.GetPrimAtPath(MAT_PATH)
    mat.CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(float(elasticity_damping))

    tet = UsdGeom.TetMesh.Define(stage, COUPON)
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in REST_POINTS])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in TETS])
    helper_ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path(COUPON))
    tet.GetSurfaceFaceVertexIndicesAttr().Set(UsdGeom.TetMesh.ComputeSurfaceFaces(tet, Usd.TimeCode.Default()))
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(mat))
    for attr, val in (
        ("physxDeformableBody:linearDamping", 0.0),
        ("physxDeformableBody:settlingDamping", float(settling_damping)),
        ("physxDeformableBody:sleepThreshold", 0.0),
    ):
        tet.GetPrim().CreateAttribute(attr, Sdf.ValueTypeNames.Float).Set(val)
    if settling_threshold is not None:
        tet.GetPrim().CreateAttribute("physxDeformableBody:settlingThreshold", Sdf.ValueTypeNames.Float).Set(float(settling_threshold))
    tet.GetPrim().CreateAttribute("physxDeformableBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    tet.GetPrim().CreateAttribute("omniphysics:startsAsleep", Sdf.ValueTypeNames.Bool).Set(False)
    tet.GetPrim().CreateAttribute("omniphysics:kinematicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    tet.GetPrim().CreateRelationship("omniphysics:simulationOwner").SetTargets([Sdf.Path(SCENE)])

    if include_plate:
        plate = UsdGeom.Cube.Define(stage, PLATE)
        plate.CreateSizeAttr(1.0)
        plate.AddTranslateOp().Set(Gf.Vec3d(100.0, 6.0, 5.0))
        plate.AddScaleOp().Set(Gf.Vec3d(5.0, 50.0, 30.0))
        UsdPhysics.CollisionAPI.Apply(plate.GetPrim())
        PhysxSchema.PhysxCollisionAPI.Apply(plate.GetPrim())
        rb = UsdPhysics.RigidBodyAPI.Apply(plate.GetPrim())
        rb.CreateKinematicEnabledAttr().Set(True)
        plate.GetPrim().CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
        plate.GetPrim().CreateRelationship("physics:simulationOwner").SetTargets([Sdf.Path(SCENE)])

    stage.GetRootLayer().Save()
    return usd, bool(helper_ok)


def open_stage(app, usd: Path):
    import omni.usd

    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd))
    for _ in range(10):
        app.update()
    return ctx.get_stage()


def configure(app):
    import omni.timeline
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager

    ps = PhysxScene(SCENE)
    if hasattr(ps, "set_steps_per_second"):
        ps.set_steps_per_second(TPS)
    else:
        ps.set_dt(DT)
    SimulationManager.set_backend("warp")
    SimulationManager.set_device("cuda:0")
    SimulationManager.set_default_physics_scene(SCENE)
    SimulationManager.setup_simulation(dt=DT, device="cuda:0")
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    app.update()
    return timeline


def create_view(app):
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
    raise RuntimeError(f"failed to create volume deformable view: {last}")


def set_positions(view, pts: np.ndarray):
    import warp as wp

    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_positions(wp.array(np.asarray(pts, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda"), idx)


def set_velocities(view, vel: np.ndarray):
    import warp as wp

    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_velocities(wp.array(np.asarray(vel, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda"), idx)


def set_fixed_face_kinematic(view, positions: np.ndarray):
    import warp as wp

    targets = np.zeros((1, len(positions), 4), dtype=np.float32)
    targets[0, :, :3] = positions.astype(np.float32)
    targets[0, :, 3] = 1.0
    for i in FIXED_IDS:
        targets[0, i, :3] = REST_POINTS[i].astype(np.float32)
        targets[0, i, 3] = 0.0
    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_kinematic_targets(wp.array(targets, dtype=wp.float32, device="cuda"), idx)


def total_signed_volume(pos: np.ndarray) -> tuple[float, bool]:
    vols = np.array([signed_tet_volume(pos, t) for t in TETS], dtype=float)
    return float(np.sum(vols)), bool(np.any(vols <= 0.0))


def state_row(view, step: int, start_time: float):
    from isaacsim.core.simulation_manager import SimulationManager

    pos = flat_nodes(view.get_simulation_nodal_positions())
    vel = flat_nodes(view.get_simulation_nodal_velocities())
    fixed_mean = np.mean(pos[FIXED_IDS], axis=0)
    dyn_mean = np.mean(pos[DYNAMIC_IDS], axis=0)
    length = float(dyn_mean[AXIS] - fixed_mean[AXIS])
    volume, has_neg = total_signed_volume(pos)
    return {
        "physics_step": step,
        "simulation_time_s": float(SimulationManager.get_simulation_time()),
        "elapsed_s": float(SimulationManager.get_simulation_time()) - start_time,
        "fixed_face_mean_position": json.dumps([float(x) for x in fixed_mean]),
        "dynamic_face_mean_position": json.dumps([float(x) for x in dyn_mean]),
        "coupon_length_mm": length,
        "engineering_strain": (length - REST_LENGTH) / REST_LENGTH,
        "dynamic_face_mean_velocity": json.dumps([float(x) for x in np.mean(vel[DYNAMIC_IDS], axis=0)]),
        "dynamic_face_axis_velocity_mm_s": float(np.mean(vel[DYNAMIC_IDS, AXIS])),
        "maximum_node_speed": float(np.max(np.linalg.norm(vel, axis=1))),
        "maximum_relative_node_displacement": float(np.max(np.linalg.norm(pos - REST_POINTS, axis=1))),
        "total_tet_volume_mm3": volume,
        "volume_ratio_to_rest": volume / REST_VOLUME,
        "has_negative_tet_volume": has_neg,
        "all_positions_finite": bool(np.all(np.isfinite(pos))),
        "all_velocities_finite": bool(np.all(np.isfinite(vel))),
    }


def step_exact(rows, callback_rows):
    from isaacsim.core.simulation_manager import SimulationManager

    before = int(SimulationManager.get_num_physics_steps())
    local = {"n": 0}

    def local_cb(step, total_steps):
        local["n"] += 1

    SimulationManager.step(steps=1, callback=local_cb, update_fabric=False)
    after = int(SimulationManager.get_num_physics_steps())
    if after - before != 1 or local["n"] != 1:
        rows[-1]["step_warning"] = f"advanced={after - before}, local_callback={local['n']}"


def analyze_relaxation(rows: list[dict]) -> dict:
    t = np.array([float(r["elapsed_s"]) for r in rows], dtype=float)
    disp = np.array([float(r["coupon_length_mm"]) - REST_LENGTH for r in rows], dtype=float)
    vols = np.array([float(r["total_tet_volume_mm3"]) for r in rows], dtype=float)
    speeds = np.array([float(r["maximum_node_speed"]) for r in rows], dtype=float)
    finite = bool(all(r["all_positions_finite"] and r["all_velocities_finite"] for r in rows))
    zero = None
    for i in range(1, len(disp)):
        if disp[i - 1] <= 0.0 < disp[i] or disp[i - 1] >= 0.0 > disp[i]:
            zero = float(t[i])
            break
    peaks = []
    for i in range(1, len(disp) - 1):
        if (disp[i] >= disp[i - 1] and disp[i] > disp[i + 1]) or (disp[i] <= disp[i - 1] and disp[i] < disp[i + 1]):
            peaks.append((float(t[i]), float(disp[i])))
    pos_peaks = [(a, b) for a, b in peaks if b > 0]
    neg_peaks = [(a, b) for a, b in peaks if b < 0]
    one_e_time = None
    threshold = abs(disp[0]) / math.e if len(disp) else math.nan
    for ti, di in zip(t, np.abs(disp)):
        if di <= threshold:
            one_e_time = float(ti)
            break
    same_sign = neg_peaks if disp[0] < 0 else pos_peaks
    decay_ratio = None
    if len(same_sign) >= 2 and abs(same_sign[0][1]) > 0:
        decay_ratio = abs(same_sign[1][1]) / abs(same_sign[0][1])
    return {
        "initial_displacement_mm": float(disp[0]),
        "first_equilibrium_crossing_time_s": zero,
        "first_positive_peak": pos_peaks[0] if pos_peaks else None,
        "first_negative_peak": neg_peaks[0] if neg_peaks else None,
        "peak_count": len(peaks),
        "first_peak_amplitude_mm": float(abs(peaks[0][1])) if peaks else None,
        "adjacent_same_sign_peak_decay_ratio": decay_ratio,
        "one_over_e_decay_time_s": one_e_time,
        "residual_displacement_0p5s_mm": float(disp[min(range(len(t)), key=lambda i: abs(t[i] - 0.5))]),
        "residual_displacement_1p0s_mm": float(disp[-1]),
        "maximum_node_speed_mm_s": float(np.max(speeds)),
        "maximum_absolute_volume_change_percent": float(np.max(np.abs(vols / REST_VOLUME - 1.0)) * 100.0),
        "has_nan_or_inf": not finite,
        "has_negative_tet_volume": bool(any(r["has_negative_tet_volume"] for r in rows)),
        "entered_sleep": "unavailable",
    }


def analyze_frequency(rows: list[dict]) -> dict:
    base = analyze_relaxation(rows)
    t = np.array([float(r["elapsed_s"]) for r in rows], dtype=float)
    disp = np.array([float(r["coupon_length_mm"]) - REST_LENGTH for r in rows], dtype=float)
    peaks = []
    for i in range(1, len(disp) - 1):
        if (disp[i] >= disp[i - 1] and disp[i] > disp[i + 1]) or (disp[i] <= disp[i - 1] and disp[i] < disp[i + 1]):
            peaks.append((float(t[i]), float(disp[i])))
    neg = [(a, b) for a, b in peaks if b < 0]
    pos = [(a, b) for a, b in peaks if b > 0]
    same = neg if len(neg) >= 2 else pos
    period = float(same[1][0] - same[0][0]) if len(same) >= 2 else None
    base.update(
        {
            "first_two_same_sign_peak_interval_s": period,
            "estimated_main_frequency_Hz": (1.0 / period) if period and period > 0 else None,
            "maximum_recovery_speed_mm_s": base["maximum_node_speed_mm_s"],
        }
    )
    return base


def run_relaxation_case(app, name: str, young: float, elasticity: float, settling: float, settling_threshold=None, analysis="relaxation"):
    from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

    case_dir = OUT / name
    case_dir.mkdir(parents=True, exist_ok=True)
    try:
        usd, helper_ok = make_stage(name, young, elasticity, settling, settling_threshold, include_plate=False)
        stage = open_stage(app, usd)
        timeline = configure(app)
        view = create_view(app)
        rest = flat_nodes(view.get_rest_nodal_positions())
        pos = rest.copy()
        pos[DYNAMIC_IDS, AXIS] -= INITIAL_COMPRESSION
        set_positions(view, pos)
        set_fixed_face_kinematic(view, pos)
        set_velocities(view, np.zeros_like(pos))

        callback_rows = []

        def cb(dt, context):
            callback_rows.append({"callback_index": len(callback_rows) + 1, "step_dt": float(dt), "simulation_time": float(SimulationManager.get_simulation_time())})

        cb_id = SimulationManager.register_callback(cb, event=SimulationEvent.PHYSICS_POST_STEP)
        rows = []
        start = float(SimulationManager.get_simulation_time())
        for i in range(501):
            rows.append(state_row(view, i, start))
            if not rows[-1]["all_positions_finite"] or not rows[-1]["all_velocities_finite"] or rows[-1]["has_negative_tet_volume"]:
                rows[-1]["case_stopped"] = True
                break
            if i < 500:
                step_exact(rows, callback_rows)
        SimulationManager.deregister_callback(cb_id)
        timeline.stop()
        write_csv(case_dir / "trajectory.csv", rows)
        write_csv(case_dir / "callback_step_log.csv", callback_rows)
        summary = analyze_frequency(rows) if analysis == "frequency" else analyze_relaxation(rows)
        summary.update(
            {
                "case": name,
                "usd": str(usd),
                "helper_ok": helper_ok,
                "youngsModulus_stage": young,
                "elasticityDamping": elasticity,
                "settlingDamping": settling,
                "settlingThreshold": settling_threshold,
                "axis": AXIS,
                "fixed_node_ids": FIXED_IDS,
                "dynamic_node_ids": DYNAMIC_IDS,
                "rest_length_mm": REST_LENGTH,
                "initial_compression_mm": INITIAL_COMPRESSION,
                "steps_recorded": len(rows),
                "callback_count": len(callback_rows),
                "exact_step_ok": len(callback_rows) == max(0, len(rows) - 1) and all(abs(float(r["step_dt"]) - DT) < 1e-9 for r in callback_rows),
                "result_valid": bool(not summary["has_nan_or_inf"] and not summary["has_negative_tet_volume"]),
            }
        )
        write_json(case_dir / "summary.json", summary)
        return summary
    except Exception as exc:
        err = {"case": name, "status": "failed", "error": str(exc), "traceback": traceback.format_exc(), "result_valid": False}
        write_json(case_dir / "error.json", err)
        return err


def material_readback(app):
    from pxr import Usd, UsdShade

    usd, helper_ok = make_stage("material_readback", 55.0, 0.1, 0.0, 0.0, include_plate=False)
    stage = open_stage(app, usd)
    mat_prim = stage.GetPrimAtPath(MAT_PATH)
    coupon = stage.GetPrimAtPath(COUPON)
    bound = None
    try:
        mat, _ = UsdShade.MaterialBindingAPI(coupon).ComputeBoundMaterial()
        bound = str(mat.GetPath()) if mat else None
    except Exception as exc:
        bound = f"error:{type(exc).__name__}: {exc}"
    readback = {
        "usd": str(usd),
        "helper_ok": helper_ok,
        "deformable_prim_path": COUPON,
        "material_binding_path": bound,
        "stage": {"metersPerUnit": MPU, "kilogramsPerUnit": 1.0},
        "usd_composed_attributes": {
            "density": attr_info(mat_prim, "omniphysics:density", lambda v: float(v) / (MPU**3)),
            "youngsModulus": attr_info(mat_prim, "omniphysics:youngsModulus", lambda v: float(v) * 1000.0),
            "poissonsRatio": attr_info(mat_prim, "omniphysics:poissonsRatio"),
            "elasticityDamping": attr_info(mat_prim, "physxDeformableMaterial:elasticityDamping"),
            "linearDamping": attr_info(coupon, "physxDeformableBody:linearDamping"),
            "settlingDamping": attr_info(coupon, "physxDeformableBody:settlingDamping"),
            "settlingThreshold": attr_info(coupon, "physxDeformableBody:settlingThreshold"),
            "sleepThreshold": attr_info(coupon, "physxDeformableBody:sleepThreshold"),
        },
        "runtime_material_view": {"available": False, "values": {}, "errors": []},
    }
    try:
        # Isaac Sim material view APIs have moved across releases; try the
        # current likely locations and record the exact failure if unavailable.
        candidates = [
            ("isaacsim.core.experimental.materials", "VolumeDeformableMaterial"),
            ("isaacsim.core.experimental.materials", "DeformableMaterial"),
            ("isaacsim.core.prims", "DeformableMaterialView"),
        ]
        for module_name, class_name in candidates:
            try:
                mod = __import__(module_name, fromlist=[class_name])
                cls = getattr(mod, class_name)
                obj = cls(MAT_PATH)
                vals = {}
                for meth in ("get_densities", "get_youngs_moduli", "get_poissons_ratios", "get_elasticity_dampings"):
                    if hasattr(obj, meth):
                        vals[meth] = arr(getattr(obj, meth)()).tolist()
                readback["runtime_material_view"] = {"available": True, "class": f"{module_name}.{class_name}", "values": vals, "errors": []}
                break
            except Exception as exc:
                readback["runtime_material_view"]["errors"].append(f"{module_name}.{class_name}: {type(exc).__name__}: {exc}")
    except Exception as exc:
        readback["runtime_material_view"]["errors"].append(f"outer: {type(exc).__name__}: {exc}")
    write_json(OUT / "material_readback.json", readback)
    return readback


def smoothstep5(u: float) -> tuple[float, float]:
    u = min(max(u, 0.0), 1.0)
    s = 10 * u**3 - 15 * u**4 + 6 * u**5
    ds = 30 * u**2 - 60 * u**3 + 30 * u**4
    return s, ds


def cube_corners(stage):
    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(PLATE)
    half = float(UsdGeom.Cube(prim).GetSizeAttr().Get() or 1.0) * 0.5
    local = np.array([[x, y, z] for x in (-half, half) for y in (-half, half) for z in (-half, half)], dtype=float)
    mat = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
    return np.asarray([[*mat.Transform(Gf.Vec3d(*p))] for p in local], dtype=float)


def set_plate_x(stage, x: float):
    from pxr import Gf

    prim = stage.GetPrimAtPath(PLATE)
    tr = prim.GetAttribute("xformOp:translate").Get()
    prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(float(x), float(tr[1]), float(tr[2])))


def slow_plate_trajectory(t: float):
    gap = 1.0
    comp = INITIAL_COMPRESSION
    if t < 0.5:
        s, ds = smoothstep5(t / 0.5)
        return -(gap * s), -(gap / 0.5) * ds, "approach"
    if t < 1.0:
        s, ds = smoothstep5((t - 0.5) / 0.5)
        return -(gap + comp * s), -(comp / 0.5) * ds, "compress"
    if t < 1.5:
        return -(gap + comp), 0.0, "hold"
    if t < 2.0:
        s, ds = smoothstep5((t - 1.5) / 0.5)
        return -(gap + comp) * (1 - s), ((gap + comp) / 0.5) * ds, "withdraw"
    return 0.0, 0.0, "recover"


def run_slow_compression(app):
    from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

    name = "slow_compression"
    case_dir = OUT / name
    case_dir.mkdir(parents=True, exist_ok=True)
    try:
        usd, helper_ok = make_stage(name, 55.0, 0.1, 0.0, 0.0, include_plate=True)
        stage = open_stage(app, usd)
        timeline = configure(app)
        view = create_view(app)
        rest = flat_nodes(view.get_rest_nodal_positions())
        set_positions(view, rest)
        set_fixed_face_kinematic(view, rest)
        set_velocities(view, np.zeros_like(rest))

        col0 = flat_nodes(view.get_collision_nodal_positions())
        plate_half = 2.5
        plate_x0 = float(np.max(col0[:, AXIS]) + 1.0 + plate_half)
        set_plate_x(stage, plate_x0)
        initial_corners = cube_corners(stage)

        callback_rows = []

        def cb(dt, context):
            callback_rows.append({"callback_index": len(callback_rows) + 1, "step_dt": float(dt), "simulation_time": float(SimulationManager.get_simulation_time())})

        cb_id = SimulationManager.register_callback(cb, event=SimulationEvent.PHYSICS_POST_STEP)
        rows = []
        start = float(SimulationManager.get_simulation_time())
        for i in range(1001):
            t = i * DT
            dx, vx, phase = slow_plate_trajectory(t)
            set_plate_x(stage, plate_x0 + dx)
            pos = flat_nodes(view.get_simulation_nodal_positions())
            vel = flat_nodes(view.get_simulation_nodal_velocities())
            corners = cube_corners(stage)
            fixed_mean = np.mean(pos[FIXED_IDS], axis=0)
            dyn_mean = np.mean(pos[DYNAMIC_IDS], axis=0)
            length = float(dyn_mean[AXIS] - fixed_mean[AXIS])
            volume, has_neg = total_signed_volume(pos)
            signed_gap = float(np.min(corners[:, AXIS]) - np.max(pos[:, AXIS]))
            rows.append(
                {
                    "physics_step": i,
                    "simulation_time_s": float(SimulationManager.get_simulation_time()),
                    "elapsed_s": float(SimulationManager.get_simulation_time()) - start,
                    "trajectory_phase": phase,
                    "plate_position": json.dumps([float(x) for x in np.mean(corners, axis=0)]),
                    "plate_axis_position_mm": float(np.mean(corners[:, AXIS])),
                    "plate_velocity": vx,
                    "collision_node_surface": float(np.max(pos[:, AXIS])),
                    "signed_gap": signed_gap,
                    "maximum_penetration": max(0.0, -signed_gap),
                    "coupon_length": length,
                    "engineering_strain": (length - REST_LENGTH) / REST_LENGTH,
                    "maximum_relative_node_displacement": float(np.max(np.linalg.norm(pos - REST_POINTS, axis=1))),
                    "maximum_node_speed": float(np.max(np.linalg.norm(vel, axis=1))),
                    "total_tet_volume": volume,
                    "volume_ratio_to_rest": volume / REST_VOLUME,
                    "has_negative_tet_volume": has_neg,
                    "all_finite": bool(np.all(np.isfinite(pos)) and np.all(np.isfinite(vel))),
                }
            )
            if (not rows[-1]["all_finite"]) or has_neg:
                rows[-1]["case_stopped"] = True
                break
            if i < 1000:
                step_exact(rows, callback_rows)
        SimulationManager.deregister_callback(cb_id)
        timeline.stop()
        write_csv(case_dir / "trajectory.csv", rows)
        write_csv(case_dir / "callback_step_log.csv", callback_rows)
        gaps = np.array([float(r["signed_gap"]) for r in rows], dtype=float)
        disp = np.array([float(r["coupon_length"]) - REST_LENGTH for r in rows], dtype=float)
        pen = np.array([float(r["maximum_penetration"]) for r in rows], dtype=float)
        deforms = np.array([float(r["maximum_relative_node_displacement"]) for r in rows], dtype=float)
        contact_start = next((r["physics_step"] for r in rows if float(r["signed_gap"]) <= 0.0), None)
        summary = {
            "case": name,
            "usd": str(usd),
            "helper_ok": helper_ok,
            "initial_signed_gap_mm": float(gaps[0]),
            "contact_start_step": contact_start,
            "contact_start_signed_gap_mm": float(rows[contact_start]["signed_gap"]) if contact_start is not None else None,
            "maximum_penetration_mm": float(np.max(pen)),
            "maximum_deformation_mm": float(np.max(deforms)),
            "minimum_length_displacement_mm": float(np.min(disp)),
            "residual_displacement_after_withdrawal_mm": float(disp[-1]),
            "negative_tet_volume": bool(any(r["has_negative_tet_volume"] for r in rows)),
            "all_finite": bool(all(r["all_finite"] for r in rows)),
            "exact_step_ok": len(callback_rows) == max(0, len(rows) - 1) and all(abs(float(r["step_dt"]) - DT) < 1e-9 for r in callback_rows),
            "effective_shape_change": bool(np.max(deforms) > 0.01),
            "no_full_penetration": bool(np.max(pen) < REST_LENGTH),
            "recovered_toward_rest": bool(abs(disp[-1]) < abs(np.min(disp))),
            "result_valid": bool(all(r["all_finite"] for r in rows) and not any(r["has_negative_tet_volume"] for r in rows)),
        }
        write_json(case_dir / "summary.json", summary)
        return summary
    except Exception as exc:
        err = {"case": name, "status": "failed", "error": str(exc), "traceback": traceback.format_exc(), "result_valid": False}
        write_json(case_dir / "error.json", err)
        return err


def field(row, key):
    val = row.get(key)
    return "" if val is None else val


def write_report(material, summaries):
    d0, d1, d2 = summaries.get("relaxation_D0", {}), summaries.get("relaxation_D1", {}), summaries.get("relaxation_D2", {})
    eh, et, ed = summaries.get("stiffness_E_half", {}), summaries.get("stiffness_E_target", {}), summaries.get("stiffness_E_double", {})
    slow = summaries.get("slow_compression", {})
    freqs = [eh.get("estimated_main_frequency_Hz"), et.get("estimated_main_frequency_Hz"), ed.get("estimated_main_frequency_Hz")]
    mono = all(isinstance(x, (int, float)) for x in freqs) and freqs[0] < freqs[1] < freqs[2]
    lines = [
        "# v5i Ecoflex Material and Damping Validation",
        "",
        "## Scope",
        "",
        "Official H00-style coupon only. Full finger, attachment, theta2, torque, -30 deg bending, friction scans, solver scans, and formal rendering were not run.",
        "",
        "## Material Readback",
        "",
    ]
    attrs = material.get("usd_composed_attributes", {})
    for key in ("density", "youngsModulus", "poissonsRatio", "elasticityDamping", "linearDamping", "settlingDamping", "settlingThreshold", "sleepThreshold"):
        a = attrs.get(key, {})
        lines.append(f"- {key}: stage=`{a.get('stage_value')}`, SI=`{a.get('si_value')}`, authored=`{a.get('is_authored')}`.")
    lines += [
        f"- Material binding path: `{material.get('material_binding_path')}`.",
        f"- Runtime material view: `{material.get('runtime_material_view')}`.",
        "",
        "## Relaxation",
        "",
        f"- D0 residual 1.0 s: `{d0.get('residual_displacement_1p0s_mm')}` mm, peak count: `{d0.get('peak_count')}`, max speed: `{d0.get('maximum_node_speed_mm_s')}` mm/s.",
        f"- D1 residual 1.0 s: `{d1.get('residual_displacement_1p0s_mm')}` mm, decay ratio: `{d1.get('adjacent_same_sign_peak_decay_ratio')}`, max speed: `{d1.get('maximum_node_speed_mm_s')}` mm/s.",
        f"- D2 residual 1.0 s: `{d2.get('residual_displacement_1p0s_mm')}` mm, decay ratio: `{d2.get('adjacent_same_sign_peak_decay_ratio')}`, max speed: `{d2.get('maximum_node_speed_mm_s')}` mm/s.",
        "",
        "## Young's Modulus Sensitivity",
        "",
        f"- E_half estimated frequency: `{eh.get('estimated_main_frequency_Hz')}` Hz.",
        f"- E_target estimated frequency: `{et.get('estimated_main_frequency_Hz')}` Hz.",
        f"- E_double estimated frequency: `{ed.get('estimated_main_frequency_Hz')}` Hz.",
        f"- Frequency monotonic with E: `{mono}`.",
        "",
        "## Volume",
        "",
        f"- Max volume change D0/D1/D2 percent: `{d0.get('maximum_absolute_volume_change_percent')}` / `{d1.get('maximum_absolute_volume_change_percent')}` / `{d2.get('maximum_absolute_volume_change_percent')}`.",
        f"- Negative Tet volume any case: `{any(s.get('has_negative_tet_volume') or s.get('negative_tet_volume') for s in summaries.values())}`.",
        "",
        "## Slow Compression",
        "",
        f"- Effective shape change: `{slow.get('effective_shape_change')}`.",
        f"- Contact start signed gap: `{slow.get('contact_start_signed_gap_mm')}` mm.",
        f"- Maximum penetration: `{slow.get('maximum_penetration_mm')}` mm.",
        f"- Residual displacement after withdrawal: `{slow.get('residual_displacement_after_withdrawal_mm')}` mm.",
        f"- Recovered toward rest: `{slow.get('recovered_toward_rest')}`.",
        "",
        "## Interpretation Boundary",
        "",
        "These results are qualitative checks of authoring, readback, damping separation, E sensitivity, finite volume behavior, and slow-contact stability. They do not quantitatively validate real Ecoflex E, real viscoelastic damping, calibrated contact force, or suitability of a 5-Tet mesh for formal full-finger quantitative analysis.",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")


def main():
    app = SimulationApp({"headless": True})
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        material = material_readback(app)
        cases = [
            ("relaxation_D0", 55.0, 0.0, 0.0, 0.0, "relaxation"),
            ("relaxation_D1", 55.0, 0.1, 0.0, 0.0, "relaxation"),
            ("relaxation_D2", 55.0, 0.1, 10.0, None, "relaxation"),
            ("stiffness_E_half", 27.5, 0.0, 0.0, 0.0, "frequency"),
            ("stiffness_E_target", 55.0, 0.0, 0.0, 0.0, "frequency"),
            ("stiffness_E_double", 110.0, 0.0, 0.0, 0.0, "frequency"),
        ]
        summaries = {}
        for case in cases:
            name, young, elasticity, settling, threshold, analysis = case
            summaries[name] = run_relaxation_case(app, name, young, elasticity, settling, threshold, analysis=analysis)
        if all(summaries[k].get("result_valid") for k in ("relaxation_D0", "relaxation_D1", "relaxation_D2")):
            summaries["slow_compression"] = run_slow_compression(app)
        else:
            summaries["slow_compression"] = run_slow_compression(app)

        rows = []
        for name, summary in summaries.items():
            row = {"case": name}
            for key in (
                "youngsModulus_stage",
                "elasticityDamping",
                "settlingDamping",
                "first_equilibrium_crossing_time_s",
                "estimated_main_frequency_Hz",
                "residual_displacement_0p5s_mm",
                "residual_displacement_1p0s_mm",
                "maximum_node_speed_mm_s",
                "maximum_absolute_volume_change_percent",
                "has_negative_tet_volume",
                "maximum_penetration_mm",
                "residual_displacement_after_withdrawal_mm",
                "result_valid",
            ):
                row[key] = summary.get(key)
            rows.append(row)
        write_csv(OUT / "comparison.csv", rows)
        write_json(OUT / "final_summary.json", {"material_readback": material, "case_summaries": summaries, "final_report": str(OUT / "final_report.md")})
        write_report(material, summaries)
        print(json.dumps({"status": "completed", "case_summaries": summaries, "final_report": str(OUT / "final_report.md")}, indent=2, default=str), flush=True)
    except Exception as exc:
        err = {"status": "failed", "error": str(exc), "traceback": traceback.format_exc(), "final_report": str(OUT / "final_report.md")}
        write_json(OUT / "error.json", err)
        (OUT / "final_report.md").write_text("# v5i Ecoflex Material and Damping Validation\n\nFailed:\n\n```text\n" + traceback.format_exc() + "\n```\n")
        print(json.dumps(err, indent=2), flush=True)
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
