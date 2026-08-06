#!/usr/bin/env python3
"""Validate exact physics stepping and free translation for the coupon deformable.

Scope: coupon-only Volume Deformable, gravity=0, no plate/contact/attachment,
no full finger/articulation/torque/friction/solver scan/render animation.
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
OUT = PROJECT / "results/validated/runtime_validation_v5e_exact_steps"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
DT = 0.002
TPS = 500
MPU = 0.001
SIZE_M = (0.03, 0.01, 0.01)
TETS_ORIGINAL = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]

DAMPING_ATTRS = [
    "physxDeformableBody:linearDamping",
    "physxDeformableBody:settlingDamping",
    "physxDeformableBody:settlingThreshold",
    "physxDeformableBody:sleepThreshold",
    "physxDeformableBody:maxLinearVelocity",
    "physxDeformableBody:disableGravity",
    "omniphysics:startsAsleep",
    "omniphysics:kinematicEnabled",
    "physxDeformableMaterial:elasticityDamping",
    "vertexVelocityDamping",
    "sleepDamping",
    "dampingScale",
    "simulationVelocities",
]


def ensure_api_schema_name(prim, schema_name: str) -> None:
    from pxr import Sdf

    try:
        if schema_name in prim.GetAppliedSchemas():
            return
    except Exception:
        pass
    existing = []
    try:
        existing = list(prim.GetAppliedSchemas())
    except Exception:
        pass
    if schema_name not in existing:
        existing.append(schema_name)
    prim.SetMetadata("apiSchemas", Sdf.TokenListOp.Create(prependedItems=existing))


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str))


def write_csv(path: Path, rows: list[dict], fieldnames: list[str] | None = None) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if fieldnames is None:
        fieldnames = []
        for row in rows:
            for key in row:
                if key not in fieldnames:
                    fieldnames.append(key)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def points_stage(gap_mm=1.0) -> np.ndarray:
    lx, ly, lz = [v * 1000.0 for v in SIZE_M]
    return np.array(
        [
            (0, gap_mm, 0),
            (lx, gap_mm, 0),
            (lx, gap_mm + ly, 0),
            (0, gap_mm + ly, 0),
            (0, gap_mm, lz),
            (lx, gap_mm, lz),
            (lx, gap_mm + ly, lz),
            (0, gap_mm + ly, lz),
        ],
        dtype=float,
    )


def signed_tet_volume(points, tet) -> float:
    p0, p1, p2, p3 = [points[i] for i in tet]
    return float(np.dot(p1 - p0, np.cross(p2 - p0, p3 - p0)) / 6.0)


def repair_tets(points, tets):
    out, inverted = [], []
    for i, tet in enumerate(tets):
        if signed_tet_volume(points, tet) < 0:
            t = list(tet)
            t[0], t[1] = t[1], t[0]
            out.append(tuple(t))
            inverted.append(i)
        else:
            out.append(tet)
    return out, inverted


def make_stage(name: str, zero_damping: bool = False):
    from omni.physx.scripts import deformableUtils
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    usd = USD_DIR / f"{name}.usd"
    stage = Usd.Stage.CreateNew(str(usd))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, MPU)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(TPS)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr().Set(TPS)

    mat_path = "/World/Materials/Ecoflex_v5e"
    deformableUtils.add_deformable_material(
        stage,
        mat_path,
        density=1.04e-6,
        static_friction=0.0,
        dynamic_friction=0.0,
        youngs_modulus=55.0,
        poissons_ratio=0.42,
    )
    mat_prim = stage.GetPrimAtPath(mat_path)
    mat_prim.CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(0.0 if zero_damping else 0.1)

    pts = points_stage(1.0)
    repaired, inverted = repair_tets(pts, TETS_ORIGINAL)
    tet = UsdGeom.TetMesh.Define(stage, "/World/Coupon")
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in pts])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in repaired])
    ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path("/World/Coupon"))
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(mat_prim))
    ensure_api_schema_name(tet.GetPrim(), "PhysxBaseDeformableBodyAPI")
    if zero_damping:
        for attr in [
            "physxDeformableBody:linearDamping",
            "physxDeformableBody:settlingDamping",
            "physxDeformableBody:settlingThreshold",
            "physxDeformableBody:sleepThreshold",
        ]:
            tet.GetPrim().CreateAttribute(attr, Sdf.ValueTypeNames.Float).Set(0.0)
        tet.GetPrim().CreateAttribute("physxDeformableBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
        tet.GetPrim().CreateAttribute("omniphysics:startsAsleep", Sdf.ValueTypeNames.Bool).Set(False)
        tet.GetPrim().CreateAttribute("omniphysics:kinematicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    stage.GetRootLayer().Save()
    return usd, ok, inverted


def to_numpy(value):
    if value is None:
        return None
    if isinstance(value, (tuple, list)):
        value = value[0]
    if hasattr(value, "numpy"):
        return np.asarray(value.numpy())
    try:
        import warp as wp

        return np.asarray(wp.to_torch(value).cpu().numpy())
    except Exception:
        return np.asarray(value)


def flat_nodes(value) -> np.ndarray | None:
    arr = to_numpy(value)
    if arr is None:
        return None
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=float).reshape(-1, 3)


def create_view(pattern="/World/Coupon", app=None, retries=30):
    import omni.physics.tensors as tensors
    import omni.usd

    ctx = omni.usd.get_context()
    stage_id = ctx.get_stage_id()
    last_error = None
    for _ in range(retries):
        try:
            sim_view = tensors.create_simulation_view("warp", stage_id=stage_id)
            try:
                sim_view.set_subspace_roots("/")
            except Exception:
                pass
            body_view = sim_view.create_volume_deformable_body_view(pattern)
            if int(getattr(body_view, "count", 0)) == 1 and (not hasattr(body_view, "check") or body_view.check()):
                return sim_view, body_view
            last_error = f"empty view count={getattr(body_view, 'count', None)}"
        except Exception as exc:
            last_error = f"{type(exc).__name__}: {exc}"
        if app is not None:
            app.update()
    raise RuntimeError(f"failed to create low-level VolumeDeformableBodyView: {last_error}")


def set_positions(view, pts):
    import warp as wp

    indices = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    data = wp.array(np.asarray(pts, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda")
    view.set_simulation_nodal_positions(data, indices)


def set_velocities(view, vel):
    import warp as wp

    indices = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    data = wp.array(np.asarray(vel, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda")
    view.set_simulation_nodal_velocities(data, indices)


def set_all_dynamic(view):
    import warp as wp

    pos = flat_nodes(view.get_simulation_nodal_positions())
    targets = np.zeros((1, len(pos), 4), dtype=np.float32)
    targets[0, :, :3] = pos.astype(np.float32)
    targets[0, :, 3] = 1.0
    indices = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_kinematic_targets(wp.array(targets, dtype=wp.float32, device="cuda"), indices)


def dynamic_counts(view):
    kin = to_numpy(view.get_simulation_nodal_kinematic_targets()).reshape(-1, 4)
    dyn = int(np.count_nonzero(kin[:, 3] > 0.5))
    return dyn, int(len(kin) - dyn)


def timeline_time(timeline):
    for name in ["get_current_time", "get_current_time_code"]:
        if hasattr(timeline, name):
            try:
                return float(getattr(timeline, name)())
            except Exception:
                pass
    return math.nan


def source_layer(attr):
    try:
        stack = attr.GetPropertyStack()
        if stack:
            return stack[0].layer.identifier
    except Exception:
        pass
    return ""


def read_damping(stage, label: str) -> list[dict]:
    rows = []
    prims = [stage.GetPrimAtPath("/World/Coupon"), stage.GetPrimAtPath("/World/Materials/Ecoflex_v5e")]
    for attr_name in DAMPING_ATTRS:
        for prim in prims:
            if not prim or not prim.IsValid():
                continue
            attr = prim.GetAttribute(attr_name)
            authored = bool(attr and attr.HasAuthoredValueOpinion())
            fallback = None
            effective = None
            src = ""
            if attr:
                try:
                    effective = attr.Get()
                except Exception:
                    effective = "get_failed"
                try:
                    fallback = attr.GetMetadata("fallback")
                except Exception:
                    fallback = None
                src = source_layer(attr)
            rows.append(
                {
                    "case": label,
                    "attribute": attr_name,
                    "prim_path": str(prim.GetPath()),
                    "is_authored": authored,
                    "raw_value": effective if authored else "",
                    "fallback_value": fallback,
                    "effective_value": effective,
                    "source_layer": src,
                }
            )
    return rows


def configure_simulation(stage, app, old_tick=False):
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager

    physx_scene = PhysxScene("/World/PhysicsScene")
    if hasattr(physx_scene, "set_steps_per_second"):
        physx_scene.set_steps_per_second(TPS)
    else:
        physx_scene.set_dt(DT)
    SimulationManager.set_backend("warp")
    SimulationManager.set_device("cuda:0")
    SimulationManager.set_default_physics_scene("/World/PhysicsScene")
    SimulationManager.setup_simulation(dt=DT, device="cuda:0")
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    # This warm-up app.update is outside the measured exact-step loop.
    app.update()
    return timeline


def open_stage(app, usd):
    import omni.usd

    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd))
    for _ in range(10):
        app.update()
    return ctx.get_stage()


def audit_old_outer_loop(app):
    import omni.timeline
    from isaacsim.core.simulation_manager import SimulationManager

    usd, _, _ = make_stage("coupon_v5e_outer_loop_audit", zero_damping=False)
    stage = open_stage(app, usd)
    timeline = configure_simulation(stage, app, old_tick=True)
    _, view = create_view(app=app)
    set_all_dynamic(view)
    rows = []
    for i in range(5):
        step_before = int(SimulationManager.get_num_physics_steps())
        sim_before = float(SimulationManager.get_simulation_time())
        tl_before = timeline_time(timeline)
        app.update()
        step_after = int(SimulationManager.get_num_physics_steps())
        sim_after = float(SimulationManager.get_simulation_time())
        tl_after = timeline_time(timeline)
        rows.append(
            {
                "outer_iteration": i,
                "physics_step_count_before": step_before,
                "physics_step_count_after": step_after,
                "physics_steps_advanced": step_after - step_before,
                "simulation_time_before": sim_before,
                "simulation_time_after": sim_after,
                "simulation_time_advanced": sim_after - sim_before,
                "timeline_time_before": tl_before,
                "timeline_time_after": tl_after,
                "timeline_time_advanced": tl_after - tl_before,
            }
        )
    timeline.stop()
    return rows


def fit_damping(times, velocities):
    t = np.asarray(times, dtype=float)
    v = np.abs(np.asarray(velocities, dtype=float))
    mask = np.isfinite(t) & np.isfinite(v) & (v > 1e-9)
    if np.count_nonzero(mask) < 2:
        return math.nan
    coeff = np.polyfit(t[mask] - t[mask][0], np.log(v[mask]), 1)
    return float(-coeff[0])


def run_case(app, label: str, zero_damping: bool, raw_velocity: float, output_csv: Path):
    import omni.timeline
    from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

    usd, _, _ = make_stage(f"coupon_v5e_{label}", zero_damping=zero_damping)
    stage = open_stage(app, usd)
    damping_rows = read_damping(stage, label)
    timeline = configure_simulation(stage, app)
    callback_log = []

    def post_step_cb(step_dt, context):
        callback_log.append(
            {
                "case": label,
                "callback_index": len(callback_log) + 1,
                "step_dt": float(step_dt),
                "simulation_time": float(SimulationManager.get_simulation_time()),
                "physics_step_count": int(SimulationManager.get_num_physics_steps()),
            }
        )

    cb_id = SimulationManager.register_callback(post_step_cb, event=SimulationEvent.PHYSICS_POST_STEP)
    _, view = create_view(app=app)
    set_all_dynamic(view)
    rest = flat_nodes(view.get_rest_nodal_positions())
    set_positions(view, rest)
    set_all_dynamic(view)
    zero = np.zeros_like(rest)
    set_velocities(view, zero)
    dyn_count, kin_count = dynamic_counts(view)
    velocity = np.zeros_like(rest)
    velocity[:, 1] = raw_velocity
    set_velocities(view, velocity)
    immediate_vel = flat_nodes(view.get_simulation_nodal_velocities())
    initial_pos = flat_nodes(view.get_simulation_nodal_positions()).copy()
    rows = []
    start_step = int(SimulationManager.get_num_physics_steps())
    start_time = float(SimulationManager.get_simulation_time())
    step_callback_count = 0

    for i in range(10):
        before_step = int(SimulationManager.get_num_physics_steps())
        before_time = float(SimulationManager.get_simulation_time())

        def local_step_cb(step, steps):
            nonlocal step_callback_count
            step_callback_count += 1

        SimulationManager.step(steps=1, callback=local_step_cb, update_fabric=False)
        pos = flat_nodes(view.get_simulation_nodal_positions())
        vel = flat_nodes(view.get_simulation_nodal_velocities())
        after_step = int(SimulationManager.get_num_physics_steps())
        after_time = float(SimulationManager.get_simulation_time())
        com_y = float(np.mean(pos[:, 1]))
        rows.append(
            {
                "case": label,
                "physics_step_index": i + 1,
                "authoritative_simulation_time": after_time,
                "physics_step_count_before": before_step,
                "physics_step_count_after": after_step,
                "physics_steps_advanced": after_step - before_step,
                "simulation_time_before": before_time,
                "simulation_time_after": after_time,
                "simulation_time_advanced": after_time - before_time,
                "COM_y_mm": com_y,
                "delta_COM_y_mm": com_y - float(np.mean(initial_pos[:, 1])),
                "mean_velocity_y_stage_s": float(np.mean(vel[:, 1])),
                "mean_velocity_y_m_s": float(np.mean(vel[:, 1]) * MPU),
                "max_relative_shape_change_mm": float(np.max(np.linalg.norm((pos - np.mean(pos, axis=0)) - (initial_pos - np.mean(initial_pos, axis=0)), axis=1))),
                "dynamic_node_count": dyn_count,
                "kinematic_node_count": kin_count,
                "all_positions_finite": bool(np.all(np.isfinite(pos))),
                "all_velocities_finite": bool(np.all(np.isfinite(vel))),
                "immediate_readback_velocity_y_stage_s": float(np.mean(immediate_vel[:, 1])),
            }
        )
    SimulationManager.deregister_callback(cb_id)
    timeline.stop()
    write_csv(output_csv, rows)
    return {
        "rows": rows,
        "damping_rows": damping_rows,
        "callback_rows": callback_log,
        "step_callback_count": step_callback_count,
        "post_step_callback_count": len(callback_log),
        "start_time": start_time,
        "end_time": rows[-1]["authoritative_simulation_time"] if rows else start_time,
        "start_step": start_step,
        "end_step": rows[-1]["physics_step_count_after"] if rows else start_step,
        "effective_damping": fit_damping([r["authoritative_simulation_time"] for r in rows], [r["mean_velocity_y_stage_s"] for r in rows]),
        "final_displacement": rows[-1]["delta_COM_y_mm"] if rows else math.nan,
        "final_velocity": rows[-1]["mean_velocity_y_stage_s"] if rows else math.nan,
        "dynamic_node_count": dyn_count,
        "kinematic_node_count": kin_count,
    }


def main():
    app = SimulationApp({"headless": True})
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        old_rows = audit_old_outer_loop(app)
        write_csv(OUT / "outer_loop_step_audit.csv", old_rows)

        current = run_case(app, "current_damping_case", False, -50.0, OUT / "current_damping_case.csv")
        zero = run_case(app, "zero_damping_case", True, -50.0, OUT / "zero_damping_case.csv")
        small = None
        zero_pass = (
            abs(zero["final_displacement"] - (-1.0)) <= 0.05
            and abs(zero["final_velocity"] - (-50.0)) <= 2.5
            and zero["post_step_callback_count"] == 10
            and abs((zero["end_time"] - zero["start_time"]) - 0.020) <= 1e-6
        )
        if zero_pass:
            small = run_case(app, "zero_damping_small_velocity_case", True, -0.05, OUT / "zero_damping_small_velocity_case.csv")

        damping_rows = current["damping_rows"] + zero["damping_rows"] + ([] if small is None else small["damping_rows"])
        write_csv(OUT / "damping_readback.csv", damping_rows)
        write_json(OUT / "damping_readback.json", damping_rows)
        callback_rows = current["callback_rows"] + zero["callback_rows"] + ([] if small is None else small["callback_rows"])
        write_csv(OUT / "callback_step_log.csv", callback_rows)

        old_avg_steps = float(np.mean([r["physics_steps_advanced"] for r in old_rows])) if old_rows else math.nan
        old_total_time = float(sum(r["simulation_time_advanced"] for r in old_rows[:5]))
        displacement_ratio = None
        small_disp = None
        if small is not None:
            small_disp = small["final_displacement"]
            displacement_ratio = zero["final_displacement"] / small_disp if abs(small_disp) > 1e-12 else math.inf

        report = {
            "old_tick_function": "app.update() / simulation_app.update() in scripts/calibrate_coupon_runtime_state_v5d.py",
            "old_tick_avg_physics_steps": old_avg_steps,
            "old_5_tick_simulation_time": old_total_time,
            "old_10_tick_estimated_simulation_time": old_total_time * 2.0,
            "linearDamping_readback": [r for r in damping_rows if r["attribute"] == "physxDeformableBody:linearDamping"],
            "settlingDamping_readback": [r for r in damping_rows if r["attribute"] == "physxDeformableBody:settlingDamping"],
            "settlingThreshold_readback": [r for r in damping_rows if r["attribute"] == "physxDeformableBody:settlingThreshold"],
            "sleepThreshold_readback": [r for r in damping_rows if r["attribute"] == "physxDeformableBody:sleepThreshold"],
            "elasticityDamping_readback": [r for r in damping_rows if r["attribute"] == "physxDeformableMaterial:elasticityDamping"],
            "current_case_effective_damping": current["effective_damping"],
            "zero_damping_10step_displacement_mm": zero["final_displacement"],
            "zero_damping_final_velocity_stage_s": zero["final_velocity"],
            "zero_damping_post_step_callback_count": zero["post_step_callback_count"],
            "zero_damping_step_callback_count": zero["step_callback_count"],
            "zero_damping_simulation_time_delta": zero["end_time"] - zero["start_time"],
            "raw_minus_0p05_10step_displacement_mm": small_disp,
            "displacement_ratio_zero50_to_zero0p05": displacement_ratio,
            "free_translation_pass": bool(zero_pass and (small is not None) and abs(displacement_ratio - 1000.0) <= 100.0),
            "final_report": str(OUT / "final_report.md"),
        }
        lines = [
            "# v5e Exact Physics Step Validation",
            "",
            f"- v5d old tick function: `{report['old_tick_function']}`.",
            f"- Old tick average physics steps: `{report['old_tick_avg_physics_steps']}`.",
            f"- Old 10 tick estimated simulation time: `{report['old_10_tick_estimated_simulation_time']}` s.",
            f"- Current damping effective c: `{report['current_case_effective_damping']}` 1/s.",
            f"- Zero damping 10-step displacement: `{report['zero_damping_10step_displacement_mm']}` mm.",
            f"- Zero damping final velocity: `{report['zero_damping_final_velocity_stage_s']}` stage_units/s.",
            f"- Zero damping post-step callback count: `{report['zero_damping_post_step_callback_count']}`.",
            f"- Zero damping simulation time delta: `{report['zero_damping_simulation_time_delta']}` s.",
            f"- raw=-0.05 10-step displacement: `{report['raw_minus_0p05_10step_displacement_mm']}` mm.",
            f"- Displacement ratio: `{report['displacement_ratio_zero50_to_zero0p05']}`.",
            f"- Free translation pass: `{report['free_translation_pass']}`.",
        ]
        (OUT / "final_report.md").write_text("\n".join(lines) + "\n")
        write_json(OUT / "final_summary.json", report)
        print(json.dumps(report, indent=2, default=str))
    except Exception as exc:
        OUT.mkdir(parents=True, exist_ok=True)
        err = {"status": "failed", "error": str(exc), "traceback": traceback.format_exc()}
        write_json(OUT / "error.json", err)
        print(json.dumps(err, indent=2), flush=True)
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
