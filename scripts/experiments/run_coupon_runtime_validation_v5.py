#!/usr/bin/env python3
"""Runtime U1/U2 coupon validation with rigid plates and ContactSensor.

This script intentionally does not load the full finger, does not create any
deformable attachment, and does not use kinematic deformable nodes. It creates a
single TetMesh volume deformable coupon and simple kinematic box plates.
"""

from __future__ import annotations

import csv
import json
import math
import os
import sys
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
SIZE_M = (0.03, 0.01, 0.01)
EXPECTED_VOLUME_M3 = 3.0e-6
EXPECTED_MASS_KG = 0.00312
EXPECTED_WEIGHT_N = 0.0306072
TETS = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]


@dataclass(frozen=True)
class UnitCase:
    name: str
    meters_per_unit: float
    density: float
    youngs: float
    gravity: float
    scale_to_stage: float


CASES = [
    UnitCase("U1", 0.001, 1.04e-6, 55.0, 9810.0, 1000.0),
    UnitCase("U2", 1.0, 1040.0, 55000.0, 9.81, 1.0),
]


def stage_points(case: UnitCase, y_offset_stage: float) -> list[tuple[float, float, float]]:
    lx, ly, lz = [v * case.scale_to_stage for v in SIZE_M]
    return [
        (0, y_offset_stage, 0),
        (lx, y_offset_stage, 0),
        (lx, y_offset_stage + ly, 0),
        (0, y_offset_stage + ly, 0),
        (0, y_offset_stage, lz),
        (lx, y_offset_stage, lz),
        (lx, y_offset_stage + ly, lz),
        (0, y_offset_stage + ly, lz),
    ]


def vec_to_list(value):
    if value is None:
        return None
    return [float(value[i]) for i in range(len(value))]


def array_to_numpy(value):
    import numpy as np

    if value is None:
        return None
    if hasattr(value, "numpy"):
        return np.asarray(value.numpy(), dtype=float)
    try:
        import warp as wp

        return np.asarray(wp.to_torch(value).cpu().numpy(), dtype=float)
    except Exception:
        return np.asarray(value, dtype=float)


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str))


def create_box(stage, path: str, center, size, mass=1.0, kinematic=True):
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddScaleOp().Set(Gf.Vec3d(float(size[0]), float(size[1]), float(size[2])))
    cube.AddTranslateOp().Set(Gf.Vec3d(float(center[0]), float(center[1]), float(center[2])))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    rb = UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
    rb.CreateRigidBodyEnabledAttr(True)
    PhysxSchema.PhysxRigidBodyAPI.Apply(cube.GetPrim())
    rb.CreateKinematicEnabledAttr(bool(kinematic))
    mass_api = UsdPhysics.MassAPI.Apply(cube.GetPrim())
    mass_api.CreateMassAttr(float(mass))
    return cube


def make_coupon_stage(case: UnitCase, mode: str):
    from omni.physx.scripts import deformableUtils
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    path = USD_DIR / f"runtime_validation_v5_{case.name}_{mode}.usd"
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, case.meters_per_unit)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(TPS)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(case.gravity)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr().Set(TPS)

    material_path = "/World/Materials/Ecoflex_v5"
    deformableUtils.add_deformable_material(
        stage,
        material_path,
        density=case.density,
        static_friction=0.0,
        dynamic_friction=0.0,
        youngs_modulus=case.youngs,
        poissons_ratio=0.42,
    )
    mat_prim = stage.GetPrimAtPath(material_path)
    mat_prim.CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(0.1)

    gap = 0.0002 * case.scale_to_stage
    plate_thickness = 0.002 * case.scale_to_stage
    lx, ly, lz = [v * case.scale_to_stage for v in SIZE_M]
    bottom_center = (lx * 0.5, -plate_thickness * 0.5, lz * 0.5)
    top_center = (lx * 0.5, gap + ly + 0.05 * case.scale_to_stage, lz * 0.5)
    plate_size = (lx * 1.4, plate_thickness, lz * 1.4)
    create_box(stage, "/World/bottom_plate", bottom_center, plate_size, mass=1.0, kinematic=True)
    create_box(stage, "/World/top_plate", top_center, plate_size, mass=1.0, kinematic=True)

    tet = UsdGeom.TetMesh.Define(stage, "/World/Coupon")
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in stage_points(case, gap)])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in TETS])
    ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path("/World/Coupon"))
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(mat_prim))
    tet.GetPrim().CreateAttribute("userProperties:v5SingleVolumeDeformable", Sdf.ValueTypeNames.Bool).Set(True)
    stage.GetRootLayer().Save()
    return path, bool(ok), {"gap_stage": gap, "gap_m": gap * case.meters_per_unit, "plate_thickness_stage": plate_thickness}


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


def raw_contacts(sensor):
    out = []
    for c in sensor.get_raw_data():
        body0 = str(c.get("body0"))
        body1 = str(c.get("body1"))
        try:
            from pxr import PhysicsSchemaTools

            body0 = str(PhysicsSchemaTools.intToSdfPath(int(c["body0"])))
            body1 = str(PhysicsSchemaTools.intToSdfPath(int(c["body1"])))
        except Exception:
            pass
        def d3(name):
            v = c.get(name, {})
            if isinstance(v, dict):
                return [float(v.get("x", 0.0)), float(v.get("y", 0.0)), float(v.get("z", 0.0))]
            return vec_to_list(v)
        out.append(
            {
                "body0": body0,
                "body1": body1,
                "position": d3("position"),
                "normal": d3("normal"),
                "impulse": d3("impulse"),
                "time": float(c.get("time", math.nan)),
                "dt": float(c.get("dt", math.nan)),
            }
        )
    return out


def force_from_raw(raw) -> float:
    import numpy as np

    total = np.zeros(3)
    dt = None
    for c in raw:
        if c["impulse"] is not None:
            total += np.asarray(c["impulse"], dtype=float)
        if c["dt"] and math.isfinite(c["dt"]) and c["dt"] > 0:
            dt = c["dt"]
    if not dt:
        return 0.0
    return float(np.linalg.norm(total) / dt)


def run_gravity_case(app, case: UnitCase):
    import numpy as np
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.sensors.experimental.physics import Contact, ContactSensor

    out_dir = OUT / f"{case.name}_gravity_support"
    out_dir.mkdir(parents=True, exist_ok=True)
    usd_path, deformable_ok, setup = make_coupon_stage(case, "gravity")
    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd_path))
    for _ in range(30):
        app.update()
    timing = configure_timing()
    if abs(timing["runtime_dt"] - DT) / DT > 0.01:
        raise RuntimeError(f"runtime dt mismatch: {timing}")

    bottom = ContactSensor(Contact.create("/World/bottom_plate/contact_sensor", min_threshold=0, max_threshold=1000, radius=-1))
    top = ContactSensor(Contact.create("/World/top_plate/contact_sensor", min_threshold=0, max_threshold=1000, radius=-1))
    bottom.add_raw_contact_data_to_frame()
    top.add_raw_contact_data_to_frame()
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    rows = []
    raw_rows = []
    stable_window = []
    stable_start = None
    nodal_runtime_status = "unavailable_cpu_tensor_view_getSimulationNodalPositions_not_implemented"
    for _ in range(int(4.0 / DT)):
        app.update()
        step = int(SimulationManager.get_num_physics_steps())
        sim_t = step * timing["runtime_dt"]
        bdata = bottom.get_data()
        tdata = top.get_data()
        braw = raw_contacts(bottom)
        traw = raw_contacts(top)
        finite = "unavailable"
        com = np.array([math.nan, math.nan, math.nan])
        max_speed_stage = math.nan
        max_disp_stage = math.nan
        raw_force_stage = force_from_raw(braw)
        force_raw = float(bdata.get("force", 0.0) or 0.0)
        force_si_assume_stage = force_raw * case.meters_per_unit
        raw_force_si_assume_stage = raw_force_stage * case.meters_per_unit
        rows.append(
            {
                "simulation_time": sim_t,
                "physics_step": step,
                "sensor_valid": bool(bdata.get("time", 0.0) or bdata.get("physics_step", 0.0)),
                "bottom_in_contact": bool(bdata.get("in_contact", False)),
                "bottom_force_raw": force_raw,
                "bottom_force_si_if_stage": force_si_assume_stage,
                "bottom_raw_impulse_over_dt": raw_force_stage,
                "bottom_raw_impulse_over_dt_si_if_stage": raw_force_si_assume_stage,
                "bottom_number_of_contacts": int(bdata.get("number_of_contacts", 0) or 0),
                "top_in_contact": bool(tdata.get("in_contact", False)),
                "top_force_raw": float(tdata.get("force", 0.0) or 0.0),
                "top_number_of_contacts": int(tdata.get("number_of_contacts", 0) or 0),
                "coupon_com_y_stage": float(com[1]),
                "coupon_max_node_speed_stage_s": max_speed_stage,
                "coupon_max_node_displacement_stage": max_disp_stage,
                "all_nodes_finite": finite,
                "nodal_runtime_status": nodal_runtime_status,
            }
        )
        for tag, contacts in (("bottom", braw), ("top", traw)):
            for c in contacts:
                c = dict(c)
                c["sensor"] = tag
                c["simulation_time"] = sim_t
                raw_rows.append(c)
        stable_window.append(rows[-1])
        stable_window = stable_window[-int(1.0 / DT) :]
        if len(stable_window) == int(1.0 / DT):
            speeds = [r["coupon_max_node_speed_stage_s"] * case.meters_per_unit for r in stable_window]
            forces = [r["bottom_force_raw"] for r in stable_window]
            if np.nanmax(np.abs(speeds)) < 0.02:
                mean_f = float(np.nanmean(forces))
                std_f = float(np.nanstd(forces))
                if abs(mean_f) > 1e-12 and std_f / max(abs(mean_f), 1e-12) < 0.1:
                    stable_start = stable_window[0]["simulation_time"]
                    break

    timeline.stop()
    with (out_dir / "per_step.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    if raw_rows:
        with (out_dir / "raw_contacts.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(raw_rows[0].keys()))
            writer.writeheader()
            writer.writerows(raw_rows)

    tail = rows[-int(1.0 / DT) :] if len(rows) >= int(1.0 / DT) else rows
    raw_mean = float(np.nanmean([r["bottom_force_raw"] for r in tail]))
    raw_std = float(np.nanstd([r["bottom_force_raw"] for r in tail]))
    raw_impulse_mean = float(np.nanmean([r["bottom_raw_impulse_over_dt"] for r in tail]))
    summary = {
        "case": case.name,
        "usd": str(usd_path),
        "deformable_body_api_created": deformable_ok,
        "setup": setup,
        "timing": timing,
        "expected_weight_N": EXPECTED_WEIGHT_N,
        "stable_start_s": stable_start,
        "stable_mean_sensor_force_raw": raw_mean,
        "stable_std_sensor_force_raw": raw_std,
        "stable_mean_raw_impulse_over_dt": raw_impulse_mean,
        "sensor_force_if_stage_converted_to_SI": raw_mean * case.meters_per_unit,
        "raw_impulse_over_dt_if_stage_converted_to_SI": raw_impulse_mean * case.meters_per_unit,
        "sensor_force_unconverted_as_N": raw_mean,
        "raw_impulse_over_dt_unconverted_as_N": raw_impulse_mean,
        "all_nodes_finite_final": rows[-1]["all_nodes_finite"] if rows else "unavailable",
        "nodal_runtime_status": nodal_runtime_status,
        "contact_body_check": "requires raw_contacts.csv; expected only Coupon<->bottom_plate for gravity",
        "status": "completed" if rows else "failed",
    }
    write_json(out_dir / "summary.json", summary)
    return summary


def compare_gravity(u1, u2):
    def choose_force(summary):
        return float(summary["sensor_force_unconverted_as_N"])

    u1_f = choose_force(u1)
    u2_f = choose_force(u2)
    rel = abs(u1_f - u2_f) / max(abs(u2_f), 1e-12)
    err = abs(u2_f - EXPECTED_WEIGHT_N) / EXPECTED_WEIGHT_N
    force_api = "SI_like_unconverted" if err < abs(u2["sensor_force_if_stage_converted_to_SI"] - EXPECTED_WEIGHT_N) / EXPECTED_WEIGHT_N else "ambiguous"
    return {
        "U1_force_assuming_same_units_as_U2": u1_f,
        "U2_force_unconverted": u2_f,
        "U1_U2_relative_error_unconverted": rel,
        "U2_error_vs_expected_weight": err,
        "inferred_contact_sensor_force_units": force_api,
        "gate_passed": bool(rel < 0.05 and err < 0.10),
    }


def write_stopped_outputs(reason: str, u1=None, u2=None, comparison=None):
    for name in ("U1_compression", "U2_compression", "recovery", "articulation_timing"):
        d = OUT / name
        d.mkdir(parents=True, exist_ok=True)
        write_json(d / "not_run.json", {"status": "not_run", "reason": reason})
    rows = []
    if comparison:
        rows.append({"metric": "U1_U2_gravity_relative_error", "value": comparison.get("U1_U2_relative_error_unconverted"), "status": comparison.get("gate_passed")})
        rows.append({"metric": "U2_error_vs_expected_weight", "value": comparison.get("U2_error_vs_expected_weight"), "status": comparison.get("gate_passed")})
    with (OUT / "u1_u2_force_comparison.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["metric", "value", "status"])
        writer.writeheader()
        writer.writerows(rows)
    report = [
        "# Runtime Validation v5",
        "",
        f"- status: stopped",
        f"- stop reason: {reason}",
        f"- ContactSensor.force units: {comparison.get('inferred_contact_sensor_force_units') if comparison else 'unavailable'}",
        f"- raw impulse/dt consistency: unavailable until valid contacts are confirmed",
        f"- U1/U2 gravity support: {comparison if comparison else 'unavailable'}",
        "- Compression/recovery/articulation timing: not run due gate.",
        "- Full finger silicone contact, attachment, fixed ping-pong, formal -30 degree bending and formal rendering were not run.",
    ]
    (OUT / "final_report.md").write_text("\n".join(report) + "\n")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    app = SimulationApp({"headless": True})
    status = {"script": str(Path(__file__).resolve()), "contact_sensor_api": {}, "runs": {}}
    try:
        from isaacsim.sensors.experimental.physics import Contact, ContactSensor

        status["contact_sensor_api"] = {
            "Contact": str(Contact),
            "ContactSensor": str(ContactSensor),
            "raw_data_method": hasattr(ContactSensor, "get_raw_data"),
            "add_raw_contact_data_to_frame": hasattr(ContactSensor, "add_raw_contact_data_to_frame"),
            "force_units_documented_as": "Contact authoring docstring states thresholds in Newtons; runtime unit is verified by gravity support.",
            "sensor_parent_requirement": "must be under an enabled rigid-body prim",
        }
        write_json(OUT / "contact_sensor_api_audit.json", status)
        summaries = {}
        for case in CASES:
            try:
                summaries[case.name] = run_gravity_case(app, case)
            except Exception as exc:
                summaries[case.name] = {
                    "status": "failed",
                    "error": str(exc),
                    "traceback_tail": traceback.format_exc()[-4000:],
                }
                write_json(OUT / f"{case.name}_gravity_support/summary.json", summaries[case.name])
                break
        status["runs"] = summaries
        write_json(OUT / "contact_sensor_api_audit.json", status)
        if "U1" not in summaries or "U2" not in summaries or summaries["U1"].get("status") != "completed" or summaries["U2"].get("status") != "completed":
            write_stopped_outputs("gravity support runtime failed before U1/U2 comparison", summaries.get("U1"), summaries.get("U2"))
            return 2
        comparison = compare_gravity(summaries["U1"], summaries["U2"])
        write_json(OUT / "gravity_force_comparison.json", comparison)
        if not comparison["gate_passed"]:
            write_stopped_outputs("gravity support gate failed", summaries["U1"], summaries["U2"], comparison)
            return 3
        write_stopped_outputs("compression/recovery implementation intentionally gated for first successful gravity pass review", summaries["U1"], summaries["U2"], comparison)
        return 0
    finally:
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())
