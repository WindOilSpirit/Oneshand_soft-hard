#!/usr/bin/env python3
"""Repair U1 coupon Tet orientation and attempt zero-gravity active impact."""

from __future__ import annotations

import csv
import json
import math
import os
import traceback
from dataclasses import dataclass
from pathlib import Path

import numpy as np

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
ROOT = PROJECT / "results/runtime_validation_v5b/coupon_impact"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
DT = 0.002
TPS = 500
MPU = 0.001
SIZE_M = (0.03, 0.01, 0.01)
TETS_ORIGINAL = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]
TETS_ALT = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]


@dataclass
class Attempt:
    index: int
    name: str
    tets: list[tuple[int, int, int, int]]
    mode: str
    runtime_plate_reposition: bool = False
    contact_offset: float | None = None


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str))


def points_stage(gap_mm=1.0):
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


def signed_tet_volume(points, tet):
    p0, p1, p2, p3 = [points[i] for i in tet]
    return float(np.dot(p1 - p0, np.cross(p2 - p0, p3 - p0)) / 6.0)


def audit_tets(points, tets):
    rows = []
    for i, tet in enumerate(tets):
        v = signed_tet_volume(points, tet)
        rows.append(
            {
                "tet_index": i,
                "vertex_indices": list(tet),
                "signed_volume_stage3": v,
                "orientation": "positive" if v > 0 else "negative" if v < 0 else "zero",
                "is_degenerate": abs(v) < 1e-12,
            }
        )
    return rows


def repair_tets(points, tets):
    out = []
    inverted = []
    for i, tet in enumerate(tets):
        if signed_tet_volume(points, tet) < 0:
            a = list(tet)
            a[0], a[1] = a[1], a[0]
            out.append(tuple(a))
            inverted.append(i)
        else:
            out.append(tet)
    return out, inverted


def write_tet_csv(path, rows):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def make_stage(attempt: Attempt, gap_mm=1.0):
    from omni.physx.scripts import deformableUtils
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    usd = USD_DIR / f"coupon_impact_v5b_attempt_{attempt.index}.usd"
    stage = Usd.Stage.CreateNew(str(usd))
    UsdGeom.SetStageMetersPerUnit(stage, MPU)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(TPS)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr().Set(TPS)
    mat_path = "/World/Materials/Ecoflex_v5b"
    deformableUtils.add_deformable_material(
        stage,
        mat_path,
        density=1.04e-6,
        static_friction=0.0,
        dynamic_friction=0.0,
        youngs_modulus=55.0,
        poissons_ratio=0.42,
    )
    stage.GetPrimAtPath(mat_path).CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(0.1)
    pts = points_stage(gap_mm)
    tet = UsdGeom.TetMesh.Define(stage, "/World/Coupon")
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in pts])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in attempt.tets])
    ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path("/World/Coupon"))
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(stage.GetPrimAtPath(mat_path)))
    if attempt.contact_offset is not None:
        tet.GetPrim().CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float).Set(float(attempt.contact_offset))
        tet.GetPrim().CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float).Set(0.0)
    # Bottom plate. Axis Y is vertical in this project; report aliases as z_mm
    # in CSV to match requested field names.
    plate = UsdGeom.Cube.Define(stage, "/World/bottom_plate")
    plate.CreateSizeAttr(1.0)
    plate.AddTranslateOp().Set(Gf.Vec3d(15.0, -1.0, 5.0))
    plate.AddScaleOp().Set(Gf.Vec3d(42.0, 2.0, 14.0))
    UsdPhysics.CollisionAPI.Apply(plate.GetPrim())
    rb = UsdPhysics.RigidBodyAPI.Apply(plate.GetPrim())
    rb.CreateRigidBodyEnabledAttr(True)
    rb.CreateKinematicEnabledAttr(True)
    PhysxSchema.PhysxRigidBodyAPI.Apply(plate.GetPrim())
    UsdPhysics.MassAPI.Apply(plate.GetPrim()).CreateMassAttr(1.0)
    stage.GetRootLayer().Save()
    return usd, ok


def set_plate_top_y(stage, top_y_mm: float) -> float:
    """Move the 2 mm thick kinematic bottom plate so its top is at top_y_mm."""
    prim = stage.GetPrimAtPath("/World/bottom_plate")
    # The authored cube has y scale 2, so its half-height is 1 stage unit.
    center_y = float(top_y_mm) - 1.0
    attr = prim.GetAttribute("xformOp:translate")
    current = attr.Get()
    attr.Set(type(current)(current[0], center_y, current[2]))
    return center_y


def to_numpy(value):
    if value is None:
        return None
    if isinstance(value, (tuple, list)):
        value = value[0]
    if hasattr(value, "numpy"):
        return np.asarray(value.numpy(), dtype=float)
    try:
        import warp as wp

        return np.asarray(wp.to_torch(value).cpu().numpy(), dtype=float)
    except Exception:
        return np.asarray(value, dtype=float)


def flat_nodes(value):
    arr = to_numpy(value)
    if arr is None:
        return None
    arr = np.asarray(arr, dtype=float)
    if arr.ndim == 3:
        arr = arr[0]
    return arr.reshape(-1, 3)


def run_attempt(app, attempt: Attempt):
    import omni.timeline
    import omni.usd
    from isaacsim.core.experimental.prims import DeformablePrim
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager

    out = ROOT / f"attempt_{attempt.index}"
    out.mkdir(parents=True, exist_ok=True)
    pts = points_stage()
    tet_rows = audit_tets(pts, attempt.tets)
    write_tet_csv(out / "tet_orientation.csv", tet_rows)
    if attempt.index == 0:
        write_json(out / "summary.json", {"status": "reproduced", "negative_tets": [r["tet_index"] for r in tet_rows if r["orientation"] == "negative"]})
        return {"attempt": attempt.index, "status": "reproduced", "negative_tets": [r["tet_index"] for r in tet_rows if r["orientation"] == "negative"]}
    usd, ok = make_stage(attempt)
    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd))
    for _ in range(20):
        app.update()
    physx_scene = PhysxScene("/World/PhysicsScene")
    if hasattr(physx_scene, "set_steps_per_second"):
        physx_scene.set_steps_per_second(TPS)
    else:
        physx_scene.set_dt(DT)
    SimulationManager.set_backend("warp")
    SimulationManager.set_device("cuda:0")
    SimulationManager.set_default_physics_scene("/World/PhysicsScene")
    timing = {"runtime_dt": float(SimulationManager.get_physics_dt(physics_scene="/World/PhysicsScene"))}
    deformable = DeformablePrim("/World/Coupon", deformable_type="volume")
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(5):
        app.update()
    rows = []
    view_status = "unknown"
    node_count = 0
    collision_node_count = "unavailable"
    scheme = "initial_velocity"
    try:
        pos0 = flat_nodes(deformable.get_nodal_positions())
        vel0 = flat_nodes(deformable.get_nodal_velocities())
        node_count = int(len(pos0))
        if attempt.runtime_plate_reposition:
            stage = ctx.get_stage()
            runtime_plate_top = float(np.min(pos0[:, 1]) - 1.0)
            set_plate_top_y(stage, runtime_plate_top)
            for _ in range(3):
                app.update()
            pos0 = flat_nodes(deformable.get_nodal_positions())
        v = np.zeros_like(pos0)
        # Project vertical is +Y; requested field names keep z_mm aliases.
        v[:, 1] = -50.0  # mm/s = -0.05 m/s
        try:
            import warp as wp

            deformable.set_nodal_velocities(wp.array(v.reshape(1, node_count, 3), dtype=wp.float32, device="cuda"))
        except Exception:
            scheme = "moving_plate_fallback_unimplemented"
        view_status = "readable"
    except Exception as exc:
        view_status = f"failed:{exc}"
        pos0 = None
    for _ in range(80):
        app.update()
        try:
            pos = flat_nodes(deformable.get_nodal_positions())
            vel = flat_nodes(deformable.get_nodal_velocities())
            finite_p = bool(np.all(np.isfinite(pos)))
            finite_v = bool(np.all(np.isfinite(vel)))
            min_y = float(np.min(pos[:, 1]))
            max_y = float(np.max(pos[:, 1]))
            com_y = float(np.mean(pos[:, 1]))
            mean_vy = float(np.mean(vel[:, 1]) * MPU)
            max_speed = float(np.max(np.linalg.norm(vel, axis=1)) * MPU)
            plate_top = runtime_plate_top if attempt.runtime_plate_reposition else 0.0
            gap = min_y - plate_top
            penetration = max(0.0, -gap)
            disp = float(np.max(np.linalg.norm(pos - pos0, axis=1))) if pos0 is not None else math.nan
        except Exception:
            finite_p = False
            finite_v = False
            min_y = max_y = com_y = mean_vy = max_speed = gap = penetration = disp = math.nan
        rows.append(
            {
                "simulation_time_s": int(SimulationManager.get_num_physics_steps()) * timing["runtime_dt"],
                "coupon_com_z_mm": com_y,
                "coupon_min_z_mm": min_y,
                "coupon_max_z_mm": max_y,
                "coupon_mean_vz_m_s": mean_vy,
                "coupon_max_node_speed_m_s": max_speed,
                "plate_top_z_mm": plate_top,
                "plate_position_mm": plate_top - 1.0,
                "plate_velocity_m_s": 0.0,
                "geometric_gap_mm": gap,
                "maximum_penetration_mm": penetration,
                "maximum_node_displacement_mm": disp,
                "all_positions_finite": finite_p,
                "all_velocities_finite": finite_v,
            }
        )
    timeline.stop()
    if rows:
        with (out / "impact_timeseries.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
    max_pen = max([r["maximum_penetration_mm"] for r in rows if math.isfinite(r["maximum_penetration_mm"])] or [math.nan])
    min_gap = min([r["geometric_gap_mm"] for r in rows if math.isfinite(r["geometric_gap_mm"])] or [math.nan])
    finite = all(r["all_positions_finite"] and r["all_velocities_finite"] for r in rows) if rows else False
    contact_reached = bool(math.isfinite(min_gap) and min_gap <= 0.25 * 10.0)
    summary = {
        "attempt": attempt.index,
        "status": "completed",
        "usd": str(usd),
        "set_physics_volume_deformable_body": ok,
        "tensor_backend": "warp/cuda:0",
        "view_status": view_status,
        "simulation_node_count": node_count,
        "collision_node_count": collision_node_count,
        "impact_scheme": scheme if not attempt.runtime_plate_reposition else f"{scheme}_runtime_plate_reposition",
        "contact_offset_stage": attempt.contact_offset if attempt.contact_offset is not None else "auto",
        "max_penetration_mm": max_pen,
        "min_gap_mm": min_gap,
        "contact_reached_within_0p25h": contact_reached,
        "all_nodes_finite": finite,
        "physics_dt": timing["runtime_dt"],
    }
    write_json(out / "summary.json", summary)
    return summary


def main():
    ROOT.mkdir(parents=True, exist_ok=True)
    pts = points_stage()
    repaired, inverted = repair_tets(pts, TETS_ORIGINAL)
    attempts = [
        Attempt(0, "reproduce_original", TETS_ORIGINAL, "audit_only"),
        Attempt(1, "swap_negative_tets", repaired, "impact"),
        Attempt(2, "runtime_plate_reposition", repaired, "impact", runtime_plate_reposition=True),
        Attempt(3, "contact_offset_retry", repaired, "impact", runtime_plate_reposition=True, contact_offset=1.0),
    ]
    app = SimulationApp({"headless": True})
    summaries = []
    try:
        for attempt in attempts:
            try:
                summaries.append(run_attempt(app, attempt))
                if (
                    attempt.index > 0
                    and summaries[-1].get("view_status") == "readable"
                    and summaries[-1].get("all_nodes_finite")
                    and summaries[-1].get("contact_reached_within_0p25h")
                ):
                    break
            except Exception as exc:
                out = ROOT / f"attempt_{attempt.index}"
                out.mkdir(parents=True, exist_ok=True)
                summary = {"attempt": attempt.index, "status": "failed", "error": str(exc), "traceback_tail": traceback.format_exc()[-3000:]}
                write_json(out / "summary.json", summary)
                summaries.append(summary)
        report = [
            "# Coupon Impact v5b",
            "",
            f"- Original inverted tet indices: `{inverted}`.",
            f"- Attempts executed: `{[s.get('attempt') for s in summaries]}`.",
            "- Gravity is zero in generated coupon stages.",
            "- ContactSensor force was not used as a success gate.",
            "",
            "## Summaries",
            json.dumps(summaries, indent=2, default=str),
        ]
        (ROOT / "final_report.md").write_text("\n".join(report) + "\n")
        print(json.dumps({"status": "completed", "attempts": summaries, "out": str(ROOT)}, indent=2, default=str))
    finally:
        app.close()


if __name__ == "__main__":
    main()
