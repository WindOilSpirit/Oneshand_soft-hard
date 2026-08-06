#!/usr/bin/env python3
"""v5h: rebuild the custom coupon through the official single-TetMesh helper.

Scope: coupon + simple Box only. No full finger, no attachments, no torque run.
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
OUT = PROJECT / "results/validated/runtime_validation_v5h_official_coupon_rebuild"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"

DT = 0.002
TPS = 500
MPU = 0.001
GAP_MM = 2.0
BOX_THICKNESS_MM = 5.0
SPEED_STAGE_S = 50.0

COUPON = "/World/Coupon"
BOX = "/World/SimpleBox_v5h"
SCENE = "/World/PhysicsScene"

V5G_C00 = USD_DIR / "coupon_plate_v5g_C00_official_deformable_official_plate.usd"
V5G_C10 = USD_DIR / "coupon_plate_v5g_C10_custom_coupon_official_plate.usd"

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


def signed_tet_volume(points: np.ndarray, tet: tuple[int, int, int, int]) -> float:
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


def manual_surface_faces(tets: list[tuple[int, int, int, int]]) -> list[tuple[int, int, int]]:
    faces: dict[tuple[int, int, int], tuple[int, int, int]] = {}
    for v0, v1, v2, v3 in tets:
        for face in ((v0, v1, v2), (v1, v3, v2), (v0, v3, v1), (v0, v2, v3)):
            key = tuple(sorted(face))
            if key in faces:
                del faces[key]
            else:
                faces[key] = face
    return list(faces.values())


def attr_get(prim, name: str):
    attr = prim.GetAttribute(name) if prim and prim.IsValid() else None
    if not attr:
        return None
    try:
        return attr.Get()
    except Exception as exc:
        return f"error:{type(exc).__name__}:{exc}"


def rel_targets(prim, name: str) -> list[str]:
    rel = prim.GetRelationship(name) if prim and prim.IsValid() else None
    if not rel:
        return []
    try:
        return [str(x) for x in rel.GetTargets()]
    except Exception:
        return []


def value_len(value) -> int:
    try:
        return len(value) if value is not None else 0
    except Exception:
        return 0


def flatten_vecs(value) -> list:
    if value is None:
        return []
    out = []
    for item in value:
        try:
            out.extend([int(x) for x in item])
        except TypeError:
            out.append(int(item))
    return out


def triangles_from_surface(value) -> list[tuple[int, int, int]]:
    if value is None:
        return []
    flat = flatten_vecs(value)
    if len(flat) % 3 != 0:
        return []
    return [tuple(flat[i : i + 3]) for i in range(0, len(flat), 3)]


def audit_tetmesh_schema(stage, path: str) -> dict:
    from pxr import PhysxSchema, UsdGeom, UsdPhysics

    prim = stage.GetPrimAtPath(path)
    tet = UsdGeom.TetMesh(prim) if prim and prim.IsValid() else None
    surface = tet.GetSurfaceFaceVertexIndicesAttr().Get() if tet else None
    tets = tet.GetTetVertexIndicesAttr().Get() if tet else None
    points = tet.GetPointsAttr().Get() if tet else None
    return {
        "path": path,
        "type": prim.GetTypeName() if prim and prim.IsValid() else "invalid",
        "applied_schemas": list(prim.GetAppliedSchemas()) if prim and prim.IsValid() else [],
        "has_CollisionAPI": bool(prim and prim.HasAPI(UsdPhysics.CollisionAPI)),
        "has_PhysxCollisionAPI": bool(prim and prim.HasAPI(PhysxSchema.PhysxCollisionAPI)),
        "point_count": value_len(points),
        "tet_count": value_len(tets),
        "surfaceFaceVertexIndices_count": value_len(surface),
        "surface_triangle_count": len(triangles_from_surface(surface)),
        "surfaceFaceVertexIndices": flatten_vecs(surface),
        "restShapePoints_count": value_len(attr_get(prim, "omniphysics:restShapePoints")),
        "restTetVtxIndices_count": value_len(attr_get(prim, "omniphysics:restTetVtxIndices")),
        "deformableBodyEnabled": attr_get(prim, "omniphysics:deformableBodyEnabled"),
        "kinematicEnabled": attr_get(prim, "omniphysics:kinematicEnabled"),
        "startsAsleep": attr_get(prim, "omniphysics:startsAsleep"),
        "disableGravity": attr_get(prim, "physxDeformableBody:disableGravity"),
        "linearDamping": attr_get(prim, "physxDeformableBody:linearDamping"),
        "settlingDamping": attr_get(prim, "physxDeformableBody:settlingDamping"),
        "collisionEnabled": attr_get(prim, "physics:collisionEnabled"),
        "omniphysics_simulationOwner": rel_targets(prim, "omniphysics:simulationOwner"),
    }


def compare_schemas():
    from pxr import Usd

    rows = {}
    for label, usd in (("C00_success_official", V5G_C00), ("C10_failed_custom", V5G_C10)):
        stage = Usd.Stage.Open(str(usd))
        rows[label] = audit_tetmesh_schema(stage, COUPON)
        rows[label]["usd"] = str(usd)
    return rows


def make_stage():
    from omni.physx.scripts import deformableUtils
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    USD_DIR.mkdir(parents=True, exist_ok=True)
    usd = USD_DIR / "coupon_plate_v5h_H00_official_rebuilt_custom_coupon.usd"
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

    mat_path = "/World/Materials/Ecoflex_v5h"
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

    pts = points_stage()
    tets = repaired_tets(pts)
    manual_surface = manual_surface_faces(tets)

    tet = UsdGeom.TetMesh.Define(stage, COUPON)
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in pts])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in tets])

    helper_ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path(COUPON))
    computed_surface = UsdGeom.TetMesh.ComputeSurfaceFaces(tet, Usd.TimeCode.Default())
    tet.GetSurfaceFaceVertexIndicesAttr().Set(computed_surface)
    computed_surface_triangles = triangles_from_surface(computed_surface)

    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(mat))
    for attr, val in (
        ("physxDeformableBody:linearDamping", 0.0),
        ("physxDeformableBody:settlingDamping", 0.0),
        ("physxDeformableBody:settlingThreshold", 0.0),
        ("physxDeformableBody:sleepThreshold", 0.0),
    ):
        tet.GetPrim().CreateAttribute(attr, Sdf.ValueTypeNames.Float).Set(val)
    tet.GetPrim().CreateAttribute("physxDeformableBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    tet.GetPrim().CreateAttribute("omniphysics:startsAsleep", Sdf.ValueTypeNames.Bool).Set(False)
    tet.GetPrim().CreateAttribute("omniphysics:kinematicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    tet.GetPrim().CreateRelationship("omniphysics:simulationOwner").SetTargets([Sdf.Path(SCENE)])

    box = UsdGeom.Cube.Define(stage, BOX)
    box.CreateSizeAttr(1.0)
    box.AddTranslateOp().Set(Gf.Vec3d(15.0, -100.0, 5.0))
    box.AddScaleOp().Set(Gf.Vec3d(50.0, BOX_THICKNESS_MM, 30.0))
    UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    PhysxSchema.PhysxCollisionAPI.Apply(box.GetPrim())
    box.GetPrim().CreateRelationship("physics:simulationOwner").SetTargets([Sdf.Path(SCENE)])

    stage.GetRootLayer().Save()
    authoring = {
        "usd": str(usd),
        "helper": "omni.physx.scripts.deformableUtils.set_physics_volume_deformable_body",
        "helper_ok": bool(helper_ok),
        "node_count": len(pts),
        "tet_count": len(tets),
        "tet_indices": [list(t) for t in tets],
        "manual_surface_triangle_count": len(manual_surface),
        "manual_surfaceFaceVertexIndices": [int(i) for tri in manual_surface for i in tri],
        "computed_surfaceFaceVertexIndices": flatten_vecs(computed_surface),
        "computed_surface_triangle_count": len(computed_surface_triangles),
        "manual_surface_matches_computed_as_sets": {tuple(sorted(t)) for t in manual_surface}
        == {tuple(sorted(t)) for t in computed_surface_triangles},
    }
    return usd, authoring


def to_numpy(value):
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
    arr = to_numpy(value)
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=float).reshape(-1, 3)


def flat_indices(value) -> np.ndarray:
    arr = to_numpy(value)
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=int)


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

    stage_id = omni.usd.get_context().get_stage_id()
    last = None
    for _ in range(30):
        try:
            sim_view = tensors.create_simulation_view("warp", stage_id=stage_id)
            try:
                sim_view.set_subspace_roots("/")
            except Exception:
                pass
            body_view = sim_view.create_volume_deformable_body_view(COUPON)
            if int(getattr(body_view, "count", 0)) == 1 and (not hasattr(body_view, "check") or body_view.check()):
                return body_view
            last = f"count={getattr(body_view, 'count', None)}"
        except Exception as exc:
            last = f"{type(exc).__name__}: {exc}"
        app.update()
    raise RuntimeError(f"failed to create deformable body view: {last}")


def set_all_dynamic(view):
    import warp as wp

    pos = flat_nodes(view.get_simulation_nodal_positions())
    targets = np.zeros((1, len(pos), 4), dtype=np.float32)
    targets[0, :, :3] = pos.astype(np.float32)
    targets[0, :, 3] = 1.0
    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_kinematic_targets(wp.array(targets, dtype=wp.float32, device="cuda"), idx)


def set_positions(view, pts: np.ndarray):
    import warp as wp

    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_positions(wp.array(np.asarray(pts, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda"), idx)


def set_velocities(view, vel: np.ndarray):
    import warp as wp

    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_velocities(wp.array(np.asarray(vel, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda"), idx)


def cube_corners(stage):
    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(BOX)
    half = float(UsdGeom.Cube(prim).GetSizeAttr().Get() or 1.0) * 0.5
    local = np.array([[x, y, z] for x in (-half, half) for y in (-half, half) for z in (-half, half)], dtype=float)
    mat = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
    return np.asarray([[*mat.Transform(Gf.Vec3d(*p))] for p in local], dtype=float)


def place_box_from_collision(stage, col: np.ndarray):
    from pxr import Gf

    mn, mx = np.min(col, axis=0), np.max(col, axis=0)
    center = (mn + mx) * 0.5
    center[1] = float(mn[1] - GAP_MM - BOX_THICKNESS_MM / 2.0)
    stage.GetPrimAtPath(BOX).GetAttribute("xformOp:translate").Set(Gf.Vec3d(*[float(x) for x in center]))
    return center


def gap(col: np.ndarray, corners: np.ndarray) -> float:
    return float(np.min(col[:, 1]) - np.max(corners[:, 1]))


def penetration(col: np.ndarray, corners: np.ndarray) -> float:
    return max(0.0, -gap(col, corners))


def run_h00(app, usd: Path) -> dict:
    from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

    case_dir = OUT / "H00_official_rebuilt_custom_coupon"
    case_dir.mkdir(parents=True, exist_ok=True)

    stage = open_stage(app, usd)
    timeline = configure(app)
    view = create_view(app)

    set_all_dynamic(view)
    rest = flat_nodes(view.get_rest_nodal_positions())
    set_positions(view, rest)
    set_all_dynamic(view)
    set_velocities(view, np.zeros_like(rest))

    col0 = flat_nodes(view.get_collision_nodal_positions())
    place_box_from_collision(stage, col0)
    corners = cube_corners(stage)
    initial_gap = gap(col0, corners)

    velocity = np.zeros_like(rest)
    velocity[:, 1] = -SPEED_STAGE_S
    set_velocities(view, velocity)

    callback_rows = []

    def cb(dt, context):
        callback_rows.append(
            {
                "callback_index": len(callback_rows) + 1,
                "step_dt": float(dt),
                "simulation_time": float(SimulationManager.get_simulation_time()),
                "physics_step_count": int(SimulationManager.get_num_physics_steps()),
            }
        )

    cb_id = SimulationManager.register_callback(cb, event=SimulationEvent.PHYSICS_POST_STEP)
    pos0 = flat_nodes(view.get_simulation_nodal_positions()).copy()
    shape0 = pos0 - np.mean(pos0, axis=0)
    start_time = float(SimulationManager.get_simulation_time())
    rows = []
    for i in range(61):
        sim = flat_nodes(view.get_simulation_nodal_positions())
        vel = flat_nodes(view.get_simulation_nodal_velocities())
        col = flat_nodes(view.get_collision_nodal_positions())
        shape = sim - np.mean(sim, axis=0)
        rows.append(
            {
                "physics_step": i,
                "simulation_time": float(SimulationManager.get_simulation_time()),
                "elapsed_s": float(SimulationManager.get_simulation_time()) - start_time,
                "gap_mm": gap(col, corners),
                "maximum_penetration_mm": penetration(col, corners),
                "mean_velocity_y_mm_s": float(np.mean(vel[:, 1])),
                "min_velocity_y_mm_s": float(np.min(vel[:, 1])),
                "max_velocity_y_mm_s": float(np.max(vel[:, 1])),
                "com_y_mm": float(np.mean(sim[:, 1])),
                "relative_deformation_mm": float(np.max(np.linalg.norm(shape - shape0, axis=1))),
                "all_finite": bool(np.all(np.isfinite(sim)) and np.all(np.isfinite(vel)) and np.all(np.isfinite(col))),
            }
        )
        if i < 60:
            before = int(SimulationManager.get_num_physics_steps())
            local = {"n": 0}

            def local_step_cb(step, total_steps):
                local["n"] += 1

            SimulationManager.step(steps=1, callback=local_step_cb, update_fabric=False)
            after = int(SimulationManager.get_num_physics_steps())
            if after - before != 1 or local["n"] != 1:
                rows[-1]["step_warning"] = f"advanced={after - before}, local_callback={local['n']}"

    SimulationManager.deregister_callback(cb_id)
    timeline.stop()

    write_csv(case_dir / "trajectory.csv", rows)
    write_csv(case_dir / "callback_step_log.csv", callback_rows)

    velocities = np.array([float(r["mean_velocity_y_mm_s"]) for r in rows], dtype=float)
    penetrations = np.array([float(r["maximum_penetration_mm"]) for r in rows], dtype=float)
    deforms = np.array([float(r["relative_deformation_mm"]) for r in rows], dtype=float)
    first_velocity_change = next((r["physics_step"] for r in rows if abs(float(r["mean_velocity_y_mm_s"]) - velocities[0]) > 5.0), None)
    finite_deformation = float(np.max(deforms)) > 1e-7
    no_full_penetration = float(np.max(penetrations)) < 4.0
    exact_step_ok = len(callback_rows) == 60 and all(abs(float(r["step_dt"]) - DT) < 1e-9 for r in callback_rows)

    sim_idx = flat_indices(view.get_simulation_element_indices())
    col_idx = flat_indices(view.get_collision_element_indices())
    summary = {
        "case": "H00_official_rebuilt_custom_coupon",
        "usd": str(usd),
        "condition": "2mm_gap_50mm_s_500Hz_zero_gravity",
        "initial_gap_mm": initial_gap,
        "first_velocity_change_step": first_velocity_change,
        "initial_mean_velocity_y_mm_s": float(velocities[0]),
        "final_mean_velocity_y_mm_s": float(velocities[-1]),
        "maximum_penetration_mm": float(np.max(penetrations)),
        "maximum_relative_deformation_mm": float(np.max(deforms)),
        "finite_deformation": finite_deformation,
        "no_full_penetration": no_full_penetration,
        "velocity_changed": first_velocity_change is not None,
        "all_finite": bool(all(r["all_finite"] for r in rows)),
        "callback_count": len(callback_rows),
        "exact_step_ok": exact_step_ok,
        "simulation_nodes": int(len(rest)),
        "collision_nodes": int(len(col0)),
        "simulation_elements": int(len(sim_idx)),
        "collision_elements": int(len(col_idx)),
        "pass": bool(first_velocity_change is not None and finite_deformation and no_full_penetration and exact_step_ok),
    }
    write_json(case_dir / "summary.json", summary)
    return summary


def write_report(report: dict) -> None:
    h = report["h00_summary"]
    lines = [
        "# v5h Official Coupon Rebuild",
        "",
        "## Scope",
        "",
        "Coupon + simple Box only. Full finger bending and formal torque experiments were not run.",
        "",
        "## Schema Comparison",
        "",
    ]
    for label, data in report["schema_comparison"].items():
        lines.append(
            f"- {label}: schemas=`{data['applied_schemas']}`, surface_indices=`{data['surfaceFaceVertexIndices_count']}`, "
            f"surface_triangles=`{data['surface_triangle_count']}`, points=`{data['point_count']}`, tets=`{data['tet_count']}`."
        )
    lines += [
        "",
        "## H00 Rebuild",
        "",
        f"- USD: `{report['authoring']['usd']}`.",
        f"- Official helper: `{report['authoring']['helper']}`.",
        f"- Helper ok: `{report['authoring']['helper_ok']}`.",
        f"- Nodes / tets: `{report['authoring']['node_count']}` / `{report['authoring']['tet_count']}`.",
        f"- Surface triangles: `{report['authoring']['computed_surface_triangle_count']}`.",
        f"- Manual/computed surface match as sets: `{report['authoring']['manual_surface_matches_computed_as_sets']}`.",
        "",
        "## Retest",
        "",
        f"- Condition: `{h['condition']}`.",
        f"- Initial gap: `{h['initial_gap_mm']}` mm.",
        f"- First velocity-change step: `{h['first_velocity_change_step']}`.",
        f"- Final mean velocity: `{h['final_mean_velocity_y_mm_s']}` mm/s.",
        f"- Maximum penetration: `{h['maximum_penetration_mm']}` mm.",
        f"- Maximum relative deformation: `{h['maximum_relative_deformation_mm']}` mm.",
        f"- Exact-step callback validation: `{h['exact_step_ok']}`.",
        f"- Pass: `{h['pass']}`.",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")


def main():
    app = SimulationApp({"headless": True})
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        schema_comparison = compare_schemas()
        usd, authoring = make_stage()
        from pxr import Usd

        h_stage = Usd.Stage.Open(str(usd))
        authoring["h00_schema"] = audit_tetmesh_schema(h_stage, COUPON)
        h00_summary = run_h00(app, usd)
        report = {
            "status": "completed",
            "schema_comparison": schema_comparison,
            "authoring": authoring,
            "h00_summary": h00_summary,
            "final_report": str(OUT / "final_report.md"),
        }
        write_json(OUT / "final_summary.json", report)
        write_report(report)
        print(json.dumps(report, indent=2, default=str), flush=True)
    except Exception as exc:
        OUT.mkdir(parents=True, exist_ok=True)
        err = {"status": "failed", "error": str(exc), "traceback": traceback.format_exc(), "final_report": str(OUT / "final_report.md")}
        write_json(OUT / "error.json", err)
        (OUT / "final_report.md").write_text("# v5h Official Coupon Rebuild\n\nFailed:\n\n```text\n" + traceback.format_exc() + "\n```\n")
        print(json.dumps(err, indent=2), flush=True)
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
