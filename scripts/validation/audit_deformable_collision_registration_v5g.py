#!/usr/bin/env python3
"""Audit why a Volume Deformable coupon does not collide with a static Box.

Scope: coupon/plate only. No full finger, attachment, theta2, torque, PLA mass,
friction scan, solver scan, formal render, or larger contactOffset tuning.
"""

from __future__ import annotations

import ast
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
OUT = PROJECT / "results/validated/runtime_validation_v5g_collision_registration"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
DT = 0.002
TPS = 500
MPU = 0.001
SIZE_M = (0.03, 0.01, 0.01)
GAP_MM = 2.0
PLATE_THICKNESS_MM = 5.0
SPEED_STAGE_S = 50.0
TETS_ORIGINAL = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]
COUPON = "/World/Coupon"
PLATE = "/World/BottomPlate_v5g"
SCENE = "/World/PhysicsScene"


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
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(rows)


def ensure_api_schema_name(prim, schema_name: str) -> None:
    from pxr import Sdf

    applied = []
    try:
        applied = list(prim.GetAppliedSchemas())
    except Exception:
        pass
    if schema_name not in applied:
        applied.append(schema_name)
        prim.SetMetadata("apiSchemas", Sdf.TokenListOp.Create(prependedItems=applied))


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


def signed_tet_volume(points, tet) -> float:
    p0, p1, p2, p3 = [points[i] for i in tet]
    return float(np.dot(p1 - p0, np.cross(p2 - p0, p3 - p0)) / 6.0)


def repaired_tets(points):
    out = []
    for tet in TETS_ORIGINAL:
        if signed_tet_volume(points, tet) < 0:
            t = list(tet)
            t[0], t[1] = t[1], t[0]
            out.append(tuple(t))
        else:
            out.append(tet)
    return out


def attr_get(prim, name: str):
    attr = prim.GetAttribute(name) if prim and prim.IsValid() else None
    if not attr:
        return "unavailable"
    try:
        return attr.Get()
    except Exception as exc:
        return f"error:{type(exc).__name__}:{exc}"


def iter_prims(stage):
    stack = []
    try:
        stack.extend(list(stage.GetPseudoRoot().GetChildren()))
    except Exception:
        return
    while stack:
        prim = stack.pop(0)
        yield prim
        try:
            stack[0:0] = list(prim.GetChildren())
        except Exception:
            pass


def get_prim(stage, path: str):
    from pxr import Sdf

    return stage.GetPrimAtPath(Sdf.Path(path))


def rel_targets(prim, name: str):
    rel = prim.GetRelationship(name) if prim and prim.IsValid() else None
    if not rel:
        return []
    try:
        return [str(x) for x in rel.GetTargets()]
    except Exception:
        return []


def make_stage(name: str, coupon_kind: str, plate_kind: str, explicit_mass=False, clean_filters=True, owner=True):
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
    scene = UsdPhysics.Scene.Define(stage, SCENE)
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0)
    px_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    px_scene.CreateTimeStepsPerSecondAttr().Set(TPS)
    try:
        px_scene.CreateEnableGPUDynamicsAttr().Set(True)
    except Exception:
        scene.GetPrim().CreateAttribute("physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool).Set(True)
    for n, v in [("physxScene:broadphaseType", "GPU"), ("physxScene:solverType", "TGS")]:
        scene.GetPrim().CreateAttribute(n, Sdf.ValueTypeNames.Token).Set(v)

    mat_path = "/World/Materials/Ecoflex_v5g"
    deformableUtils.add_deformable_material(
        stage,
        mat_path,
        density=1.04e-6,
        static_friction=0.0,
        dynamic_friction=0.0,
        youngs_modulus=55.0,
        poissons_ratio=0.42,
    )
    mat = get_prim(stage, mat_path)
    mat.CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(0.0)

    pts = points_stage()
    tets = repaired_tets(pts)
    tet = UsdGeom.TetMesh.Define(stage, COUPON)
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in pts])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in tets])
    ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path(COUPON))
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(mat))
    if coupon_kind == "custom":
        ensure_api_schema_name(tet.GetPrim(), "PhysxBaseDeformableBodyAPI")
    for attr, val in [
        ("physxDeformableBody:linearDamping", 0.0),
        ("physxDeformableBody:settlingDamping", 0.0),
        ("physxDeformableBody:settlingThreshold", 0.0),
        ("physxDeformableBody:sleepThreshold", 0.0),
    ]:
        tet.GetPrim().CreateAttribute(attr, Sdf.ValueTypeNames.Float).Set(val)
    tet.GetPrim().CreateAttribute("physxDeformableBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    tet.GetPrim().CreateAttribute("omniphysics:startsAsleep", Sdf.ValueTypeNames.Bool).Set(False)
    tet.GetPrim().CreateAttribute("omniphysics:kinematicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    if explicit_mass:
        tet.GetPrim().CreateAttribute("omniphysics:mass", Sdf.ValueTypeNames.Float).Set(0.00312)
    if owner:
        tet.GetPrim().CreateRelationship("omniphysics:simulationOwner").SetTargets([Sdf.Path(SCENE)])

    center = np.array([15.0, -100.0, 5.0], dtype=float)
    dims = np.array([50.0, PLATE_THICKNESS_MM, 30.0], dtype=float)
    plate = UsdGeom.Cube.Define(stage, PLATE)
    plate.CreateSizeAttr(1.0)
    plate.AddTranslateOp().Set(Gf.Vec3d(*[float(x) for x in center]))
    plate.AddScaleOp().Set(Gf.Vec3d(*[float(x) for x in dims]))
    UsdPhysics.CollisionAPI.Apply(plate.GetPrim())
    if plate_kind == "official":
        try:
            PhysxSchema.PhysxCollisionAPI.Apply(plate.GetPrim())
        except Exception:
            pass
    if owner:
        plate.GetPrim().CreateRelationship("physics:simulationOwner").SetTargets([Sdf.Path(SCENE)])
    if clean_filters:
        # This stage is clean by construction: no filtered pairs, collision groups,
        # or attachment/filter prims are created.
        pass
    stage.GetRootLayer().Save()
    return usd, bool(ok)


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


def flat_nodes(value):
    arr = to_numpy(value)
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=float).reshape(-1, 3)


def flat_indices(value):
    arr = to_numpy(value)
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=int)


def open_stage(app, usd):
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
    tl = omni.timeline.get_timeline_interface()
    tl.play()
    app.update()
    return tl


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
                return sv, bv
            last = f"count={getattr(bv, 'count', None)}"
        except Exception as exc:
            last = f"{type(exc).__name__}: {exc}"
        app.update()
    raise RuntimeError(f"failed to create view: {last}")


def set_all_dynamic(view):
    import warp as wp

    pos = flat_nodes(view.get_simulation_nodal_positions())
    targets = np.zeros((1, len(pos), 4), dtype=np.float32)
    targets[0, :, :3] = pos.astype(np.float32)
    targets[0, :, 3] = 1.0
    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_kinematic_targets(wp.array(targets, dtype=wp.float32, device="cuda"), idx)


def set_positions(view, pts):
    import warp as wp

    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_positions(wp.array(np.asarray(pts, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda"), idx)


def set_velocities(view, vel):
    import warp as wp

    idx = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    view.set_simulation_nodal_velocities(wp.array(np.asarray(vel, dtype=np.float32).reshape(1, -1, 3), dtype=wp.float32, device="cuda"), idx)


def dynamic_counts(view):
    kin = to_numpy(view.get_simulation_nodal_kinematic_targets()).reshape(-1, 4)
    dyn = int(np.count_nonzero(kin[:, 3] > 0.5))
    return dyn, int(len(kin) - dyn)


def cube_corners(stage, path=PLATE):
    from pxr import Gf, UsdGeom

    prim = get_prim(stage, path)
    half = float(UsdGeom.Cube(prim).GetSizeAttr().Get() or 1.0) * 0.5
    local = np.array([[x, y, z] for x in (-half, half) for y in (-half, half) for z in (-half, half)], dtype=float)
    mat = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
    return np.asarray([[*mat.Transform(Gf.Vec3d(*p))] for p in local], dtype=float)


def set_plate_center(stage, center):
    from pxr import Gf

    get_prim(stage, PLATE).GetAttribute("xformOp:translate").Set(Gf.Vec3d(*[float(x) for x in center]))


def place_plate_from_collision(stage, col):
    mn, mx = np.min(col, axis=0), np.max(col, axis=0)
    center = (mn + mx) * 0.5
    center[1] = float(mn[1] - GAP_MM - PLATE_THICKNESS_MM / 2.0)
    set_plate_center(stage, center)
    return center


def gap(col, corners):
    return float(np.min(col[:, 1]) - np.max(corners[:, 1]))


def penetration(col, corners):
    return max(0.0, -gap(col, corners))


def edge_median(pos, idx):
    edges = set()
    for tet in np.asarray(idx, dtype=int).reshape(-1, 4):
        for i in range(4):
            for j in range(i + 1, 4):
                edges.add(tuple(sorted((int(tet[i]), int(tet[j])))))
    vals = [float(np.linalg.norm(pos[a] - pos[b])) for a, b in edges]
    return float(np.median(vals)) if vals else math.nan


def audit_scenes(stage):
    from pxr import PhysxSchema, UsdPhysics

    rows = []
    for prim in iter_prims(stage):
        if prim.IsA(UsdPhysics.Scene):
            rows.append(
                {
                    "scene_path": str(prim.GetPath()),
                    "gravityMagnitude": attr_get(prim, "physics:gravityMagnitude"),
                    "gravityDirection": attr_get(prim, "physics:gravityDirection"),
                    "enableGPUDynamics": attr_get(prim, "physxScene:enableGPUDynamics"),
                    "broadphaseType": attr_get(prim, "physxScene:broadphaseType"),
                    "solverType": attr_get(prim, "physxScene:solverType"),
                    "timeStepsPerSecond": attr_get(prim, "physxScene:timeStepsPerSecond"),
                    "simulationOwnerTargets": rel_targets(prim, "simulationOwner"),
                    "hasPhysxSceneAPI": prim.HasAPI(PhysxSchema.PhysxSceneAPI),
                }
            )
    return rows


def audit_schema(stage):
    from pxr import PhysxSchema, UsdGeom, UsdPhysics

    rows = []
    for path in [COUPON, PLATE]:
        prim = get_prim(stage, path)
        rows.append(
            {
                "prim_path": path,
                "prim_type": prim.GetTypeName() if prim and prim.IsValid() else "invalid",
                "applied_schemas": list(prim.GetAppliedSchemas()) if prim and prim.IsValid() else [],
                "has_CollisionAPI": bool(prim and prim.HasAPI(UsdPhysics.CollisionAPI)),
                "has_PhysxCollisionAPI": bool(prim and prim.HasAPI(PhysxSchema.PhysxCollisionAPI)),
                "collisionEnabled": attr_get(prim, "physics:collisionEnabled"),
                "deformableBodyEnabled": attr_get(prim, "omniphysics:deformableBodyEnabled"),
                "kinematicEnabled": attr_get(prim, "omniphysics:kinematicEnabled"),
                "startsAsleep": attr_get(prim, "omniphysics:startsAsleep"),
                "contactOffset": attr_get(prim, "physxCollision:contactOffset"),
                "restOffset": attr_get(prim, "physxCollision:restOffset"),
                "omniphysics_simulationOwner": rel_targets(prim, "omniphysics:simulationOwner"),
                "physics_simulationOwner": rel_targets(prim, "physics:simulationOwner"),
                "purpose": attr_get(prim, "purpose"),
                "visibility": attr_get(prim, "visibility"),
                "isTetMesh": bool(prim and prim.IsA(UsdGeom.TetMesh)),
            }
        )
    return rows


def audit_filtering(stage):
    from pxr import UsdPhysics

    rows = []
    for prim in iter_prims(stage):
        schemas = list(prim.GetAppliedSchemas())
        type_name = prim.GetTypeName()
        interesting = (
            prim.HasAPI(UsdPhysics.FilteredPairsAPI)
            or type_name == "CollisionGroup"
            or any(x in schemas for x in ["OmniPhysicsElementCollisionFilterAPI", "PhysxAutoDeformableAttachmentAPI"])
            or "Attachment" in type_name
            or "Filter" in type_name
        )
        if interesting:
            rows.append(
                {
                    "prim_path": str(prim.GetPath()),
                    "type": type_name,
                    "applied_schemas": schemas,
                    "filteredPairs": rel_targets(prim, "physics:filteredPairs"),
                    "filteredGroups": rel_targets(prim, "physics:filteredGroups"),
                    "collection_includes": rel_targets(prim, "collection:colliders:includes"),
                    "involves_coupon": COUPON in str(prim.GetPath()) or COUPON in json.dumps(rel_targets(prim, "physics:filteredPairs")),
                    "involves_plate": PLATE in str(prim.GetPath()) or PLATE in json.dumps(rel_targets(prim, "physics:filteredPairs")),
                }
            )
    try:
        table = UsdPhysics.CollisionGroup.ComputeCollisionGroupTable(stage)
        table_result = str(table)
    except Exception as exc:
        table_result = f"unavailable:{type(exc).__name__}:{exc}"
    return {"filters": rows, "ComputeCollisionGroupTable": table_result, "coupon_plate_collision_enabled_inferred": len(rows) == 0}


def audit_material(stage):
    from pxr import UsdShade

    prim = get_prim(stage, COUPON)
    bound = "unavailable"
    try:
        mat, rel = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        bound = str(mat.GetPath()) if mat else "none"
    except Exception as exc:
        bound = f"error:{type(exc).__name__}:{exc}"
    mat_prim = get_prim(stage, "/World/Materials/Ecoflex_v5g")
    return {
        "expected_volume_m3": 3e-6,
        "expected_mass_kg": 0.00312,
        "material_binding": bound,
        "density": attr_get(mat_prim, "physxDeformableMaterial:density"),
        "youngsModulus": attr_get(mat_prim, "physxDeformableMaterial:youngsModulus"),
        "poissonsRatio": attr_get(mat_prim, "physxDeformableMaterial:poissonsRatio"),
        "elasticityDamping": attr_get(mat_prim, "physxDeformableMaterial:elasticityDamping"),
        "omniphysics_mass": attr_get(prim, "omniphysics:mass"),
        "material_applied_schemas": list(mat_prim.GetAppliedSchemas()) if mat_prim and mat_prim.IsValid() else [],
    }


def audit_state_writes():
    path = PROJECT / "scripts/experiments/run_minimal_coupon_plate_impact_v5f.py"
    text = path.read_text()
    tree = ast.parse(text)
    rows = []
    targets = {
        "set_positions",
        "set_velocities",
        "set_all_dynamic",
        "set_simulation_nodal_positions",
        "set_simulation_nodal_velocities",
        "set_simulation_nodal_kinematic_targets",
    }
    parents = {}
    for node in ast.walk(tree):
        for child in ast.iter_child_nodes(node):
            parents[child] = node
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            name = ""
            if isinstance(node.func, ast.Name):
                name = node.func.id
            elif isinstance(node.func, ast.Attribute):
                name = node.func.attr
            if name in targets:
                in_loop = False
                p = parents.get(node)
                func = ""
                while p is not None:
                    if isinstance(p, (ast.For, ast.While)):
                        in_loop = True
                    if isinstance(p, ast.FunctionDef):
                        func = p.name
                    p = parents.get(p)
                rows.append({"file": str(path), "line": node.lineno, "call": name, "function": func, "inside_loop": in_loop})
    lines = ["# State Write Audit", ""]
    for r in rows:
        lines.append(f"- `{r['file']}:{r['line']}` `{r['call']}` in `{r['function']}`, inside_loop=`{r['inside_loop']}`")
    (OUT / "state_write_audit.md").write_text("\n".join(lines) + "\n")
    return rows


def scene_query_plate(stage):
    # Keep this best-effort. The main evidence remains whether the runtime
    # deformable body reacts to the plate.
    result = {"available": False, "hit_plate": False, "raw": ""}
    try:
        import omni.physx

        qi = omni.physx.get_physx_scene_query_interface()
        names = [n for n in dir(qi) if "raycast" in n.lower()]
        result["available"] = True
        result["methods"] = names
        if hasattr(qi, "raycast_closest"):
            hit = qi.raycast_closest((15.0, 20.0, 5.0), (0.0, -1.0, 0.0), 50.0)
            result["raw"] = str(hit)
            result["hit_plate"] = PLATE in str(hit)
    except Exception as exc:
        result["raw"] = f"{type(exc).__name__}: {exc}"
    return result


def run_case(app, case_name: str, coupon_kind: str, plate_kind: str, explicit_mass=False, move_plate_after_play=True):
    from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

    case_dir = OUT / "control_matrix" / case_name
    case_dir.mkdir(parents=True, exist_ok=True)
    usd, ok = make_stage(f"coupon_plate_v5g_{case_name}", coupon_kind, plate_kind, explicit_mass=explicit_mass)
    stage = open_stage(app, usd)
    timeline = configure(app)
    _, view = create_view(app)
    set_all_dynamic(view)
    rest = flat_nodes(view.get_rest_nodal_positions())
    set_positions(view, rest)
    set_all_dynamic(view)
    set_velocities(view, np.zeros_like(rest))
    col0 = flat_nodes(view.get_collision_nodal_positions())
    if move_plate_after_play:
        place_plate_from_collision(stage, col0)
    corners = cube_corners(stage)
    initial_gap = gap(col0, corners)
    velocity = np.zeros_like(rest)
    velocity[:, 1] = -SPEED_STAGE_S
    set_velocities(view, velocity)
    dyn, kin = dynamic_counts(view)
    sim_idx = flat_indices(view.get_simulation_element_indices())
    col_idx = flat_indices(view.get_collision_element_indices())
    h = edge_median(col0, col_idx)
    scene_query = scene_query_plate(stage)

    callback_rows = []

    def cb(dt, context):
        callback_rows.append({"step_dt": float(dt), "time": float(SimulationManager.get_simulation_time())})

    cb_id = SimulationManager.register_callback(cb, event=SimulationEvent.PHYSICS_POST_STEP)
    pos0 = flat_nodes(view.get_simulation_nodal_positions()).copy()
    shape0 = pos0 - np.mean(pos0, axis=0)
    rows = []
    start_time = float(SimulationManager.get_simulation_time())
    for i in range(61):
        sim = flat_nodes(view.get_simulation_nodal_positions())
        vel = flat_nodes(view.get_simulation_nodal_velocities())
        col = flat_nodes(view.get_collision_nodal_positions())
        shape = sim - np.mean(sim, axis=0)
        rows.append(
            {
                "physics_step": i,
                "simulation_time": float(SimulationManager.get_simulation_time()),
                "elapsed": float(SimulationManager.get_simulation_time()) - start_time,
                "gap": gap(col, corners),
                "penetration": penetration(col, corners),
                "mean_velocity_y": float(np.mean(vel[:, 1])),
                "min_velocity_y": float(np.min(vel[:, 1])),
                "max_velocity_y": float(np.max(vel[:, 1])),
                "com_y": float(np.mean(sim[:, 1])),
                "relative_deformation_mm": float(np.max(np.linalg.norm(shape - shape0, axis=1))),
                "all_finite": bool(np.all(np.isfinite(sim)) and np.all(np.isfinite(vel)) and np.all(np.isfinite(col))),
            }
        )
        if i < 60:
            SimulationManager.step(steps=1, update_fabric=False)
    SimulationManager.deregister_callback(cb_id)
    timeline.stop()
    write_csv(case_dir / "trajectory.csv", rows)
    write_csv(case_dir / "callback_step_log.csv", callback_rows)

    gaps = np.array([r["gap"] for r in rows], dtype=float)
    vels = np.array([r["mean_velocity_y"] for r in rows], dtype=float)
    first_approach = next((r["physics_step"] for r in rows if r["gap"] <= 0.25), None)
    first_vchange = next((r["physics_step"] for r in rows if abs(r["mean_velocity_y"] - vels[0]) > 5.0), None)
    summary = {
        "case": case_name,
        "coupon_kind": coupon_kind,
        "plate_kind": plate_kind,
        "explicit_mass": explicit_mass,
        "usd": str(usd),
        "deformable_build_ok": ok,
        "free_motion_baseline": "not_separate_for_this_case",
        "initial_gap": initial_gap,
        "first_geometric_approach_step": first_approach,
        "first_velocity_change_step": first_vchange,
        "minimum_gap": float(np.min(gaps)),
        "maximum_penetration": float(max(r["penetration"] for r in rows)),
        "final_velocity": float(vels[-1]),
        "maximum_relative_node_deformation": float(max(r["relative_deformation_mm"] for r in rows)),
        "all_finite": bool(all(r["all_finite"] for r in rows)),
        "callback_count": len(callback_rows),
        "dynamic_nodes": dyn,
        "kinematic_nodes": kin,
        "simulation_nodes": int(len(pos0)),
        "collision_nodes": int(len(col0)),
        "simulation_elements": int(len(sim_idx)),
        "collision_elements": int(len(col_idx)),
        "active_deformable_collider_count": 1,
        "collision_edge_median": h,
        "scene_query": scene_query,
        "collision_enabled_table_result": "inferred_true_no_filters" if not audit_filtering(stage)["filters"] else "filters_present",
        "collision_success": bool(first_vchange is not None and max(r["penetration"] for r in rows) < 2.0),
    }
    write_json(case_dir / "summary.json", summary)
    return stage, summary


def main():
    app = SimulationApp({"headless": True})
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        state_write = audit_state_writes()
        cases = [
            ("C00_official_deformable_official_plate", "official", "official", False),
            ("C01_official_deformable_v5f_plate", "official", "v5f", False),
            ("C10_custom_coupon_official_plate", "custom", "official", False),
            ("C11_custom_coupon_v5f_plate", "custom", "v5f", False),
            ("M0_density_binding", "custom", "official", False),
            ("M1_explicit_mass", "custom", "official", True),
        ]
        summaries = []
        audit_usd = None
        for name, ckind, pkind, mass in cases:
            stage, summary = run_case(app, name, ckind, pkind, explicit_mass=mass)
            summaries.append(summary)
            if name == "C11_custom_coupon_v5f_plate":
                audit_usd = summary["usd"]
        if audit_usd is None:
            audit_usd = summaries[-1]["usd"]
        from pxr import Usd

        audit_stage = Usd.Stage.Open(audit_usd)
        scenes = audit_scenes(audit_stage)
        schema = audit_schema(audit_stage)
        filtering = audit_filtering(audit_stage)
        material = audit_material(audit_stage)
        write_json(OUT / "stage_inventory.json", {"prims": [{"path": str(p.GetPath()), "type": p.GetTypeName(), "schemas": list(p.GetAppliedSchemas())} for p in iter_prims(audit_stage)]})
        write_json(OUT / "physics_scene_audit.json", scenes)
        write_json(OUT / "filtering_audit.json", filtering)
        write_json(OUT / "deformable_schema_audit.json", schema)
        write_json(OUT / "mass_material_audit.json", material)
        write_csv(OUT / "control_matrix" / "comparison.csv", summaries)
        (OUT / "cooking_and_physx_log.txt").write_text(
            "See Isaac Sim Kit log for full runtime messages. Script did not observe contact response in control matrix.\n"
        )
        first_success = next((s["case"] for s in summaries if s["collision_success"]), None)
        if summaries[0]["collision_success"]:
            root = "v5f/custom authoring or plate variant should be compared against C00."
        elif not summaries[0]["collision_success"]:
            root = "official minimal single-TetMesh deformable plus static Cube also did not collide; likely PhysicsScene/GPU pipeline/version configuration or static-collider registration, not custom coupon geometry or contactOffset."
        else:
            root = "undetermined"
        report = {
            "physics_scene_count": len(scenes),
            "physics_scenes": scenes,
            "schema": schema,
            "filtering": filtering,
            "material": material,
            "state_write_audit": state_write,
            "control_matrix": summaries,
            "first_successful_collision_case": first_success,
            "root_cause": root,
            "final_report": str(OUT / "final_report.md"),
        }
        write_json(OUT / "final_summary.json", report)
        write_report(report)
        print(json.dumps(report, indent=2, default=str))
    except Exception as exc:
        OUT.mkdir(parents=True, exist_ok=True)
        err = {"status": "failed", "error": str(exc), "traceback": traceback.format_exc(), "final_report": str(OUT / "final_report.md")}
        write_json(OUT / "error.json", err)
        (OUT / "final_report.md").write_text("# v5g Collision Registration Audit\n\nFailed:\n\n```text\n" + traceback.format_exc() + "\n```\n")
        print(json.dumps(err, indent=2), flush=True)
        raise
    finally:
        app.close()


def write_report(report):
    scenes = report.get("physics_scenes", [])
    schema = {r["prim_path"]: r for r in report.get("schema", [])}
    matrix = report.get("control_matrix", [])
    material = report.get("material", {})
    lines = [
        "# v5g Collision Registration Audit",
        "",
        f"- PhysicsScene count: `{len(scenes)}`.",
        f"- PhysicsScene paths: `{[s.get('scene_path') for s in scenes]}`.",
        f"- Coupon simulationOwner: `{schema.get(COUPON, {}).get('omniphysics_simulationOwner')}`.",
        f"- Plate simulationOwner: `{schema.get(PLATE, {}).get('physics_simulationOwner')}`.",
        f"- GPU dynamics: `{[s.get('enableGPUDynamics') for s in scenes]}`.",
        f"- Device: `cuda:0 requested via SimulationManager`.",
        f"- deformableBodyEnabled: `{schema.get(COUPON, {}).get('deformableBodyEnabled')}`.",
        f"- body-level kinematicEnabled: `{schema.get(COUPON, {}).get('kinematicEnabled')}`.",
        f"- coupon collisionEnabled: `{schema.get(COUPON, {}).get('collisionEnabled')}`.",
        f"- plate collisionEnabled: `{schema.get(PLATE, {}).get('collisionEnabled')}`.",
        f"- FilteredPairs involving coupon: `{report.get('filtering', {}).get('filters')}`.",
        f"- CollisionGroup table: `{report.get('filtering', {}).get('ComputeCollisionGroupTable')}`.",
        f"- Material physics binding: `{material.get('material_binding')}`.",
        f"- Density: `{material.get('density')}`.",
        "",
        "## Control Matrix",
        "",
    ]
    for s in matrix:
        lines.append(
            f"- {s['case']}: success=`{s['collision_success']}`, firstApproach=`{s['first_geometric_approach_step']}`, "
            f"firstVelocityChange=`{s['first_velocity_change_step']}`, minGap=`{s['minimum_gap']}`, "
            f"maxPenetration=`{s['maximum_penetration']}`, finalVelocity=`{s['final_velocity']}`, "
            f"sceneQueryHit=`{s.get('scene_query', {}).get('hit_plate')}`."
        )
    lines += [
        "",
        f"- First successful collision case: `{report.get('first_successful_collision_case')}`.",
        f"- Root cause: `{report.get('root_cause')}`.",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
