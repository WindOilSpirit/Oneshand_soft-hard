#!/usr/bin/env python3
"""Minimal zero-gravity coupon/plate impact with exact physics stepping.

Scope: one U1 millimeter-stage Volume Deformable coupon and one simple static
Box collider. No full finger, attachment, articulation, torque, friction scan,
solver scan, ping-pong ball, or formal render.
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
OUT = PROJECT / "results/diagnostic/runtime_validation_v5f_impact"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
DT = 0.002
TPS = 500
MPU = 0.001
SIZE_M = (0.03, 0.01, 0.01)
DESIRED_GAP_MM = 2.0
PLATE_THICKNESS_MM = 5.0
IMPACT_SPEED_STAGE_S = 50.0
TETS_ORIGINAL = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]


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


def points_stage(gap_mm: float = 1.0) -> np.ndarray:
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


def signed_tet_volume(points: np.ndarray, tet) -> float:
    p0, p1, p2, p3 = [points[i] for i in tet]
    return float(np.dot(p1 - p0, np.cross(p2 - p0, p3 - p0)) / 6.0)


def repair_tets(points: np.ndarray, tets):
    repaired, inverted = [], []
    for i, tet in enumerate(tets):
        if signed_tet_volume(points, tet) < 0:
            t = list(tet)
            t[0], t[1] = t[1], t[0]
            repaired.append(tuple(t))
            inverted.append(i)
        else:
            repaired.append(tet)
    return repaired, inverted


def make_stage(name: str, include_plate: bool, plate_center=None, contact_offset=None, rest_offset=None):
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

    mat_path = "/World/Materials/Ecoflex_v5f"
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
    mat_prim.CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(0.0)

    pts = points_stage(1.0)
    repaired, inverted = repair_tets(pts, TETS_ORIGINAL)
    tet = UsdGeom.TetMesh.Define(stage, "/World/Coupon")
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in pts])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in repaired])
    deformable_ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path("/World/Coupon"))
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(mat_prim))
    ensure_api_schema_name(tet.GetPrim(), "PhysxBaseDeformableBodyAPI")
    for attr_name, value in [
        ("physxDeformableBody:linearDamping", 0.0),
        ("physxDeformableBody:settlingDamping", 0.0),
        ("physxDeformableBody:settlingThreshold", 0.0),
        ("physxDeformableBody:sleepThreshold", 0.0),
    ]:
        tet.GetPrim().CreateAttribute(attr_name, Sdf.ValueTypeNames.Float).Set(value)
    tet.GetPrim().CreateAttribute("physxDeformableBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    tet.GetPrim().CreateAttribute("omniphysics:startsAsleep", Sdf.ValueTypeNames.Bool).Set(False)
    tet.GetPrim().CreateAttribute("omniphysics:kinematicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    if contact_offset is not None:
        tet.GetPrim().CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float).Set(float(contact_offset))
    if rest_offset is not None:
        tet.GetPrim().CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float).Set(float(rest_offset))

    if include_plate:
        center = np.asarray(plate_center if plate_center is not None else [15.0, -100.0, 5.0], dtype=float)
        dims = np.array([50.0, PLATE_THICKNESS_MM, 30.0], dtype=float)
        plate = UsdGeom.Cube.Define(stage, "/World/BottomPlate_v5f")
        plate.CreateSizeAttr(1.0)
        plate.AddTranslateOp().Set(Gf.Vec3d(*[float(x) for x in center]))
        plate.AddScaleOp().Set(Gf.Vec3d(*[float(x) for x in dims]))
        UsdPhysics.CollisionAPI.Apply(plate.GetPrim())
        if contact_offset is not None:
            plate.GetPrim().CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float).Set(float(contact_offset))
        if rest_offset is not None:
            plate.GetPrim().CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float).Set(float(rest_offset))

    stage.GetRootLayer().Save()
    return usd, {"deformable_ok": bool(deformable_ok), "inverted_tets_repaired": inverted}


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


def flat_nodes(value) -> np.ndarray:
    arr = to_numpy(value)
    if arr is None:
        raise RuntimeError("tensor returned None")
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=float).reshape(-1, 3)


def flat_indices(value) -> np.ndarray:
    arr = to_numpy(value)
    if arr is None:
        raise RuntimeError("tensor returned None")
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=int)


def create_view(pattern="/World/Coupon", app=None, retries=30):
    import omni.physics.tensors as tensors
    import omni.usd

    stage_id = omni.usd.get_context().get_stage_id()
    last_error = None
    for _ in range(retries):
        try:
            sim_view = tensors.create_simulation_view("warp", stage_id=stage_id)
            try:
                sim_view.set_subspace_roots("/")
            except Exception:
                pass
            body_view = sim_view.create_volume_deformable_body_view(pattern)
            count = int(getattr(body_view, "count", 0))
            ok = bool(body_view.check()) if hasattr(body_view, "check") else count > 0
            if count == 1 and ok:
                return sim_view, body_view
            last_error = f"empty_or_invalid count={count} check={ok}"
        except Exception as exc:
            last_error = f"{type(exc).__name__}: {exc}"
        if app is not None:
            app.update()
    raise RuntimeError(f"failed to create VolumeDeformableBodyView: {last_error}")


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


def configure_simulation(app):
    import omni.timeline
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
    app.update()
    return timeline


def open_stage(app, usd: Path):
    import omni.usd

    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd))
    for _ in range(10):
        app.update()
    return ctx.get_stage()


def cube_world_corners(stage, path: str) -> np.ndarray:
    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(path)
    half = float(UsdGeom.Cube(prim).GetSizeAttr().Get() or 1.0) * 0.5
    local = np.array([[x, y, z] for x in (-half, half) for y in (-half, half) for z in (-half, half)], dtype=float)
    cache = UsdGeom.XformCache()
    mat = cache.GetLocalToWorldTransform(prim)
    return np.asarray([[*mat.Transform(Gf.Vec3d(*p))] for p in local], dtype=float)


def aabb(points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    return np.min(pts, axis=0), np.max(pts, axis=0)


def read_attr_value(stage, path: str, name: str):
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        return "unavailable"
    attr = prim.GetAttribute(name)
    if not attr:
        return "unavailable"
    try:
        return attr.Get() if attr.HasAuthoredValueOpinion() else "unavailable"
    except Exception as exc:
        return f"error:{type(exc).__name__}:{exc}"


def active_collider_count(stage) -> int:
    from pxr import UsdPhysics

    return sum(1 for prim in stage.Traverse() if prim.HasAPI(UsdPhysics.CollisionAPI) and str(prim.GetPath()) == "/World/Coupon")


def collision_edge_median(collision_positions: np.ndarray, collision_indices: np.ndarray) -> float:
    edges = set()
    for tet in np.asarray(collision_indices, dtype=int).reshape(-1, 4):
        for i in range(4):
            for j in range(i + 1, 4):
                a, b = sorted((int(tet[i]), int(tet[j])))
                edges.add((a, b))
    lengths = [float(np.linalg.norm(collision_positions[a] - collision_positions[b])) for a, b in edges]
    return float(np.median(lengths)) if lengths else math.nan


def prepare_runtime_state(view, impact_axis: int):
    set_all_dynamic(view)
    rest = flat_nodes(view.get_rest_nodal_positions())
    set_positions(view, rest)
    set_all_dynamic(view)
    set_velocities(view, np.zeros_like(rest))
    dyn, kin = dynamic_counts(view)
    sim = flat_nodes(view.get_simulation_nodal_positions())
    col = flat_nodes(view.get_collision_nodal_positions())
    col_idx = flat_indices(view.get_collision_element_indices())
    sim_idx = flat_indices(view.get_simulation_element_indices())
    return {
        "rest": rest,
        "simulation_positions": sim,
        "collision_positions": col,
        "collision_indices": col_idx,
        "simulation_indices": sim_idx,
        "dynamic_node_count": dyn,
        "kinematic_node_count": kin,
        "impact_axis": impact_axis,
    }


def plate_center_from_collision_aabb(collision_positions: np.ndarray, axis: int, gap_mm: float) -> np.ndarray:
    mn, mx = aabb(collision_positions)
    center = (mn + mx) * 0.5
    plate_top = mn[axis] - gap_mm
    center[axis] = plate_top - PLATE_THICKNESS_MM / 2.0
    return center


def set_plate_center(stage, center: np.ndarray) -> None:
    from pxr import Gf

    prim = stage.GetPrimAtPath("/World/BottomPlate_v5f")
    attr = prim.GetAttribute("xformOp:translate")
    attr.Set(Gf.Vec3d(*[float(x) for x in center]))


def signed_gap_for_plate(collision_positions: np.ndarray, plate_corners: np.ndarray, axis: int) -> float:
    coupon_surface = float(np.min(collision_positions[:, axis]))
    plate_surface = float(np.max(plate_corners[:, axis]))
    return coupon_surface - plate_surface


def penetration_for_plate(collision_positions: np.ndarray, plate_corners: np.ndarray, axis: int) -> float:
    gap = signed_gap_for_plate(collision_positions, plate_corners, axis)
    return max(0.0, -gap)


def run_exact_steps(view, steps: int, out_dir: Path, plate_corners: np.ndarray | None, label: str, snapshot_steps=None):
    from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

    out_dir.mkdir(parents=True, exist_ok=True)
    axis = 1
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
    pos0 = flat_nodes(view.get_simulation_nodal_positions()).copy()
    col0 = flat_nodes(view.get_collision_nodal_positions()).copy()
    initial_shape = pos0 - np.mean(pos0, axis=0)
    rows = []
    snapshot_steps = set(snapshot_steps or [])
    snapshots: dict[int, tuple[np.ndarray, np.ndarray]] = {}
    start_time = float(SimulationManager.get_simulation_time())
    start_step = int(SimulationManager.get_num_physics_steps())

    for i in range(steps + 1):
        sim = flat_nodes(view.get_simulation_nodal_positions())
        vel = flat_nodes(view.get_simulation_nodal_velocities())
        col = flat_nodes(view.get_collision_nodal_positions())
        if i in snapshot_steps:
            snapshots[i] = (sim.copy(), col.copy())
        col_mn, col_mx = aabb(col)
        step_count = int(SimulationManager.get_num_physics_steps())
        time = float(SimulationManager.get_simulation_time())
        gap = math.nan if plate_corners is None else signed_gap_for_plate(col, plate_corners, axis)
        pen = 0.0 if plate_corners is None else penetration_for_plate(col, plate_corners, axis)
        rel_shape = sim - np.mean(sim, axis=0)
        rows.append(
            {
                "physics_step": i,
                "global_physics_step_count": step_count,
                "simulation_time": time,
                "elapsed_simulation_time": time - start_time,
                "simulation_COM_x": float(np.mean(sim[:, 0])),
                "simulation_COM_y": float(np.mean(sim[:, 1])),
                "simulation_COM_z": float(np.mean(sim[:, 2])),
                "collision_AABB_min_x": float(col_mn[0]),
                "collision_AABB_min_y": float(col_mn[1]),
                "collision_AABB_min_z": float(col_mn[2]),
                "collision_AABB_max_x": float(col_mx[0]),
                "collision_AABB_max_y": float(col_mx[1]),
                "collision_AABB_max_z": float(col_mx[2]),
                "coupon_collision_surface": float(col_mn[axis]),
                "plate_surface": "" if plate_corners is None else float(np.max(plate_corners[:, axis])),
                "signed_gap_mm": gap,
                "maximum_penetration_mm": pen,
                "mean_velocity_along_axis": float(np.mean(vel[:, axis])),
                "minimum_velocity_along_axis": float(np.min(vel[:, axis])),
                "maximum_velocity_along_axis": float(np.max(vel[:, axis])),
                "maximum_node_speed": float(np.max(np.linalg.norm(vel, axis=1))),
                "maximum_relative_node_displacement": float(np.max(np.linalg.norm(rel_shape - initial_shape, axis=1))),
                "relative_node_shape_error": float(np.max(np.linalg.norm(rel_shape - initial_shape, axis=1))),
                "COM_displacement_along_axis": float(np.mean(sim[:, axis]) - np.mean(pos0[:, axis])),
                "collision_surface_displacement_along_axis": float(col_mn[axis] - np.min(col0[:, axis])),
                "all_positions_finite": bool(np.all(np.isfinite(sim)) and np.all(np.isfinite(col))),
                "all_velocities_finite": bool(np.all(np.isfinite(vel))),
            }
        )
        if i < steps:
            before = int(SimulationManager.get_num_physics_steps())
            local_count = {"n": 0}

            def local_step_cb(step, total_steps):
                local_count["n"] += 1

            SimulationManager.step(steps=1, callback=local_step_cb, update_fabric=False)
            after = int(SimulationManager.get_num_physics_steps())
            if after - before != 1 or local_count["n"] != 1:
                rows[-1]["step_warning"] = f"advanced={after-before}, local_callback={local_count['n']}"

    SimulationManager.deregister_callback(cb_id)
    write_csv(out_dir / "trajectory.csv", rows)
    write_csv(out_dir / "callback_step_log.csv", callback_log)
    summary = summarize_trajectory(rows, plate_corners is not None)
    summary.update(
        {
            "start_time": start_time,
            "end_time": rows[-1]["simulation_time"],
            "authoritative_time_delta": rows[-1]["simulation_time"] - start_time,
            "start_step_count": start_step,
            "end_step_count": rows[-1]["global_physics_step_count"],
            "callback_count": len(callback_log),
        }
    )
    write_json(out_dir / "summary.json", summary)
    return rows, summary, snapshots


def summarize_trajectory(rows: list[dict], has_plate: bool) -> dict:
    final = rows[-1]
    velocities = np.array([float(r["mean_velocity_along_axis"]) for r in rows], dtype=float)
    gaps = np.array([float(r["signed_gap_mm"]) for r in rows], dtype=float) if has_plate else np.array([])
    first_close = None
    first_velocity_change = None
    if has_plate:
        for r in rows:
            if float(r["signed_gap_mm"]) <= 0.25:
                first_close = int(r["physics_step"])
                break
        pre = velocities[0]
        for r in rows:
            if abs(float(r["mean_velocity_along_axis"]) - pre) > 5.0:
                first_velocity_change = int(r["physics_step"])
                break
    return {
        "final_COM_displacement_along_axis_mm": float(final["COM_displacement_along_axis"]),
        "final_mean_velocity_along_axis_stage_s": float(final["mean_velocity_along_axis"]),
        "max_relative_node_shape_error_mm": float(max(float(r["maximum_relative_node_displacement"]) for r in rows)),
        "all_finite": bool(all(bool(r["all_positions_finite"]) and bool(r["all_velocities_finite"]) for r in rows)),
        "min_signed_gap_mm": None if not has_plate else float(np.min(gaps)),
        "max_penetration_mm": None if not has_plate else float(max(float(r["maximum_penetration_mm"]) for r in rows)),
        "first_close_step_gap_le_0p25mm": first_close,
        "first_velocity_change_step_gt_5mm_s": first_velocity_change,
        "pre_velocity_stage_s": float(velocities[0]),
        "post_velocity_stage_s": float(velocities[-1]),
    }


def create_debug_plot(path: Path, row: dict, plate_corners: np.ndarray, sim_nodes: np.ndarray, col_nodes: np.ndarray, title: str) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    path.parent.mkdir(parents=True, exist_ok=True)
    fig = plt.figure(figsize=(8, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.scatter(sim_nodes[:, 0], sim_nodes[:, 1], sim_nodes[:, 2], c="gold", s=45, label="simulation nodes")
    ax.scatter(col_nodes[:, 0], col_nodes[:, 1], col_nodes[:, 2], c="red", s=22, label="collision nodes")
    faces = [
        [0, 1, 3, 2],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 3, 7, 6],
        [0, 2, 6, 4],
        [1, 3, 7, 5],
    ]
    ax.add_collection3d(Poly3DCollection([[plate_corners[i] for i in f] for f in faces], alpha=0.25, facecolor="steelblue"))
    all_pts = np.vstack([sim_nodes, col_nodes, plate_corners])
    center = np.mean(all_pts, axis=0)
    radius = max(float(np.max(np.ptp(all_pts, axis=0))) * 0.6, 5.0)
    ax.set_xlim(center[0] - radius, center[0] + radius)
    ax.set_ylim(center[1] - radius, center[1] + radius)
    ax.set_zlim(center[2] - radius, center[2] + radius)
    ax.set_xlabel("X mm")
    ax.set_ylabel("Y mm")
    ax.set_zlabel("Z mm")
    ax.set_title(
        f"{title}\nstep={row['physics_step']} t={float(row['elapsed_simulation_time']):.4f}s "
        f"gap={float(row['signed_gap_mm']):.4f}mm v={float(row['mean_velocity_along_axis']):.3f}mm/s"
    )
    ax.legend(loc="upper right")
    plt.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def render_debug_images(out_dir: Path, rows: list[dict], plate_corners: np.ndarray, saved_states: dict[int, tuple[np.ndarray, np.ndarray]]) -> dict:
    if not rows or not saved_states:
        return {"status": "skipped", "reason": "no rows or states"}
    idx_initial = 0
    idx_final = rows[-1]["physics_step"]
    idx_contact = None
    for r in rows:
        if float(r["signed_gap_mm"]) <= 0.25:
            idx_contact = int(r["physics_step"])
            break
    if idx_contact is None:
        idx_contact = int(min(rows, key=lambda r: float(r["signed_gap_mm"]))["physics_step"])
    outputs = {}
    for name, idx, title in [
        ("initial_gap.png", idx_initial, "initial gap"),
        ("first_contact_or_closest.png", idx_contact, "first contact or closest"),
        ("final_state.png", idx_final, "final state"),
    ]:
        if idx not in saved_states:
            continue
        sim_nodes, col_nodes = saved_states[idx]
        row = next(r for r in rows if int(r["physics_step"]) == idx)
        path = out_dir / name
        create_debug_plot(path, row, plate_corners, sim_nodes, col_nodes, title)
        outputs[name] = str(path)
    return outputs


def run_case(app, label: str, include_plate: bool, steps: int, contact_offset=None, rest_offset=None, place_from_runtime=True):
    import omni.timeline

    usd, build_info2 = make_stage(
        f"coupon_v5f_{label}",
        include_plate=include_plate,
        # Keep the plate far away during SimulationApp warm-up. It is moved
        # from the measured stage's own runtime collision AABB immediately
        # before exact stepping starts.
        plate_center=None,
        contact_offset=contact_offset,
        rest_offset=rest_offset,
    )
    stage = open_stage(app, usd)
    timeline = configure_simulation(app)
    _, view = create_view(app=app)
    runtime = prepare_runtime_state(view, impact_axis=1)
    if include_plate and place_from_runtime:
        plate_center = plate_center_from_collision_aabb(runtime["collision_positions"], 1, DESIRED_GAP_MM)
        set_plate_center(stage, plate_center)
    plate_corners = cube_world_corners(stage, "/World/BottomPlate_v5f") if include_plate else None
    actual_gap = None if plate_corners is None else signed_gap_for_plate(runtime["collision_positions"], plate_corners, 1)
    if include_plate and not (1.5 <= actual_gap <= 2.5):
        timeline.stop()
        raise RuntimeError(f"{label}: actual gap {actual_gap} mm outside [1.5, 2.5]")
    velocity = np.zeros_like(runtime["rest"])
    velocity[:, 1] = -IMPACT_SPEED_STAGE_S
    set_velocities(view, velocity)
    immediate_vel = flat_nodes(view.get_simulation_nodal_velocities())

    saved_states = {0: (flat_nodes(view.get_simulation_nodal_positions()).copy(), flat_nodes(view.get_collision_nodal_positions()).copy())}
    rows, summary, snapshots = run_exact_steps(view, steps, OUT / label, plate_corners, label, snapshot_steps=[0, 20, 30, steps])
    saved_states.update(snapshots)
    image_outputs = {}
    if include_plate:
        image_outputs = render_debug_images(OUT / label, rows, plate_corners, saved_states)
    dyn, kin = dynamic_counts(view)
    from pxr import UsdPhysics
    col_pos = flat_nodes(view.get_collision_nodal_positions())
    col_idx = flat_indices(view.get_collision_element_indices())
    sim_pos = flat_nodes(view.get_simulation_nodal_positions())
    sim_idx = flat_indices(view.get_simulation_element_indices())
    summary.update(
        {
            "label": label,
            "usd": str(usd),
            "deformable_build_info": build_info2,
            "gravityMagnitude": read_attr_value(stage, "/World/PhysicsScene", "physics:gravityMagnitude"),
            "upAxis": "Y",
            "physics_dt": DT,
            "timeStepsPerSecond": TPS,
            "dynamic_node_count": dyn,
            "kinematic_node_count": kin,
            "simulation_node_count": int(len(sim_pos)),
            "collision_node_count": int(len(col_pos)),
            "simulation_element_count": int(len(sim_idx)),
            "collision_element_count": int(len(col_idx)),
            "active_deformable_collider_count": active_collider_count(stage),
            "plate_collision_api": bool(include_plate and stage.GetPrimAtPath("/World/BottomPlate_v5f").HasAPI(UsdPhysics.CollisionAPI)),
            "plate_has_rigidbody_api": bool(include_plate and stage.GetPrimAtPath("/World/BottomPlate_v5f").HasAPI(UsdPhysics.RigidBodyAPI)),
            "initial_actual_gap_mm": actual_gap,
            "immediate_velocity_along_axis": float(np.mean(immediate_vel[:, 1])),
            "rigid_contactOffset": read_attr_value(stage, "/World/BottomPlate_v5f", "physxCollision:contactOffset") if include_plate else "not_applicable",
            "rigid_restOffset": read_attr_value(stage, "/World/BottomPlate_v5f", "physxCollision:restOffset") if include_plate else "not_applicable",
            "deformable_contactOffset": read_attr_value(stage, "/World/Coupon", "physxCollision:contactOffset"),
            "deformable_restOffset": read_attr_value(stage, "/World/Coupon", "physxCollision:restOffset"),
            "collision_edge_median_mm": collision_edge_median(runtime["collision_positions"], runtime["collision_indices"]),
            "plate_center_mm": None if plate_corners is None else np.mean(plate_corners, axis=0).tolist(),
            "plate_AABB_min_mm": None if plate_corners is None else np.min(plate_corners, axis=0).tolist(),
            "plate_AABB_max_mm": None if plate_corners is None else np.max(plate_corners, axis=0).tolist(),
            "initial_collision_AABB_min_mm": np.min(runtime["collision_positions"], axis=0).tolist(),
            "initial_collision_AABB_max_mm": np.max(runtime["collision_positions"], axis=0).tolist(),
            "debug_images": image_outputs,
        }
    )
    write_json(OUT / label / "summary.json", summary)
    timeline.stop()
    return rows, summary


def attempted_collision_success(summary: dict) -> bool:
    if not summary.get("all_finite"):
        return False
    first_close = summary.get("first_close_step_gap_le_0p25mm")
    first_change = summary.get("first_velocity_change_step_gt_5mm_s")
    min_gap = summary.get("min_signed_gap_mm")
    max_pen = summary.get("max_penetration_mm")
    rel = summary.get("max_relative_node_shape_error_mm")
    if first_close is None or first_change is None or min_gap is None or max_pen is None:
        return False
    return bool(first_close <= 35 and first_change <= 45 and max_pen < 2.0 and rel > 1e-5)


def main():
    app = SimulationApp({"headless": True})
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        comparison = []

        b0_rows, b0 = run_case(app, "baseline_free_motion", include_plate=False, steps=50)
        b0_pass = (
            abs(b0["final_COM_displacement_along_axis_mm"] - (-5.0)) <= 0.25
            and abs(b0["final_mean_velocity_along_axis_stage_s"] - (-50.0)) <= 2.5
            and b0["callback_count"] == 50
            and abs(b0["authoritative_time_delta"] - 0.1) <= 1e-6
            and b0["all_finite"]
        )
        comparison.append({"case": "B0", "attempt": "baseline_free_motion", "success": b0_pass, **b0})
        if not b0_pass:
            report = {"status": "stopped_after_baseline_failure", "baseline": b0, "final_report": str(OUT / "final_report.md")}
            write_json(OUT / "final_summary.json", report)
            write_csv(OUT / "comparison.csv", comparison)
            write_report(report)
            print(json.dumps(report, indent=2, default=str))
            return

        rows0, a0 = run_case(app, "impact_attempt_0", include_plate=True, steps=60)
        success0 = attempted_collision_success(a0)
        comparison.append({"case": "A0", "attempt": "automatic_contact_parameters", "success": success0, **a0})
        success_summary = a0 if success0 else None
        success_attempt = "impact_attempt_0" if success0 else None

        if not success0:
            rows1, a1 = run_case(app, "impact_attempt_1", include_plate=True, steps=60)
            success1 = attempted_collision_success(a1)
            comparison.append({"case": "A1", "attempt": "collision_hierarchy_recheck", "success": success1, **a1})
            if success1:
                success_summary = a1
                success_attempt = "impact_attempt_1"
            else:
                h = a1.get("collision_edge_median_mm") or math.nan
                offsets = []
                if math.isfinite(h):
                    offsets = [0.1 * h, 0.25 * h]
                attempt2_summaries = []
                for idx, offset in enumerate(offsets):
                    rows2, a2 = run_case(
                        app,
                        f"impact_attempt_2_offset_{idx}",
                        include_plate=True,
                        steps=60,
                        contact_offset=offset,
                        rest_offset=0.0,
                    )
                    success2 = attempted_collision_success(a2)
                    comparison.append({"case": f"A2_{idx}", "attempt": f"contactOffset_{offset}", "success": success2, **a2})
                    attempt2_summaries.append(a2)
                    if success2:
                        success_summary = a2
                        success_attempt = f"impact_attempt_2_offset_{idx}"
                        break

        write_csv(OUT / "comparison.csv", comparison)
        report = {
            "status": "completed",
            "baseline_free_motion_pass": b0_pass,
            "effective_collision": bool(success_summary is not None),
            "first_success_attempt": success_attempt,
            "baseline": b0,
            "selected_impact": success_summary if success_summary is not None else comparison[-1],
            "theoretical_contact_step": int(round((DESIRED_GAP_MM / IMPACT_SPEED_STAGE_S) / DT)),
            "theoretical_contact_time_s": DESIRED_GAP_MM / IMPACT_SPEED_STAGE_S,
            "final_report": str(OUT / "final_report.md"),
        }
        write_json(OUT / "final_summary.json", report)
        write_report(report)
        print(json.dumps(report, indent=2, default=str))
    except Exception as exc:
        OUT.mkdir(parents=True, exist_ok=True)
        err = {"status": "failed", "error": str(exc), "traceback": traceback.format_exc(), "final_report": str(OUT / "final_report.md")}
        write_json(OUT / "error.json", err)
        (OUT / "final_report.md").write_text("# v5f Minimal Coupon Plate Impact\n\nFailed:\n\n```text\n" + traceback.format_exc() + "\n```\n")
        print(json.dumps(err, indent=2), flush=True)
        raise
    finally:
        app.close()


def write_report(report: dict) -> None:
    baseline = report.get("baseline", {})
    impact = report.get("selected_impact", {}) or {}
    lines = [
        "# v5f Minimal Coupon Plate Impact",
        "",
        f"- Status: `{report.get('status')}`.",
        f"- Baseline free motion pass: `{report.get('baseline_free_motion_pass')}`.",
        f"- Effective collision: `{report.get('effective_collision')}`.",
        f"- First success attempt: `{report.get('first_success_attempt')}`.",
        f"- Theoretical contact step: `{report.get('theoretical_contact_step')}`.",
        f"- Theoretical contact time: `{report.get('theoretical_contact_time_s')}` s.",
        "",
        "## Baseline",
        "",
        f"- 50-step displacement: `{baseline.get('final_COM_displacement_along_axis_mm')}` mm.",
        f"- Final velocity: `{baseline.get('final_mean_velocity_along_axis_stage_s')}` stage_units/s.",
        f"- Callback count: `{baseline.get('callback_count')}`.",
        f"- Authoritative time delta: `{baseline.get('authoritative_time_delta')}` s.",
        "",
        "## Impact",
        "",
        f"- Initial actual gap: `{impact.get('initial_actual_gap_mm')}` mm.",
        f"- Plate collider valid: `{impact.get('plate_collision_api')}`.",
        f"- Plate has dynamic RigidBodyAPI: `{impact.get('plate_has_rigidbody_api')}`.",
        f"- Deformable collider count: `{impact.get('active_deformable_collider_count')}`.",
        f"- Collision nodes/elements: `{impact.get('collision_node_count')}` / `{impact.get('collision_element_count')}`.",
        f"- Automatic/selected rigid contactOffset: `{impact.get('rigid_contactOffset')}`.",
        f"- Automatic/selected deformable contactOffset: `{impact.get('deformable_contactOffset')}`.",
        f"- First close step: `{impact.get('first_close_step_gap_le_0p25mm')}`.",
        f"- First velocity-change step: `{impact.get('first_velocity_change_step_gt_5mm_s')}`.",
        f"- Min signed gap: `{impact.get('min_signed_gap_mm')}` mm.",
        f"- Max penetration: `{impact.get('max_penetration_mm')}` mm.",
        f"- Pre/post velocity: `{impact.get('pre_velocity_stage_s')}` / `{impact.get('post_velocity_stage_s')}` stage_units/s.",
        f"- Max relative node deformation: `{impact.get('max_relative_node_shape_error_mm')}` mm.",
        f"- Debug images: `{impact.get('debug_images')}`.",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
