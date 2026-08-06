#!/usr/bin/env python3
"""Calibrate coupon runtime state, tensor velocity units, and minimal collision.

Scope: coupon-only Volume Deformable runtime state. No full finger, attachment,
articulation, torque, friction scan, solver scan, PLA mass work, or formal render.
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
OUT = PROJECT / "results/diagnostic/runtime_validation_v5d_state"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
DT = 0.002
TPS = 500
MPU = 0.001
SIZE_M = (0.03, 0.01, 0.01)
TETS_ORIGINAL = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]
VIEW_CREATION_LOG: list[dict] = []


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str))


def write_csv(path: Path, rows: list[dict], fieldnames: list[str] | None = None) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if fieldnames is None:
        keys = []
        for r in rows:
            for k in r:
                if k not in keys:
                    keys.append(k)
        fieldnames = keys
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(rows)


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


def repair_tets(points, tets):
    repaired = []
    inverted = []
    for i, tet in enumerate(tets):
        if signed_tet_volume(points, tet) < 0:
            a = list(tet)
            a[0], a[1] = a[1], a[0]
            repaired.append(tuple(a))
            inverted.append(i)
        else:
            repaired.append(tet)
    return repaired, inverted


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
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=float).reshape(-1, 3)


def flat_indices(value):
    arr = to_numpy(value)
    if arr is None:
        return None
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=int)


def stats(points):
    if points is None:
        return {"available": False}
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    mn = np.min(pts, axis=0)
    mx = np.max(pts, axis=0)
    return {
        "available": True,
        "min_xyz": mn.tolist(),
        "max_xyz": mx.tolist(),
        "com_xyz": np.mean(pts, axis=0).tolist(),
        "extent_xyz": (mx - mn).tolist(),
        "all_finite": bool(np.all(np.isfinite(pts))),
    }


def make_stage(name: str, include_plate=False, gap_mm=2.0, contact_offset=None):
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
    mat_path = "/World/Materials/Ecoflex_v5d"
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
    pts = points_stage(1.0)
    repaired, inverted = repair_tets(pts, TETS_ORIGINAL)
    tet = UsdGeom.TetMesh.Define(stage, "/World/Coupon")
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in pts])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in repaired])
    ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path("/World/Coupon"))
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(stage.GetPrimAtPath(mat_path)))
    if contact_offset is not None:
        tet.GetPrim().CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float).Set(float(contact_offset))
    if include_plate:
        # Temporary far plate; after Tensor readback, it is repositioned.
        plate = UsdGeom.Cube.Define(stage, "/World/BottomPlate_v5d")
        plate.CreateSizeAttr(1.0)
        plate.AddTranslateOp().Set(Gf.Vec3d(15.0, -100.0, 5.0))
        plate.AddScaleOp().Set(Gf.Vec3d(40.0, 5.0, 40.0))
        UsdPhysics.CollisionAPI.Apply(plate.GetPrim())
        # Static collider: intentionally no RigidBodyAPI.
    stage.GetRootLayer().Save()
    return usd, ok, inverted


def set_plate_from_tensor(stage, tensor_pts, gap_mm=2.0):
    from pxr import Gf

    axis = 1
    mn = np.min(tensor_pts, axis=0)
    mx = np.max(tensor_pts, axis=0)
    center = (mn + mx) * 0.5
    top = float(mn[axis] - gap_mm)
    center[axis] = top - 2.5
    dims = np.maximum(mx - mn, np.array([40.0, 40.0, 40.0]))
    dims[axis] = 5.0
    prim = stage.GetPrimAtPath("/World/BottomPlate_v5d")
    prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*[float(v) for v in center]))
    prim.GetAttribute("xformOp:scale").Set(Gf.Vec3d(*[float(v) for v in dims]))
    return {"center": center.tolist(), "dims": dims.tolist(), "top_y": top}


def cube_world_corners(stage, path):
    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(path)
    half = float(UsdGeom.Cube(prim).GetSizeAttr().Get() or 1.0) * 0.5
    local = np.array([[x, y, z] for x in (-half, half) for y in (-half, half) for z in (-half, half)], dtype=float)
    cache = UsdGeom.XformCache()
    mat = cache.GetLocalToWorldTransform(prim)
    out = []
    for p in local:
        q = mat.Transform(Gf.Vec3d(*p))
        out.append([q[0], q[1], q[2]])
    return np.asarray(out, dtype=float)


def create_view(pattern="/World/Coupon", app=None, retries=30):
    import omni.physics.tensors as tensors
    import omni.usd

    last_error = None
    ctx = omni.usd.get_context()
    stage_id = ctx.get_stage_id()
    for attempt in range(retries):
        try:
            sim_view = tensors.create_simulation_view("warp", stage_id=stage_id)
            try:
                sim_view.set_subspace_roots("/")
            except Exception:
                pass
            body_view = sim_view.create_volume_deformable_body_view(pattern)
            count = int(getattr(body_view, "count", 0))
            ok = bool(body_view.check()) if hasattr(body_view, "check") else count > 0
            VIEW_CREATION_LOG.append(
                {
                    "attempt": attempt,
                    "stage_id": stage_id,
                    "pattern": pattern,
                    "count": count,
                    "check": ok,
                    "status": "ok",
                }
            )
            if count > 0 and ok:
                return sim_view, body_view
            last_error = f"empty_or_invalid_view count={count} check={ok}"
        except Exception as exc:
            last_error = f"{type(exc).__name__}: {exc}"
            VIEW_CREATION_LOG.append(
                {
                    "attempt": attempt,
                    "stage_id": stage_id,
                    "pattern": pattern,
                    "status": "failed",
                    "error": last_error,
                }
            )
        if app is not None:
            app.update()
    raise RuntimeError(f"Could not create low-level VolumeDeformableBodyView for {pattern}: {last_error}")


def call(view, name, *args):
    if not hasattr(view, name):
        raise AttributeError(name)
    return getattr(view, name)(*args)


def read_state(view):
    data = {"errors": {}}
    for key, method, flatten in [
        ("simulation_positions", "get_simulation_nodal_positions", flat_nodes),
        ("simulation_velocities", "get_simulation_nodal_velocities", flat_nodes),
        ("rest_positions", "get_rest_nodal_positions", flat_nodes),
        ("collision_positions", "get_collision_nodal_positions", flat_nodes),
        ("simulation_indices", "get_simulation_element_indices", flat_indices),
        ("rest_indices", "get_rest_element_indices", flat_indices),
        ("collision_indices", "get_collision_element_indices", flat_indices),
        ("kinematic_targets", "get_simulation_nodal_kinematic_targets", to_numpy),
    ]:
        try:
            data[key] = flatten(call(view, method))
        except Exception as exc:
            data[key] = None
            data["errors"][key] = f"{type(exc).__name__}: {exc}"
    return data


def write_api_inventory(sim_view, body_view):
    lines = ["# API inventory", "", "## SimulationView", ""]
    lines.extend([x for x in dir(sim_view) if "deformable" in x.lower() or "subspace" in x.lower() or "update" in x.lower()])
    lines += ["", "## VolumeDeformableBodyView", ""]
    lines.extend([x for x in dir(body_view) if "nodal" in x.lower() or "mesh" in x.lower() or "kinematic" in x.lower() or "count" in x.lower() or "prim" in x.lower()])
    lines += ["", "## View Creation Log", ""]
    lines.extend(json.dumps(row, default=str) for row in VIEW_CREATION_LOG)
    (OUT / "api_inventory.txt").write_text("\n".join(lines) + "\n")


def lifecycle_row(label, view=None, note=""):
    if view is None:
        return {
            "label": label,
            "view_count": "unavailable",
            "simulation_node_count": "unavailable",
            "collision_node_count": "unavailable",
            "simulation_element_count": "unavailable",
            "collision_element_count": "unavailable",
            "sim_min_y": "",
            "sim_max_y": "",
            "sim_com_y": "",
            "vel_mean_y": "",
            "vel_max_abs": "",
            "rest_min_y": "",
            "rest_max_y": "",
            "rest_com_y": "",
            "kinematic_enabled_count": "",
            "all_finite": "",
            "note": note,
        }
    s = read_state(view)
    pos = s["simulation_positions"]
    vel = s["simulation_velocities"]
    rest = s["rest_positions"]
    kin = s["kinematic_targets"]
    sim_idx = s["simulation_indices"]
    col_idx = s["collision_indices"]
    col_pos = s["collision_positions"]
    finite = True
    for arr in [pos, vel, rest]:
        if arr is not None:
            finite = finite and bool(np.all(np.isfinite(arr)))
    kin_count = "unavailable"
    if kin is not None:
        arr = np.asarray(kin)
        try:
            # The low-level API uses 1 for dynamic nodes and 0 for kinematic targets.
            kin_count = int(np.count_nonzero(arr.reshape(-1, arr.shape[-1])[:, -1] <= 0.5))
        except Exception:
            kin_count = "parse_failed"
    return {
        "label": label,
        "view_count": getattr(view, "count", "unavailable"),
        "simulation_node_count": 0 if pos is None else len(pos),
        "collision_node_count": 0 if col_pos is None else len(col_pos),
        "simulation_element_count": 0 if sim_idx is None else len(sim_idx),
        "collision_element_count": 0 if col_idx is None else len(col_idx),
        "sim_min_y": "" if pos is None else float(np.min(pos[:, 1])),
        "sim_max_y": "" if pos is None else float(np.max(pos[:, 1])),
        "sim_com_y": "" if pos is None else float(np.mean(pos[:, 1])),
        "vel_mean_y": "" if vel is None else float(np.mean(vel[:, 1])),
        "vel_max_abs": "" if vel is None else float(np.max(np.linalg.norm(vel, axis=1))),
        "rest_min_y": "" if rest is None else float(np.min(rest[:, 1])),
        "rest_max_y": "" if rest is None else float(np.max(rest[:, 1])),
        "rest_com_y": "" if rest is None else float(np.mean(rest[:, 1])),
        "kinematic_enabled_count": kin_count,
        "all_finite": finite,
        "note": note + (" errors=" + json.dumps(s["errors"]) if s["errors"] else ""),
    }


def set_positions(view, pts):
    import warp as wp

    arr = np.asarray(pts, dtype=np.float32).reshape(1, -1, 3)
    indices = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    call(view, "set_simulation_nodal_positions", wp.array(arr, dtype=wp.float32, device="cuda"), indices)


def set_velocities(view, vel):
    import warp as wp

    arr = np.asarray(vel, dtype=np.float32).reshape(1, -1, 3)
    indices = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    call(view, "set_simulation_nodal_velocities", wp.array(arr, dtype=wp.float32, device="cuda"), indices)


def kinematic_info(kin):
    if kin is None:
        return {"available": False, "enabled_count": "unavailable", "all_dynamic": False}
    arr = np.asarray(kin, dtype=float).reshape(-1, np.asarray(kin).shape[-1])
    flags = arr[:, -1]
    # Isaac Sim 6.0 tensor docs: last element is 1 for dynamic nodes, 0 for kinematic targets.
    return {
        "available": True,
        "enabled_count": int(np.count_nonzero(flags <= 0.5)),
        "dynamic_count": int(np.count_nonzero(flags > 0.5)),
        "all_dynamic": bool(np.all(flags > 0.5)),
        "flags": flags.tolist(),
    }


def set_all_nodes_dynamic(view):
    import warp as wp

    pos = flat_nodes(call(view, "get_simulation_nodal_positions"))
    targets = np.zeros((1, len(pos), 4), dtype=np.float32)
    targets[0, :, :3] = pos.astype(np.float32)
    targets[0, :, 3] = 1.0
    indices = wp.array(np.array([0], dtype=np.uint32), dtype=wp.uint32, device="cuda")
    call(view, "set_simulation_nodal_kinematic_targets", wp.array(targets, dtype=wp.float32, device="cuda"), indices)


def write_kinematic_targets_csv(path: Path, kin) -> None:
    rows = []
    if kin is not None:
        arr = np.asarray(kin, dtype=float).reshape(-1, np.asarray(kin).shape[-1])
        for i, row in enumerate(arr):
            flag = float(row[-1])
            rows.append(
                {
                    "node_index": i,
                    "target_x": float(row[0]),
                    "target_y": float(row[1]),
                    "target_z": float(row[2]),
                    "raw_flag": flag,
                    "dynamic_or_kinematic_flag": "dynamic" if flag > 0.5 else "kinematic",
                }
            )
    write_csv(path, rows, ["node_index", "target_x", "target_y", "target_z", "raw_flag", "dynamic_or_kinematic_flag"])


def run_lifecycle(app):
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager

    usd, ok, inverted = make_stage("coupon_state_lifecycle_v5d", include_plate=False)
    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd))
    for _ in range(10):
        app.update()
    stage = ctx.get_stage()
    physx_scene = PhysxScene("/World/PhysicsScene")
    if hasattr(physx_scene, "set_steps_per_second"):
        physx_scene.set_steps_per_second(TPS)
    else:
        physx_scene.set_dt(DT)
    SimulationManager.set_backend("warp")
    SimulationManager.set_device("cuda:0")
    SimulationManager.set_default_physics_scene("/World/PhysicsScene")
    rows = [lifecycle_row("L0_before_timeline_play", None, "low-level view not valid before play")]
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    rows.append(lifecycle_row("L1_after_play_before_physics_step", None, "view intentionally not created yet"))
    for _ in range(5):
        app.update()
    rows.append(lifecycle_row("L2_after_first_physics_tick", None, "view intentionally not created yet"))
    sim_view, body_view = create_view(app=app)
    write_api_inventory(sim_view, body_view)
    rows.append(lifecycle_row("L3_after_tensor_view_creation", body_view))
    first_state = read_state(body_view)
    write_kinematic_targets_csv(OUT / "kinematic_targets_before_fix.csv", first_state.get("kinematic_targets"))
    if not kinematic_info(first_state.get("kinematic_targets"))["all_dynamic"]:
        set_all_nodes_dynamic(body_view)
        rows.append(lifecycle_row("L3b_after_explicit_dynamic_kinematic_targets", body_view))
    state = read_state(body_view)
    write_kinematic_targets_csv(OUT / "kinematic_targets_after_fix.csv", state.get("kinematic_targets"))
    rest = state["rest_positions"]
    if rest is not None:
        set_positions(body_view, rest)
    rows.append(lifecycle_row("L4_after_set_simulation_positions", body_view))
    if rest is not None:
        zvel = np.zeros_like(rest)
        set_velocities(body_view, zvel)
    rows.append(lifecycle_row("L5_after_set_simulation_velocities", body_view))
    app.update()
    rows.append(lifecycle_row("L6_after_one_physics_tick", body_view))
    for _ in range(9):
        app.update()
    rows.append(lifecycle_row("L7_after_ten_physics_ticks", body_view))
    timeline.stop()
    return rows, state, stage, ok, inverted


def audit_topology(stage, state):
    from pxr import UsdGeom, UsdPhysics

    local_pts = np.asarray(UsdGeom.TetMesh(stage.GetPrimAtPath("/World/Coupon")).GetPointsAttr().Get(), dtype=float)
    authored = np.asarray(UsdGeom.TetMesh(stage.GetPrimAtPath("/World/Coupon")).GetTetVertexIndicesAttr().Get(), dtype=int)
    sim_idx = state.get("simulation_indices")
    rest_idx = state.get("rest_indices")
    sim_pos = state.get("simulation_positions")
    rest_pos = state.get("rest_positions")
    rows = []
    n = len(authored)
    for i in range(n):
        si = authored[i] if sim_idx is None or len(sim_idx) <= i else sim_idx[i]
        ri = authored[i] if rest_idx is None or len(rest_idx) <= i else rest_idx[i]
        sp = sim_pos if sim_pos is not None else local_pts
        rp = rest_pos if rest_pos is not None else local_pts
        rows.append(
            {
                "tet_index": i,
                "simulation_indices": si.tolist(),
                "rest_indices": ri.tolist(),
                "simulation_signed_volume": signed_tet_volume(sp, si),
                "rest_signed_volume": signed_tet_volume(rp, ri),
                "indices_identical": bool(np.array_equal(si, ri)),
                "orientation_identical": bool(np.sign(signed_tet_volume(sp, si)) == np.sign(signed_tet_volume(rp, ri))),
            }
        )
    max_diff = None
    com_diff = None
    rigid_translation = None
    if sim_pos is not None and rest_pos is not None and sim_pos.shape == rest_pos.shape:
        diffs = sim_pos - rest_pos
        max_diff = float(np.max(np.linalg.norm(diffs, axis=1)))
        com_diff = (np.mean(sim_pos, axis=0) - np.mean(rest_pos, axis=0)).tolist()
        rigid_translation = bool(np.max(np.linalg.norm(diffs - np.mean(diffs, axis=0), axis=1)) < 1e-3)
    topo = {
        "tet_rows": rows,
        "simulation_rest_indices_all_identical": all(r["indices_identical"] for r in rows),
        "simulation_rest_orientation_all_identical": all(r["orientation_identical"] for r in rows),
        "simulation_rest_position_max_node_diff": max_diff,
        "simulation_rest_com_diff": com_diff,
        "simulation_rest_difference_is_rigid_translation": rigid_translation,
        "stage_collision_api_on_coupon": stage.GetPrimAtPath("/World/Coupon").HasAPI(UsdPhysics.CollisionAPI),
    }
    write_json(OUT / "topology_audit.json", topo)
    return topo


def audit_collision(stage, state):
    from pxr import Usd, UsdPhysics

    colliders = []
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            colliders.append(str(prim.GetPath()))
    col_pos = state.get("collision_positions")
    col_idx = state.get("collision_indices")
    audit = {
        "active_deformable_collider_count": 1 if "/World/Coupon" in colliders else 0,
        "collision_api_prim_paths": colliders,
        "collision_node_count": 0 if col_pos is None else len(col_pos),
        "collision_element_count": 0 if col_idx is None else len(col_idx),
        "collision_node_AABB": stats(col_pos),
        "collision_element_topology": None if col_idx is None else np.asarray(col_idx).tolist(),
        "single_mesh_volume_deformable": True,
        "api_errors": state.get("errors", {}),
    }
    write_json(OUT / "collision_mesh_audit.json", audit)
    return audit


def run_free_translation(app, raw_velocity: float, out_dir: Path):
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager

    usd, _, _ = make_stage(f"coupon_free_translation_v5d_raw_{str(raw_velocity).replace('-', 'm').replace('.', 'p')}", include_plate=False)
    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd))
    for _ in range(10):
        app.update()
    physx_scene = PhysxScene("/World/PhysicsScene")
    if hasattr(physx_scene, "set_steps_per_second"):
        physx_scene.set_steps_per_second(TPS)
    SimulationManager.set_backend("warp")
    SimulationManager.set_device("cuda:0")
    SimulationManager.set_default_physics_scene("/World/PhysicsScene")
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(5):
        app.update()
    _, view = create_view(app=app)
    set_all_nodes_dynamic(view)
    rest = read_state(view)["rest_positions"]
    set_positions(view, rest)
    set_velocities(view, np.zeros_like(rest))
    stable_rows = []
    initial = flat_nodes(call(view, "get_simulation_nodal_positions"))
    for i in range(5):
        pos = flat_nodes(call(view, "get_simulation_nodal_positions"))
        vel = flat_nodes(call(view, "get_simulation_nodal_velocities"))
        stable_rows.append({"phase": "zero_velocity_stability", "step": i, "COM_y": float(np.mean(pos[:, 1])), "vel_mean_y": float(np.mean(vel[:, 1]))})
        app.update()
    before_vel = flat_nodes(call(view, "get_simulation_nodal_velocities"))
    vel_cmd = np.zeros_like(rest)
    vel_cmd[:, 1] = raw_velocity
    set_velocities(view, vel_cmd)
    after_set = flat_nodes(call(view, "get_simulation_nodal_velocities"))
    pos0 = flat_nodes(call(view, "get_simulation_nodal_positions"))
    rows = []
    prev_com = float(np.mean(pos0[:, 1]))
    for step in range(11):
        if step > 0:
            app.update()
        pos = flat_nodes(call(view, "get_simulation_nodal_positions"))
        vel = flat_nodes(call(view, "get_simulation_nodal_velocities"))
        com = float(np.mean(pos[:, 1]))
        rows.append(
            {
                "time": step * DT,
                "commanded_raw_velocity": raw_velocity,
                "readback_raw_velocity": float(np.mean(vel[:, 1])),
                "COM_y": com,
                "delta_COM_y_per_step": com - prev_com if step > 0 else 0.0,
                "total_COM_displacement": com - float(np.mean(pos0[:, 1])),
                "all_finite": bool(np.all(np.isfinite(pos)) and np.all(np.isfinite(vel))),
            }
        )
        prev_com = com
    timeline.stop()
    out_dir.mkdir(parents=True, exist_ok=True)
    write_csv(out_dir / "trajectory.csv", rows)
    write_json(
        out_dir / "summary.json",
        {
            "raw_velocity": raw_velocity,
            "set_before_velocity_mean_y": float(np.mean(before_vel[:, 1])),
            "immediate_readback_mean_y": float(np.mean(after_set[:, 1])),
            "first_tick_readback_mean_y": rows[1]["readback_raw_velocity"] if len(rows) > 1 else None,
            "tenth_tick_readback_mean_y": rows[-1]["readback_raw_velocity"],
            "ten_step_displacement_mm": rows[-1]["total_COM_displacement"],
            "velocity_overwritten_after_first_tick": abs(rows[1]["readback_raw_velocity"] - raw_velocity) > max(1e-6, abs(raw_velocity) * 0.1) if len(rows) > 1 else None,
            "zero_velocity_stability": stable_rows,
        },
    )
    return rows


def run_minimal_impact(app, velocity_raw: float):
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import PhysxScene, SimulationManager

    out_dir = OUT / "minimal_impact"
    out_dir.mkdir(parents=True, exist_ok=True)
    usd, _, _ = make_stage("coupon_minimal_impact_v5d", include_plate=True, contact_offset=None)
    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd))
    for _ in range(10):
        app.update()
    stage = ctx.get_stage()
    physx_scene = PhysxScene("/World/PhysicsScene")
    if hasattr(physx_scene, "set_steps_per_second"):
        physx_scene.set_steps_per_second(TPS)
    SimulationManager.set_backend("warp")
    SimulationManager.set_device("cuda:0")
    SimulationManager.set_default_physics_scene("/World/PhysicsScene")
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(5):
        app.update()
    _, view = create_view(app=app)
    set_all_nodes_dynamic(view)
    rest = read_state(view)["rest_positions"]
    set_positions(view, rest)
    set_velocities(view, np.zeros_like(rest))
    pts = flat_nodes(call(view, "get_simulation_nodal_positions"))
    plate = set_plate_from_tensor(stage, pts, gap_mm=2.0)
    app.update()
    corners = cube_world_corners(stage, "/World/BottomPlate_v5d")
    plate_top = float(np.max(corners[:, 1]))
    contact_offset_attr = stage.GetPrimAtPath("/World/Coupon").GetAttribute("physxCollision:contactOffset")
    rest_offset_attr = stage.GetPrimAtPath("/World/Coupon").GetAttribute("physxCollision:restOffset")
    vel = np.zeros_like(pts)
    vel[:, 1] = velocity_raw
    set_velocities(view, vel)
    rows = []
    initial = flat_nodes(call(view, "get_simulation_nodal_positions"))
    first_near = None
    max_pen = 0.0
    for step in range(int(0.1 / DT) + 1):
        if step > 0:
            app.update()
        state = read_state(view)
        pos = state["simulation_positions"]
        col = state["collision_positions"]
        vv = state["simulation_velocities"]
        use = col if col is not None else pos
        bottom = float(np.min(use[:, 1]))
        top = float(np.max(use[:, 1]))
        gap = bottom - plate_top
        pen = max(0.0, -gap)
        max_pen = max(max_pen, pen)
        if first_near is None and gap <= 0.25:
            first_near = step * DT
        rows.append(
            {
                "time": step * DT,
                "simulation_COM_y": float(np.mean(pos[:, 1])),
                "simulation_min_y": float(np.min(pos[:, 1])),
                "simulation_max_y": float(np.max(pos[:, 1])),
                "collision_min_y": "" if col is None else float(np.min(col[:, 1])),
                "collision_max_y": "" if col is None else float(np.max(col[:, 1])),
                "gap": gap,
                "velocity_mean_y": float(np.mean(vv[:, 1])),
                "maximum_penetration": pen,
                "all_finite": bool(np.all(np.isfinite(pos)) and np.all(np.isfinite(vv)) and (col is None or np.all(np.isfinite(col)))),
            }
        )
    timeline.stop()
    write_csv(out_dir / "trajectory.csv", rows)
    summary = {
        "ran": True,
        "velocity_raw": velocity_raw,
        "gap_initial": rows[0]["gap"],
        "first_near_time": first_near,
        "max_penetration": max_pen,
        "contactOffset_readback": contact_offset_attr.Get() if contact_offset_attr else "automatic_or_unavailable",
        "restOffset_readback": rest_offset_attr.Get() if rest_offset_attr else "automatic_or_unavailable",
        "effective_collision_node_count": "" if rows[0]["collision_min_y"] == "" else "available",
        "valid_collision": first_near is not None and max_pen < 5.0,
        "state_jump_detected": max(abs(rows[i]["simulation_COM_y"] - rows[i - 1]["simulation_COM_y"]) for i in range(1, len(rows))) > 20.0,
    }
    write_json(out_dir / "summary.json", summary)
    return summary


def main():
    app = SimulationApp({"headless": True})
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        lifecycle_rows, lifecycle_state, stage, ok, inverted = run_lifecycle(app)
        write_csv(OUT / "lifecycle_state.csv", lifecycle_rows)
        topo = audit_topology(stage, lifecycle_state)
        coll = audit_collision(stage, lifecycle_state)
        all_dynamic = True
        kin = lifecycle_state.get("kinematic_targets")
        if kin is not None:
            all_dynamic = kinematic_info(kin)["all_dynamic"]
        write_json(
            OUT / "topology_audit.json",
            {**topo, "all_nodes_dynamic": all_dynamic, "original_inverted_tets": inverted},
        )
        v1 = run_free_translation(app, -0.05, OUT / "free_translation" / "V1_raw_0p05")
        v2 = run_free_translation(app, -50.0, OUT / "free_translation" / "V2_raw_50")
        vel_rows = []
        for name, rows in [("V1_raw_0p05", v1), ("V2_raw_50", v2)]:
            vel_rows.append(
                {
                    "attempt": name,
                    "raw_velocity": rows[0]["commanded_raw_velocity"],
                    "ten_step_displacement_mm": rows[-1]["total_COM_displacement"],
                    "first_tick_readback": rows[1]["readback_raw_velocity"] if len(rows) > 1 else "",
                    "tenth_tick_readback": rows[-1]["readback_raw_velocity"],
                    "all_finite": all(r["all_finite"] for r in rows),
                }
            )
        write_csv(OUT / "velocity_calibration.csv", vel_rows)
        disp005 = abs(v1[-1]["total_COM_displacement"])
        disp50 = abs(v2[-1]["total_COM_displacement"])
        ratio = disp50 / disp005 if disp005 > 0 else math.inf
        scale_looks_stage = 800.0 <= ratio <= 1200.0
        integration_consistent = (
            0.0008 <= disp005 <= 0.0012
            and 0.8 <= disp50 <= 1.2
            and abs(v1[1]["readback_raw_velocity"] - (-0.05)) <= 0.005
            and abs(v2[1]["readback_raw_velocity"] - (-50.0)) <= 5.0
        )
        if integration_consistent:
            velocity_unit = "stage_units_per_second"
        elif scale_looks_stage:
            velocity_unit = "stage_units_per_second_scale_but_free_translation_inconsistent"
        else:
            velocity_unit = "not_integrating_or_unknown"
        free_translation_pass = integration_consistent and all(r["all_finite"] for r in v1 + v2)
        impact_summary = {"ran": False, "reason": "gated"}
        if free_translation_pass and coll["active_deformable_collider_count"] == 1 and coll["collision_node_count"] > 0 and coll["collision_element_count"] > 0:
            impact_summary = run_minimal_impact(app, -50.0 if velocity_unit == "stage_units_per_second" else -0.05)
        else:
            reason = {
                "free_translation_pass": free_translation_pass,
                "active_deformable_collider_count": coll["active_deformable_collider_count"],
                "collision_node_count": coll["collision_node_count"],
                "collision_element_count": coll["collision_element_count"],
            }
            (OUT / "minimal_impact").mkdir(parents=True, exist_ok=True)
            impact_summary = {"ran": False, "reason": reason}
            write_json(OUT / "minimal_impact" / "summary.json", impact_summary)
            write_csv(
                OUT / "minimal_impact" / "trajectory.csv",
                [{"ran": False, "reason": json.dumps(reason)}],
                ["ran", "reason"],
            )
        jump_lifecycle_point = "none_observed_in_v5d_lifecycle"
        try:
            com_vals = [float(r["sim_com_y"]) for r in lifecycle_rows if r.get("sim_com_y") not in ("", None)]
            if any(abs(com_vals[i] - com_vals[i - 1]) > 20.0 for i in range(1, len(com_vals))):
                jump_lifecycle_point = "lifecycle_state.csv"
        except Exception:
            pass
        report = {
            "tensor_nodal_velocity_unit": velocity_unit,
            "raw_minus_0p05_10step_displacement_mm": v1[-1]["total_COM_displacement"],
            "raw_minus_50_10step_displacement_mm": v2[-1]["total_COM_displacement"],
            "velocity_overwritten_after_first_tick": {
                "raw_minus_0p05": abs(v1[1]["readback_raw_velocity"] - (-0.05)) > 0.005 if len(v1) > 1 else None,
                "raw_minus_50": abs(v2[1]["readback_raw_velocity"] - (-50.0)) > 5.0 if len(v2) > 1 else None,
            },
            "simulation_rest_topology_consistent": topo["simulation_rest_indices_all_identical"] and topo["simulation_rest_orientation_all_identical"],
            "simulation_rest_position_max_diff": topo["simulation_rest_position_max_node_diff"],
            "all_nodes_dynamic": all_dynamic,
            "collision_node_count": coll["collision_node_count"],
            "collision_element_count": coll["collision_element_count"],
            "active_deformable_collider_count": coll["active_deformable_collider_count"],
            "automatic_contactOffset_readback": impact_summary.get("contactOffset_readback", "not_run"),
            "minimal_impact_first_near_time": impact_summary.get("first_near_time"),
            "minimal_impact_valid_collision": impact_summary.get("valid_collision", False),
            "state_jump_detected": impact_summary.get("state_jump_detected", None),
            "jump_lifecycle_point": jump_lifecycle_point,
            "final_report": str(OUT / "final_report.md"),
        }
        lines = [
            "# v5d Coupon Runtime State Calibration",
            "",
            f"- Tensor nodal velocity unit: `{report['tensor_nodal_velocity_unit']}`.",
            f"- raw=-0.05 10-step displacement: `{report['raw_minus_0p05_10step_displacement_mm']}` mm.",
            f"- raw=-50 10-step displacement: `{report['raw_minus_50_10step_displacement_mm']}` mm.",
            f"- Velocity overwritten after first tick: `{report['velocity_overwritten_after_first_tick']}`.",
            f"- Simulation/rest topology consistent: `{report['simulation_rest_topology_consistent']}`.",
            f"- Simulation/rest position max diff: `{report['simulation_rest_position_max_diff']}`.",
            f"- All nodes dynamic: `{report['all_nodes_dynamic']}`.",
            f"- Collision node count: `{report['collision_node_count']}`.",
            f"- Collision element count: `{report['collision_element_count']}`.",
            f"- Active deformable collider count: `{report['active_deformable_collider_count']}`.",
            f"- Automatic contactOffset readback: `{report['automatic_contactOffset_readback']}`.",
            f"- Minimal impact first near/contact time: `{report['minimal_impact_first_near_time']}`.",
            f"- Effective collision: `{report['minimal_impact_valid_collision']}`.",
            f"- State jump detected: `{report['state_jump_detected']}`.",
            f"- Jump lifecycle point: {report['jump_lifecycle_point']}.",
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
