#!/usr/bin/env python3
"""Single theta2 bend with silicone Volume Deformable enabled."""

from __future__ import annotations

import csv
import json
import math
import os
import shutil
import traceback
from pathlib import Path

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
SOURCE_USD = PROJECT / "assets/hybrid_finger/usd/soft_hard_bending_with_silicone_real_torque_v1.usd"
OUT = PROJECT / "results/validated/single_finger_bend_torque_with_silicone"
WORK_USD = OUT / "single_finger_bend_with_silicone_scene_generated.usd"
SCENE = "/World/PhysicsScene"
ARTICULATION_ROOT = "/World/soft_hard_geometry"
SILICONE = "/World/HybridFingerSilicone/SiliconeDeformable"
SIM_MESH = f"{SILICONE}/simulation_mesh"
VISUAL_SILICONE = "/World/soft_hard_geometry/soft_hard_geometry/tn__aaa0ab9/tn__silicone_sheath1_aO"
VISUAL_SILICONE_MESH = f"{VISUAL_SILICONE}/Mesh"
DT = 0.002
TPS = 500
M_PER_UNIT = 0.001
KG_PER_UNIT = 1.0
TORQUE_STAGE_TO_NM = 1.0e-6
MOVE_S = 3.0
HOLD_S = 0.5
TARGET_DEG = -30.0
TORQUE_API = "Articulation.get_dof_projected_joint_forces"
PART2 = "/World/soft_hard_geometry/soft_hard_geometry/tn__aaa0ab9/tn__part21_f9"
PART3 = "/World/soft_hard_geometry/soft_hard_geometry/tn__aaa0ab9/tn__part31_f9"
PART4 = "/World/soft_hard_geometry/soft_hard_geometry/tn__aaa0ab9/tn__part41_f9"
BOUNDARY_MASKS = {
    "part3": {"body_path": PART3, "center": [5.0, 34.0, 0.0], "size": [38.0, 10.0, 22.0]},
    "part2": {"body_path": PART2, "center": [19.0, 61.0, 0.0], "size": [42.0, 10.0, 22.0]},
}


def write_csv(path: Path, rows: list[dict]) -> None:
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=[
                "physics_step",
                "simulation_time_s",
                "target_angle_deg",
                "actual_angle_deg",
                "joint_velocity_rad_s",
                "torque_raw_stage_units",
                "torque_Nm",
                "all_values_finite",
            ],
        )
        writer.writeheader()
        writer.writerows(rows)


def gf_to_np(matrix) -> np.ndarray:
    return np.array([[matrix[i][j] for j in range(4)] for i in range(4)], dtype=float)


def local_pos_for_body(stage, body_path: str, world_point):
    from pxr import Gf, UsdGeom

    cache = UsdGeom.XformCache()
    inv = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(body_path)).GetInverse()
    return inv.Transform(Gf.Vec3d(float(world_point[0]), float(world_point[1]), float(world_point[2])))


def np_to_vec3f(v):
    from pxr import Gf

    return Gf.Vec3f(float(v[0]), float(v[1]), float(v[2]))


def world_center(stage, path: str):
    from pxr import Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
    return np.array((rng.GetMin() + rng.GetMax()) * 0.5, dtype=float)


def world_matrix(stage, path: str) -> np.ndarray:
    from pxr import UsdGeom

    return gf_to_np(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(path)))


def transform_points(matrix: np.ndarray, points: np.ndarray) -> np.ndarray:
    hom = np.concatenate([points, np.ones((points.shape[0], 1))], axis=1)
    return (hom @ matrix.T)[:, :3]


def quintic_target(t: float, move_s: float) -> float:
    if t >= move_s:
        return TARGET_DEG
    u = max(0.0, min(t / move_s, 1.0))
    return TARGET_DEG * (10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5)


def remove_pingpong(stage) -> list[str]:
    from pxr import Sdf

    terms = ("pingpong", "ping_pong", "ping_pong_ball", "table_tennis_ball")
    candidates = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        name = prim.GetName().lower()
        lower = path.lower()
        if any(term in lower for term in terms) or (prim.GetTypeName() == "Sphere" and "ball" in name):
            candidates.append(path)
    removed = []
    for path in sorted(candidates, key=lambda p: p.count("/"), reverse=True):
        if stage.GetPrimAtPath(path):
            stage.RemovePrim(Sdf.Path(path))
            removed.append(path)
    return removed


def apply_material(stage, silicone_path: str):
    from omni.physx.scripts import deformableUtils
    from pxr import Sdf, UsdShade

    mat_path = "/World/Materials/Ecoflex_00_10_single_bend"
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
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(silicone_path)).Bind(UsdShade.Material(mat_prim))
    sim = stage.GetPrimAtPath(f"{silicone_path}/simulation_mesh")
    if sim:
        UsdShade.MaterialBindingAPI.Apply(sim).Bind(UsdShade.Material(mat_prim))
    return mat_path


def delete_old_silicone_constraints(stage) -> list[str]:
    from pxr import Sdf

    removed = []
    for path in ("/World/Attachments", "/World/AttachmentMasks"):
        if stage.GetPrimAtPath(path):
            stage.RemovePrim(Sdf.Path(path))
            removed.append(path)
    return removed


def create_clean_silicone_copy(stage) -> dict:
    from pxr import Sdf, UsdGeom

    if not stage.GetPrimAtPath(SILICONE):
        raise RuntimeError(f"missing prebuilt silicone deformable prim: {SILICONE}")
    UsdGeom.Imageable(stage.GetPrimAtPath(VISUAL_SILICONE)).MakeInvisible()
    apply_material(stage, SILICONE)
    prim = stage.GetPrimAtPath(SILICONE)
    prim.CreateAttribute("physxDeformableBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    prim.CreateAttribute("omniphysics:startsAsleep", Sdf.ValueTypeNames.Bool).Set(False)
    prim.CreateAttribute("omniphysics:kinematicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    prim.CreateRelationship("omniphysics:simulationOwner").SetTargets([Sdf.Path(SCENE)])
    return {
        "used_existing_prebuilt_deformable_hierarchy": True,
        "silicone_path": SILICONE,
        "mode": "prebuilt_deformable_with_duplicate_visual_silicone_hidden",
        "source_visual_mesh_hidden": VISUAL_SILICONE_MESH,
    }


def make_simple_tet_silicone(stage) -> dict:
    from omni.physx.scripts import deformableUtils
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    root = "/World/HybridFingerSilicone"
    if stage.GetPrimAtPath(root):
        stage.RemovePrim(Sdf.Path(root))
    UsdGeom.Scope.Define(stage, root)
    p2 = world_center(stage, PART2)
    p3 = world_center(stage, PART3)
    c = (p2 + p3) * 0.5
    length_vec = p2 - p3
    length = float(np.linalg.norm(length_vec))
    if length < 1e-6:
        length_vec = np.array([20.0, 0.0, 0.0])
        length = 20.0
    ex = length_vec / length
    ez = np.array([0.0, 0.0, 1.0])
    ey = np.cross(ez, ex)
    if np.linalg.norm(ey) < 1e-6:
        ey = np.array([0.0, 1.0, 0.0])
    ey = ey / np.linalg.norm(ey)
    ez = np.cross(ex, ey)
    ez = ez / np.linalg.norm(ez)
    half_l = max(8.0, min(22.0, length * 0.45))
    half_w = 4.0
    half_h = 4.0
    pts = []
    for x in (-half_l, half_l):
        for y in (-half_w, half_w):
            for z in (-half_h, half_h):
                pts.append(c + x * ex + y * ey + z * ez)
    tets = [
        (0, 1, 2, 4),
        (1, 2, 3, 7),
        (1, 2, 4, 7),
        (1, 4, 5, 7),
        (2, 4, 6, 7),
    ]
    tet = UsdGeom.TetMesh.Define(stage, SILICONE)
    tet.GetPointsAttr().Set([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in pts])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*ids) for ids in tets])
    ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path(SILICONE))
    tet.GetSurfaceFaceVertexIndicesAttr().Set(UsdGeom.TetMesh.ComputeSurfaceFaces(tet, Usd.TimeCode.Default()))
    mat_path = apply_material(stage, SILICONE)
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(stage.GetPrimAtPath(mat_path)))
    tet.GetPrim().CreateAttribute("physxDeformableBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
    tet.GetPrim().CreateAttribute("omniphysics:startsAsleep", Sdf.ValueTypeNames.Bool).Set(False)
    tet.GetPrim().CreateAttribute("omniphysics:kinematicEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    tet.GetPrim().CreateRelationship("omniphysics:simulationOwner").SetTargets([Sdf.Path(SCENE)])
    return {"set_physics_volume_deformable_body": bool(ok), "silicone_path": SILICONE, "mode": "simplified_low_resolution_tet"}


def get_sim_points(stage, silicone_path: str) -> tuple[str, np.ndarray]:
    from pxr import UsdGeom

    for path in (f"{silicone_path}/simulation_mesh", silicone_path):
        prim = stage.GetPrimAtPath(path)
        if not prim:
            continue
        pts = prim.GetAttribute("omniphysics:restShapePoints").Get()
        if not pts:
            pts = prim.GetAttribute("points").Get()
        if pts:
            cache = UsdGeom.XformCache()
            mat = cache.GetLocalToWorldTransform(prim)
            arr = np.array([[float(v) for v in mat.Transform(p)] for p in pts], dtype=float)
            return path, arr
    raise RuntimeError(f"could not read silicone simulation points: {silicone_path}")


def create_attachment(stage, attachment_path: str, sim_mesh_path: str, rigid_path: str, vertex_indices: list[int], points: np.ndarray):
    from pxr import Sdf, UsdGeom, Vt

    UsdGeom.Scope.Define(stage, Sdf.Path(attachment_path).GetParentPath())
    prim = stage.DefinePrim(attachment_path, "OmniPhysicsVtxXformAttachment")
    prim.CreateRelationship("omniphysics:src0").SetTargets([Sdf.Path(sim_mesh_path)])
    prim.CreateRelationship("omniphysics:src1").SetTargets([Sdf.Path(rigid_path)])
    prim.CreateAttribute("omniphysics:attachmentEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    prim.CreateAttribute("omniphysics:stiffness", Sdf.ValueTypeNames.Float).Set(5000.0)
    prim.CreateAttribute("omniphysics:damping", Sdf.ValueTypeNames.Float).Set(20.0)
    prim.CreateAttribute("omniphysics:vtxIndicesSrc0", Sdf.ValueTypeNames.IntArray).Set(Vt.IntArray(vertex_indices))
    locals_ = []
    for idx in vertex_indices:
        local = local_pos_for_body(stage, rigid_path, points[idx])
        locals_.append(np_to_vec3f([float(local[0]), float(local[1]), float(local[2])]))
    prim.CreateAttribute("omniphysics:localPositionsSrc1", Sdf.ValueTypeNames.Point3fArray).Set(Vt.Vec3fArray(locals_))
    return str(prim.GetPath())


def create_part2_part3_coupling(stage, silicone_path: str) -> dict:
    sim_mesh_path, points = get_sim_points(stage, silicone_path)
    p2 = world_center(stage, PART2)
    p3 = world_center(stage, PART3)
    d2 = np.linalg.norm(points - p2.reshape(1, 3), axis=1)
    d3 = np.linalg.norm(points - p3.reshape(1, 3), axis=1)
    p2_indices = [int(i) for i in np.argsort(d2)[:4]]
    p3_indices = [int(i) for i in np.argsort(d3)[:4]]
    overlap = set(p2_indices) & set(p3_indices)
    if overlap:
        p3_indices = [int(i) for i in np.argsort(d3) if int(i) not in set(p2_indices)][:4]
    return {
        "mode": "two_minimal_OmniPhysicsVtxXformAttachment",
        "sim_mesh_path": sim_mesh_path,
        "part2_attachment": create_attachment(stage, "/World/Attachments/silicone_to_part2", sim_mesh_path, PART2, p2_indices, points),
        "part3_attachment": create_attachment(stage, "/World/Attachments/silicone_to_part3", sim_mesh_path, PART3, p3_indices, points),
        "part2_vertex_indices": p2_indices,
        "part3_vertex_indices": p3_indices,
        "attachment_stiffness": 5000.0,
        "attachment_damping": 20.0,
    }


def create_root_coupling(stage, silicone_path: str) -> dict:
    sim_mesh_path, points = get_sim_points(stage, silicone_path)
    center = np.array([0.0, 14.6380434, 0.0], dtype=float)
    size = np.array([34.0, 8.0, 24.0], dtype=float)
    lo = center - size * 0.5
    hi = center + size * 0.5
    candidates = []
    for idx, xyz in enumerate(points):
        if np.all(xyz >= lo) and np.all(xyz <= hi):
            candidates.append((float(np.linalg.norm(xyz - center)), int(idx)))
    if not candidates:
        d = np.linalg.norm(points - center.reshape(1, 3), axis=1)
        indices = [int(i) for i in np.argsort(d)[:6]]
    else:
        candidates.sort()
        indices = [idx for _, idx in candidates[:6]]
    return {
        "mode": "single_root_OmniPhysicsVtxXformAttachment_to_fixed_part4",
        "sim_mesh_path": sim_mesh_path,
        "root_attachment": create_attachment(stage, "/World/Attachments/silicone_root_to_part4", sim_mesh_path, PART4, indices, points),
        "root_vertex_indices": indices,
        "attachment_stiffness": 5000.0,
        "attachment_damping": 20.0,
    }


def prepare_work_usd(move_s: float = MOVE_S) -> dict:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, PhysxSchema

    OUT.mkdir(parents=True, exist_ok=True)
    if WORK_USD.exists():
        WORK_USD.unlink()
    shutil.copy2(SOURCE_USD, WORK_USD)
    stage = Usd.Stage.Open(str(WORK_USD))
    if not stage:
        raise RuntimeError(f"could not open stage: {WORK_USD}")
    UsdGeom.SetStageMetersPerUnit(stage, M_PER_UNIT)
    UsdPhysics.SetStageKilogramsPerUnit(stage, KG_PER_UNIT)
    stage.SetTimeCodesPerSecond(TPS)
    scene = UsdPhysics.Scene.Get(stage, SCENE) or UsdPhysics.Scene.Define(stage, SCENE)
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0)
    px_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    px_scene.CreateTimeStepsPerSecondAttr().Set(TPS)
    px_scene.CreateEnableGPUDynamicsAttr().Set(True)
    scene.GetPrim().CreateAttribute("physxScene:broadphaseType", Sdf.ValueTypeNames.Token).Set("GPU")
    scene.GetPrim().CreateAttribute("physxScene:solverType", Sdf.ValueTypeNames.Token).Set("TGS")
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath(ARTICULATION_ROOT))

    removed_pingpong = remove_pingpong(stage)
    removed_constraints = delete_old_silicone_constraints(stage)
    silicone_info = create_clean_silicone_copy(stage)
    coupling = create_root_coupling(stage, silicone_info["silicone_path"])

    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            prim.CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
            prim.CreateRelationship("physics:simulationOwner").SetTargets([Sdf.Path(SCENE)])

    for joint_path in (
        "/World/soft_hard_geometry/Joints/theta1_part3_to_part4",
        "/World/soft_hard_geometry/Joints/theta2_part2_to_part3",
        "/World/soft_hard_geometry/Joints/theta3_part1_to_part2",
    ):
        prim = stage.GetPrimAtPath(joint_path)
        if prim:
            UsdPhysics.DriveAPI(prim, "angular").GetTargetPositionAttr().Set(0.0)

    stage.GetRootLayer().Save()
    return {
        "used_usd_path": str(SOURCE_USD),
        "working_usd_path": str(WORK_USD),
        "pingpong_absent": not bool(stage.GetPrimAtPath("/World/FixedPingPongBall"))
        and not bool(stage.GetPrimAtPath("/World/Materials/FixedPingPongBallOrange")),
        "removed_pingpong_prim_paths": removed_pingpong,
        "silicone_physics_enabled": True,
        "silicone_mode": silicone_info["mode"],
        "silicone_is_volume_deformable": True,
        "silicone_path": silicone_info["silicone_path"],
        "silicone_material": {"density": 1.04e-6, "youngs_modulus": 55.0, "poissons_ratio": 0.42, "elasticityDamping": 0.0},
        "necessary_simplifications": [
            "removed old silicone constraints/attachments",
            "hid the duplicate visual silicone to avoid double silicone rendering",
            "replaced old moving-link attachments with one proximal root attachment",
        ],
        "silicone_coupling": coupling,
        "bottom_silicone_fix_removed": False,
        "removed_old_constraint_paths": removed_constraints,
        "move_time_s": move_s,
    }


def configure_and_open(app: SimulationApp):
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import PhysxScene

    tl = omni.timeline.get_timeline_interface()
    tl.stop()
    ctx = omni.usd.get_context()
    ctx.open_stage(str(WORK_USD))
    for _ in range(30):
        app.update()
    ps = PhysxScene(SCENE)
    if hasattr(ps, "set_steps_per_second"):
        ps.set_steps_per_second(TPS)
    else:
        ps.set_dt(DT)
    return ctx.get_stage(), tl


def find_theta2(stage, art) -> dict:
    from pxr import UsdPhysics

    names = [str(v) for v in art.dof_names]
    idx = {name: i for i, name in enumerate(names)}
    name = "theta2_part2_to_part3" if "theta2_part2_to_part3" in idx else next(n for n in names if "theta2" in n.lower())
    joint_path = f"/World/soft_hard_geometry/Joints/{name}"
    axis = str(UsdPhysics.RevoluteJoint(stage.GetPrimAtPath(joint_path)).GetAxisAttr().Get())
    return {"all_dof_names": names, "dof_index_by_name": idx, "theta2_dof_name": name, "theta2_dof_index": idx[name], "theta2_joint_axis": axis, "theta2_joint_path": joint_path}


def set_targets(art, targets: np.ndarray) -> None:
    import warp as wp

    try:
        art.set_dof_position_targets(wp.array(targets.reshape(1, -1), dtype=wp.float32, device="cuda"))
    except Exception:
        art.set_dof_position_targets(targets.reshape(1, -1))


def select_boundary_nodes(points: np.ndarray, mask: dict, max_nodes: int = 6) -> list[int]:
    center = np.array(mask["center"], dtype=float)
    size = np.array(mask["size"], dtype=float)
    lo = center - size * 0.5
    hi = center + size * 0.5
    candidates = []
    for idx, xyz in enumerate(points):
        if np.all(xyz >= lo) and np.all(xyz <= hi):
            candidates.append((float(np.linalg.norm(xyz - center)), int(idx)))
    if not candidates:
        raise RuntimeError(f"kinematic boundary selected no silicone nodes for mask center={center.tolist()} size={size.tolist()}")
    candidates.sort()
    return [idx for _, idx in candidates[:max_nodes]]


def create_kinematic_boundary_driver(stage, deformable) -> dict:
    import warp as wp

    _, _, rest_positions = deformable.get_nodal_positions()
    rest_np = rest_positions.numpy()[0].astype(np.float64)
    targets = rest_np.copy()
    enabled = np.zeros((rest_np.shape[0], 1), dtype=np.bool_)
    driver = {"target_positions": targets, "enabled": enabled, "parts": {}}
    for name, mask in BOUNDARY_MASKS.items():
        node_indices = select_boundary_nodes(rest_np, mask, max_nodes=6)
        body_path = mask["body_path"]
        initial_inv = np.linalg.inv(world_matrix(stage, body_path))
        local_points = transform_points(initial_inv, rest_np[node_indices])
        enabled[node_indices, 0] = True
        driver["parts"][name] = {
            "body_path": body_path,
            "node_indices": node_indices,
            "local_points": local_points,
        }
    deformable.set_nodal_kinematic_position_targets(
        wp.array(targets.reshape(1, targets.shape[0], 3), dtype=wp.float32, device="cuda"),
        wp.array(enabled.reshape(1, targets.shape[0], 1), dtype=wp.bool, device="cuda"),
    )
    return driver


def update_kinematic_boundary_driver(stage, deformable, driver: dict) -> None:
    import warp as wp

    targets = driver["target_positions"]
    for info in driver["parts"].values():
        node_indices = info["node_indices"]
        targets[node_indices] = transform_points(world_matrix(stage, info["body_path"]), info["local_points"])
    deformable.set_nodal_kinematic_position_targets(
        wp.array(targets.reshape(1, targets.shape[0], 3), dtype=wp.float32, device="cuda"),
        wp.array(driver["enabled"].reshape(1, targets.shape[0], 1), dtype=wp.bool, device="cuda"),
    )


def run_attempt(app: SimulationApp, move_s: float) -> tuple[dict, list[dict]]:
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager

    prep = prepare_work_usd(move_s=move_s)
    stage, timeline = configure_and_open(app)
    art = Articulation(ARTICULATION_ROOT)
    timeline.play()
    for _ in range(30):
        app.update()
    dof = find_theta2(stage, art)
    n = len(dof["all_dof_names"])
    theta2_i = int(dof["theta2_dof_index"])
    rows = []
    total_steps = int(round((move_s + HOLD_S) / DT))
    for i in range(total_steps + 1):
        t = i * DT
        target_deg = quintic_target(t, move_s)
        targets = np.zeros(n, dtype=np.float32)
        targets[theta2_i] = math.radians(target_deg)
        set_targets(art, targets)
        SimulationManager.step(steps=1, update_fabric=False)
        pos = np.asarray(art.get_dof_positions().numpy(), dtype=float).reshape(-1)
        vel = np.asarray(art.get_dof_velocities().numpy(), dtype=float).reshape(-1)
        torque = np.asarray(art.get_dof_projected_joint_forces().numpy(), dtype=float).reshape(-1)
        actual_deg = math.degrees(float(pos[theta2_i]))
        raw_stage = float(torque[theta2_i])
        torque_nm = raw_stage * TORQUE_STAGE_TO_NM
        ok = all(math.isfinite(v) for v in (t, target_deg, actual_deg, float(vel[theta2_i]), raw_stage, torque_nm))
        rows.append(
            {
                "physics_step": int(SimulationManager.get_num_physics_steps()),
                "simulation_time_s": f"{float(SimulationManager.get_simulation_time()):.10g}",
                "target_angle_deg": f"{target_deg:.12g}",
                "actual_angle_deg": f"{actual_deg:.12g}",
                "joint_velocity_rad_s": f"{float(vel[theta2_i]):.12g}",
                "torque_raw_stage_units": f"{raw_stage:.12g}",
                "torque_Nm": f"{torque_nm:.12g}",
                "all_values_finite": bool(ok),
            }
        )
        if not ok:
            raise RuntimeError(f"non-finite values at t={t:.6f}s")
    timeline.stop()
    summary = summarize(prep, dof, rows, move_s)
    final_angle = float(summary["final_angle_deg"])
    if final_angle > -20.0:
        raise RuntimeError(f"bend did not reach minimum accepted angle: final_angle_deg={final_angle}")
    return summary, rows


def summarize(prep: dict, dof: dict, rows: list[dict], move_s: float) -> dict:
    times = np.array([float(r["simulation_time_s"]) for r in rows])
    angles = np.array([float(r["actual_angle_deg"]) for r in rows])
    torques = np.array([float(r["torque_Nm"]) for r in rows])
    hold = times >= (times[-1] - HOLD_S + 0.5 * DT)
    peak = int(np.argmax(np.abs(torques)))
    return {
        **prep,
        "status": "completed",
        "physics_dt_s": DT,
        "physics_frequency_hz": TPS,
        "metersPerUnit": M_PER_UNIT,
        "kilogramsPerUnit": KG_PER_UNIT,
        "gravityMagnitude": 0,
        "motion_time_s": move_s,
        "hold_time_s": HOLD_S,
        "total_record_time_s": move_s + HOLD_S,
        **dof,
        "unique_torque_api": TORQUE_API,
        "torque_conversion": "torque_Nm = torque_raw_stage_units * 1.0e-6",
        "torque_reading_note": "Isaac Sim仿真关节力矩读数，未经独立力矩标定。",
        "maximum_actual_bend_angle_deg": float(np.min(angles)),
        "final_angle_deg": float(angles[-1]),
        "hold_mean_angle_deg": float(np.mean(angles[hold])),
        "peak_absolute_torque_Nm": float(abs(torques[peak])),
        "peak_torque_time_s": float(times[peak]),
        "final_torque_Nm": float(torques[-1]),
        "hold_mean_torque_Nm": float(np.mean(torques[hold])),
        "hold_std_torque_Nm": float(np.std(torques[hold])),
        "nan_or_inf_detected": not bool(np.all(np.isfinite(times)) and np.all(np.isfinite(angles)) and np.all(np.isfinite(torques))),
        "nonzero_torque_reading_obtained": bool(np.any(np.abs(torques) > 0.0)),
        "csv_path": str(OUT / "single_bend_torque_with_silicone.csv"),
        "summary_json_path": str(OUT / "summary.json"),
        "angle_plot_path": str(OUT / "angle_vs_time.png"),
        "torque_plot_path": str(OUT / "torque_vs_time.png"),
        "final_report_path": str(OUT / "final_report.md"),
    }


def plot_outputs(rows: list[dict]) -> None:
    times = [float(r["simulation_time_s"]) for r in rows]
    targets = [float(r["target_angle_deg"]) for r in rows]
    angles = [float(r["actual_angle_deg"]) for r in rows]
    torques = [float(r["torque_Nm"]) for r in rows]
    plt.figure(figsize=(8, 4.6), dpi=160)
    plt.plot(times, targets, label="target angle")
    plt.plot(times, angles, label="actual angle")
    plt.xlabel("time (s)")
    plt.ylabel("angle (deg)")
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUT / "angle_vs_time.png")
    plt.close()
    plt.figure(figsize=(8, 4.6), dpi=160)
    plt.plot(times, torques)
    plt.xlabel("time (s)")
    plt.ylabel("torque (N m)")
    plt.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(OUT / "torque_vs_time.png")
    plt.close()


def write_report(summary: dict, rows: list[dict]) -> None:
    final = rows[-1]
    lines = [
        "# Single Finger Bend Torque With Silicone",
        "",
        "## Run Result",
        "",
        "This run completed one continuous theta2 bend with silicone physics enabled.",
        f"The silicone mode was `{summary['silicone_mode']}`, and the silicone prim `{summary['silicone_path']}` was initialized as a Volume Deformable.",
        f"The driven joint was `{summary['theta2_dof_name']}`, DOF index `{summary['theta2_dof_index']}`, axis `{summary['theta2_joint_axis']}`.",
        "",
        f"The final measured angle was `{summary['final_angle_deg']}` deg.",
        f"The mean angle during the final hold segment was `{summary['hold_mean_angle_deg']}` deg.",
        f"The maximum bend angle reached was `{summary['maximum_actual_bend_angle_deg']}` deg.",
        "",
        f"The only torque channel used was `{summary['unique_torque_api']}`.",
        f"The peak absolute torque was `{summary['peak_absolute_torque_Nm']}` N m at `{summary['peak_torque_time_s']}` s.",
        f"The final torque was `{summary['final_torque_Nm']}` N m.",
        f"The final hold mean torque was `{summary['hold_mean_torque_Nm']}` N m, with standard deviation `{summary['hold_std_torque_Nm']}` N m.",
        "",
        f"No NaN/Inf detected: `{not summary['nan_or_inf_detected']}`.",
        f"At least one nonzero torque reading was obtained: `{summary['nonzero_torque_reading_obtained']}`.",
        "",
        "## Scene Handling",
        "",
        f"Source USD: `{summary['used_usd_path']}`",
        f"Working USD: `{summary['working_usd_path']}`",
        f"Ping-pong ball absent: `{summary['pingpong_absent']}`",
        f"Removed ping-pong prim paths: `{summary['removed_pingpong_prim_paths']}`",
        f"Necessary silicone simplifications: `{summary['necessary_simplifications']}`",
        f"Silicone coupling: `{summary['silicone_coupling']['mode']}`.",
        f"Root attached node indices: `{summary['silicone_coupling']['root_vertex_indices']}`",
        "",
        "## Final CSV Row",
        "",
        f"At simulation time `{final['simulation_time_s']}` s, target angle was `{final['target_angle_deg']}` deg, actual angle was `{final['actual_angle_deg']}` deg, raw torque was `{final['torque_raw_stage_units']}`, and converted torque was `{final['torque_Nm']}` N m.",
        "",
        "Isaac Sim仿真关节力矩读数，未经独立力矩标定。",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")


def run(app: SimulationApp) -> tuple[dict, list[dict]]:
    return run_attempt(app, move_s=MOVE_S)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    for name in (
        "single_bend_torque_with_silicone.csv",
        "summary.json",
        "angle_vs_time.png",
        "torque_vs_time.png",
        "final_report.md",
        "run_error.json",
    ):
        path = OUT / name
        if path.exists():
            path.unlink()
    app = SimulationApp({"headless": True})
    try:
        summary, rows = run(app)
        write_csv(OUT / "single_bend_torque_with_silicone.csv", rows)
        plot_outputs(rows)
        (OUT / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False))
        write_report(summary, rows)
        print(json.dumps(summary, indent=2, ensure_ascii=False))
    except Exception as exc:
        failure = {"status": "failed", "error": str(exc), "traceback": traceback.format_exc()}
        (OUT / "run_error.json").write_text(json.dumps(failure, indent=2, ensure_ascii=False))
        print(json.dumps(failure, indent=2, ensure_ascii=False), flush=True)
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
