#!/usr/bin/env python3
"""Attempt a real PhysX silicone bending run and measured joint efforts.

This script creates an independent USD, cooks silicone as an auto-volume
deformable, creates auto deformable attachments to the moving hard links, drives
real revolute joints, and records measured projected joint forces when the
articulation tensor view is valid. It never falls back to surrogate torque.
"""

from __future__ import annotations

import csv
import json
import math
import os
import shutil
import traceback
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
CONFIG = PROJECT / "configs/bending_with_silicone_real_torque_v1.yaml"


def load_target_overrides(default_targets: dict[str, float]) -> dict[str, float]:
    targets = {str(k): float(v) for k, v in default_targets.items()}
    raw = os.environ.get("BENDING_REAL_TORQUE_TARGETS_DEG_JSON")
    if not raw:
        return targets
    overrides = json.loads(raw)
    unknown = sorted(set(overrides) - set(targets))
    if unknown:
        raise RuntimeError(f"unknown target override joint(s): {unknown}")
    for name, value in overrides.items():
        targets[name] = float(value)
    return targets


def env_float(name: str, default: float) -> float:
    return float(os.environ.get(name, default))


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def gf_to_np(matrix):
    return np.array([[matrix[i][j] for j in range(4)] for i in range(4)], dtype=float)


def np_to_vec3f(v):
    from pxr import Gf

    return Gf.Vec3f(float(v[0]), float(v[1]), float(v[2]))


def np_to_quatf_xyzw(q_xyzw):
    from pxr import Gf

    return Gf.Quatf(float(q_xyzw[3]), float(q_xyzw[0]), float(q_xyzw[1]), float(q_xyzw[2]))


def compute_centers(stage, part_paths):
    from pxr import Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)
    centers = {}
    bboxes = {}
    for name, path in part_paths.items():
        prim = stage.GetPrimAtPath(path)
        if not prim:
            raise RuntimeError(f"Missing prim: {name} {path}")
        rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        centers[name] = np.array((rng.GetMin() + rng.GetMax()) * 0.5, dtype=float)
        bboxes[name] = {"min": list(rng.GetMin()), "max": list(rng.GetMax())}
    return centers, bboxes


def local_pos_for_body(stage, body_path: str, world_point):
    from pxr import UsdGeom

    cache = UsdGeom.XformCache()
    inv = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(body_path)).GetInverse()
    return inv.Transform(world_point)


def local_rot_for_world_aligned_joint(stage, body_path: str):
    from pxr import UsdGeom

    cache = UsdGeom.XformCache()
    mat = gf_to_np(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(body_path)))
    R = mat[:3, :3]
    U, _, Vt = np.linalg.svd(R)
    R = U @ Vt
    return np_to_quatf_xyzw(Rotation.from_matrix(R.T).as_quat())


def world_matrix_np(stage, body_path: str) -> np.ndarray:
    from pxr import UsdGeom

    cache = UsdGeom.XformCache()
    return gf_to_np(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(body_path)))


def transform_points(matrix: np.ndarray, points: np.ndarray) -> np.ndarray:
    hom = np.concatenate([points, np.ones((points.shape[0], 1), dtype=np.float64)], axis=1)
    return (hom @ matrix.T)[:, :3]


def body_world_center(stage, body_path: str):
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(body_path)).ComputeAlignedRange()
    c = (rng.GetMin() + rng.GetMax()) * 0.5
    return Gf.Vec3d(float(c[0]), float(c[1]), float(c[2]))


def preserve_initial_fixed_joint_pose(stage, joint, body0_path: str | None, body1_path: str, anchor_world):
    from pxr import Gf, Sdf

    if body0_path:
        joint.CreateBody0Rel().SetTargets([Sdf.Path(body0_path)])
        joint.CreateLocalPos0Attr().Set(np_to_vec3f(local_pos_for_body(stage, body0_path, anchor_world)))
        joint.CreateLocalRot0Attr().Set(local_rot_for_world_aligned_joint(stage, body0_path))
    else:
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(float(anchor_world[0]), float(anchor_world[1]), float(anchor_world[2])))
        joint.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    joint.CreateBody1Rel().SetTargets([Sdf.Path(body1_path)])
    joint.CreateLocalPos1Attr().Set(np_to_vec3f(local_pos_for_body(stage, body1_path, anchor_world)))
    joint.CreateLocalRot1Attr().Set(local_rot_for_world_aligned_joint(stage, body1_path))


def apply_material(stage, material_readback, material_path):
    from omni.physx.scripts import deformableUtils
    from pxr import Sdf, UsdShade

    params = material_readback["parameters"]
    static_friction = env_float("BENDING_REAL_TORQUE_SILICONE_STATIC_FRICTION", float(params["staticFriction"]))
    dynamic_friction = env_float("BENDING_REAL_TORQUE_SILICONE_DYNAMIC_FRICTION", float(params["dynamicFriction"]))
    deformableUtils.add_deformable_material(
        stage,
        material_path,
        density=float(params["density"]),
        static_friction=static_friction,
        dynamic_friction=dynamic_friction,
        youngs_modulus=float(params["youngsModulus"]),
        poissons_ratio=float(params["poissonsRatio"]),
    )
    prim = stage.GetPrimAtPath(material_path)
    prim.CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(
        float(params["elasticityDamping"])
    )
    return UsdShade.Material(prim)


def create_rigid_sliding_material(stage, material_path: str):
    from pxr import Sdf, UsdPhysics, UsdShade, PhysxSchema

    material = UsdShade.Material.Define(stage, material_path)
    physics_material = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics_material.CreateStaticFrictionAttr().Set(env_float("BENDING_REAL_TORQUE_RIGID_STATIC_FRICTION", 0.02))
    physics_material.CreateDynamicFrictionAttr().Set(env_float("BENDING_REAL_TORQUE_RIGID_DYNAMIC_FRICTION", 0.01))
    physics_material.CreateRestitutionAttr().Set(0.0)
    physx_material = PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim())
    physx_material.CreateFrictionCombineModeAttr().Set(os.environ.get("BENDING_REAL_TORQUE_FRICTION_COMBINE_MODE", "min"))
    return Sdf.Path(material_path)


def create_preview_material(stage, material_path: str, color):
    from pxr import Sdf, UsdShade

    material = UsdShade.Material.Define(stage, material_path)
    shader = UsdShade.Shader.Define(stage, f"{material_path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(tuple(float(c) for c in color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.45)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def create_fixed_pingpong_ball(stage, cfg, centers):
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema, UsdShade

    ball_cfg = cfg.get("pingpong_ball", {})
    if not ball_cfg.get("enabled", False):
        return None
    path = str(ball_cfg.get("prim_path", "/World/FixedPingPongBall"))
    placement = ball_cfg.get("placement", {})
    reference_part = placement.get("reference_part", "base")
    if reference_part not in centers:
        raise RuntimeError(f"pingpong reference part center is unavailable: {reference_part}")
    direction = np.array(placement.get("direction_stage_units", [1.0, 0.0, 0.0]), dtype=float)
    norm = float(np.linalg.norm(direction))
    if norm <= 1e-12:
        raise RuntimeError("pingpong placement direction must be nonzero")
    direction = direction / norm
    offset_mm = float(placement.get("center_offset_mm", 30.0))
    radius_mm = float(ball_cfg.get("radius_mm", 20.0))
    center = centers[reference_part] + direction * offset_mm

    sphere = UsdGeom.Sphere.Define(stage, path)
    sphere.CreateRadiusAttr(radius_mm)
    sphere.AddTranslateOp().Set(Gf.Vec3d(float(center[0]), float(center[1]), float(center[2])))
    sphere.CreateDisplayColorAttr().Set([(1.0, 0.45, 0.1)])
    material = create_preview_material(stage, "/World/Materials/FixedPingPongBallOrange", (1.0, 0.45, 0.1))
    UsdShade.MaterialBindingAPI.Apply(sphere.GetPrim()).Bind(material)

    UsdPhysics.CollisionAPI.Apply(sphere.GetPrim())
    PhysxSchema.PhysxCollisionAPI.Apply(sphere.GetPrim())
    mass_api = UsdPhysics.MassAPI.Apply(sphere.GetPrim())
    mass_api.CreateMassAttr().Set(float(ball_cfg.get("mass_kg", 0.0027)))
    sphere.GetPrim().CreateAttribute("userProperties:fixedPingPongBall", Sdf.ValueTypeNames.Bool).Set(True)
    sphere.GetPrim().CreateAttribute("userProperties:stageUnits", Sdf.ValueTypeNames.String).Set("millimeters")
    return {
        "path": path,
        "fixed": True,
        "physics": "static collider; no RigidBodyAPI is applied",
        "radius_mm": radius_mm,
        "mass_kg_recorded": float(ball_cfg.get("mass_kg", 0.0027)),
        "center_stage_units": [float(v) for v in center],
        "center_mm": [float(v) for v in center],
        "reference_part": reference_part,
        "direction_stage_units": [float(v) for v in direction],
        "center_offset_mm": offset_mm,
    }


def create_masked_auto_attachment(stage, attachment_path, deformable_path, rigid_path, mask_path, mask_center, mask_size):
    from omni.physx.scripts.ifaces import get_physx_attachment_private_interface
    from pxr import Gf, Sdf, UsdGeom

    UsdGeom.Scope.Define(stage, Sdf.Path(attachment_path).GetParentPath())
    mask_root = UsdGeom.Xform.Define(stage, mask_path)
    mask_scale_factor = float(os.environ.get("BENDING_REAL_TORQUE_MASK_SCALE", "1.0"))
    mask_size = [float(v) * mask_scale_factor for v in mask_size]
    mask_root.AddTranslateOp().Set(Gf.Vec3d(float(mask_center[0]), float(mask_center[1]), float(mask_center[2])))
    mask_root.AddScaleOp().Set(Gf.Vec3f(float(mask_size[0]), float(mask_size[1]), float(mask_size[2])))
    cube = UsdGeom.Cube.Define(stage, f"{mask_path}/Cube")
    cube.CreateSizeAttr(1.0)
    UsdGeom.Imageable(mask_root.GetPrim()).MakeInvisible()

    scope = UsdGeom.Scope.Define(stage, attachment_path)
    prim = scope.GetPrim()
    if not prim.ApplyAPI("PhysxAutoDeformableAttachmentAPI"):
        raise RuntimeError(f"failed to apply PhysxAutoDeformableAttachmentAPI at {attachment_path}")
    prim.GetRelationship("physxAutoDeformableAttachment:attachable0").SetTargets([Sdf.Path(deformable_path)])
    prim.GetRelationship("physxAutoDeformableAttachment:attachable1").SetTargets([Sdf.Path(rigid_path)])
    prim.GetRelationship("physxAutoDeformableAttachment:maskShapes").SetTargets([Sdf.Path(mask_root.GetPath())])
    prim.GetAttribute("physxAutoDeformableAttachment:enableDeformableVertexAttachments").Set(True)
    prim.GetAttribute("physxAutoDeformableAttachment:deformableVertexOverlapOffset").Set(
        float(os.environ.get("BENDING_REAL_TORQUE_VERTEX_OVERLAP_OFFSET", "0.25"))
    )
    prim.GetAttribute("physxAutoDeformableAttachment:enableRigidSurfaceAttachments").Set(False)
    prim.GetAttribute("physxAutoDeformableAttachment:enableCollisionFiltering").Set(True)
    prim.GetAttribute("physxAutoDeformableAttachment:collisionFilteringOffset").Set(
        float(os.environ.get("BENDING_REAL_TORQUE_COLLISION_FILTERING_OFFSET", "0.5"))
    )
    ok = get_physx_attachment_private_interface().setup_auto_deformable_attachment(str(attachment_path))
    return bool(ok)


def get_simulation_rest_points_world(stage, sim_mesh_path: str):
    from pxr import UsdGeom

    prim = stage.GetPrimAtPath(sim_mesh_path)
    if not prim:
        raise RuntimeError(f"missing simulation mesh for manual attachment: {sim_mesh_path}")
    pts = prim.GetAttribute("omniphysics:restShapePoints").Get()
    if not pts:
        pts = prim.GetAttribute("points").Get()
    if not pts:
        raise RuntimeError(f"simulation mesh has no rest points: {sim_mesh_path}")
    cache = UsdGeom.XformCache()
    mat = cache.GetLocalToWorldTransform(prim)
    return [mat.Transform(p) for p in pts]


def create_manual_vtx_xform_attachment(stage, attachment_path, sim_mesh_path, rigid_path, vertex_indices, local_positions, stiffness, damping):
    from pxr import Sdf, UsdGeom, Vt

    if not vertex_indices:
        raise RuntimeError(f"no vertices selected for manual attachment {attachment_path}")
    UsdGeom.Scope.Define(stage, Sdf.Path(attachment_path).GetParentPath())
    prim = stage.DefinePrim(attachment_path, "OmniPhysicsVtxXformAttachment")
    prim.CreateRelationship("omniphysics:src0").SetTargets([Sdf.Path(sim_mesh_path)])
    prim.CreateRelationship("omniphysics:src1").SetTargets([Sdf.Path(rigid_path)])
    prim.CreateAttribute("omniphysics:attachmentEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    prim.CreateAttribute("omniphysics:stiffness", Sdf.ValueTypeNames.Float).Set(float(stiffness))
    prim.CreateAttribute("omniphysics:damping", Sdf.ValueTypeNames.Float).Set(float(damping))
    prim.CreateAttribute("omniphysics:vtxIndicesSrc0", Sdf.ValueTypeNames.IntArray).Set(Vt.IntArray(vertex_indices))
    prim.CreateAttribute("omniphysics:localPositionsSrc1", Sdf.ValueTypeNames.Point3fArray).Set(
        Vt.Vec3fArray([np_to_vec3f(p) for p in local_positions])
    )
    return {
        "path": str(prim.GetPath()),
        "created": bool(prim),
        "vertex_count": len(vertex_indices),
        "vertex_indices": [int(i) for i in vertex_indices],
        "stiffness": float(stiffness),
        "damping": float(damping),
    }


def select_attachment_vertices(stage, sim_mesh_path: str, rigid_path: str, mask_cfg: dict, max_vertices: int):
    from pxr import Gf, UsdGeom

    points = get_simulation_rest_points_world(stage, sim_mesh_path)
    meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(stage))
    local_scale = meters_per_unit if os.environ.get("BENDING_REAL_TORQUE_ATTACHMENT_LOCAL_UNITS", "stage") == "meters" else 1.0
    center = np.array(mask_cfg["center"], dtype=float)
    size = np.array(mask_cfg["size"], dtype=float)
    lo = center - size * 0.5
    hi = center + size * 0.5
    candidates = []
    for idx, p in enumerate(points):
        xyz = np.array([float(p[0]), float(p[1]), float(p[2])], dtype=float)
        if np.all(xyz >= lo) and np.all(xyz <= hi):
            candidates.append((float(np.linalg.norm(xyz - center)), idx, p))
    if not candidates:
        raise RuntimeError(f"manual attachment selected no vertices for {rigid_path} in mask center={center.tolist()} size={size.tolist()}")
    candidates.sort(key=lambda item: item[0])
    selected = candidates[:max_vertices]
    vertex_indices = [int(item[1]) for item in selected]
    local_positions = []
    for _, _, p in selected:
        local = local_pos_for_body(stage, rigid_path, Gf.Vec3d(float(p[0]), float(p[1]), float(p[2])))
        local_positions.append(
            [float(local[0]) * local_scale, float(local[1]) * local_scale, float(local[2]) * local_scale]
        )
    return vertex_indices, local_positions


def select_boundary_nodes_from_positions(points: np.ndarray, mask_cfg: dict, max_vertices: int):
    center = np.array(mask_cfg["center"], dtype=float)
    size = np.array(mask_cfg["size"], dtype=float)
    lo = center - size * 0.5
    hi = center + size * 0.5
    candidates = []
    for idx, xyz in enumerate(points):
        if np.all(xyz >= lo) and np.all(xyz <= hi):
            candidates.append((float(np.linalg.norm(xyz - center)), idx, xyz))
    if not candidates:
        raise RuntimeError(f"kinematic boundary selected no nodes in mask center={center.tolist()} size={size.tolist()}")
    candidates.sort(key=lambda item: item[0])
    selected = candidates[:max_vertices]
    return [int(item[1]) for item in selected], np.array([item[2] for item in selected], dtype=np.float64)


def create_kinematic_boundary_driver(stage, deformable, cfg, attach_parts):
    import warp as wp

    sim_positions, _, rest_positions = deformable.get_nodal_positions()
    rest_np = rest_positions.numpy()[0].astype(np.float64)
    targets = rest_np.copy()
    enabled = np.zeros((rest_np.shape[0], 1), dtype=np.bool_)
    manual_cfg = cfg["attachments"].get("manual_vertex_attachment", {})
    max_vertices = int(os.environ.get("BENDING_REAL_TORQUE_BOUNDARY_MAX_VERTICES_PER_PART", manual_cfg.get("max_vertices_per_part", 6)))
    driver = {"mode": "kinematic_boundary", "parts": {}, "target_positions": targets, "enabled": enabled}
    for part in attach_parts:
        mask_cfg = cfg["attachments"].get("mask_regions_stage_units", {}).get(part)
        if not mask_cfg:
            raise RuntimeError(f"missing kinematic boundary mask for {part}")
        node_indices, node_world = select_boundary_nodes_from_positions(rest_np, mask_cfg, max_vertices)
        body_path = cfg["parts"][part]
        inv_initial = np.linalg.inv(world_matrix_np(stage, body_path))
        local_points = transform_points(inv_initial, node_world)
        enabled[node_indices, 0] = True
        driver["parts"][part] = {
            "body_path": body_path,
            "node_indices": node_indices,
            "local_points": local_points,
            "node_count": len(node_indices),
        }
    deformable.set_nodal_kinematic_position_targets(
        wp.array(targets.reshape(1, rest_np.shape[0], 3), dtype=wp.float32, device="cuda"),
        wp.array(enabled.reshape(1, rest_np.shape[0], 1), dtype=wp.bool, device="cuda"),
    )
    return driver


def update_kinematic_boundary_driver(stage, deformable, driver):
    import warp as wp

    targets = driver["target_positions"]
    for part_info in driver["parts"].values():
        node_indices = part_info["node_indices"]
        local_points = part_info["local_points"]
        current = transform_points(world_matrix_np(stage, part_info["body_path"]), local_points)
        targets[node_indices] = current
    deformable.set_nodal_kinematic_position_targets(
        wp.array(targets.reshape(1, targets.shape[0], 3), dtype=wp.float32, device="cuda"),
        wp.array(driver["enabled"].reshape(1, targets.shape[0], 1), dtype=wp.bool, device="cuda"),
    )


def create_clean_silicone_copy(stage, src_mesh_path: str, src_xform_path: str, dst_root_path: str):
    from pxr import Gf, UsdGeom, Vt

    src_prim = stage.GetPrimAtPath(src_mesh_path)
    if not src_prim or not src_prim.IsA(UsdGeom.Mesh):
        raise RuntimeError(f"Missing source silicone mesh: {src_mesh_path}")
    src_mesh = UsdGeom.Mesh(src_prim)
    dst_root = UsdGeom.Xform.Define(stage, dst_root_path)
    dst_mesh = UsdGeom.Mesh.Define(stage, f"{dst_root_path}/Mesh")
    cache = UsdGeom.XformCache()
    src_world = cache.GetLocalToWorldTransform(src_prim)
    points = []
    for p in src_mesh.GetPointsAttr().Get():
        q = src_world.Transform(p)
        points.append(Gf.Vec3f(float(q[0]), float(q[1]), float(q[2])))
    dst_mesh.GetPointsAttr().Set(Vt.Vec3fArray(points))
    dst_mesh.GetFaceVertexCountsAttr().Set(src_mesh.GetFaceVertexCountsAttr().Get())
    dst_mesh.GetFaceVertexIndicesAttr().Set(src_mesh.GetFaceVertexIndicesAttr().Get())
    dst_mesh.GetSubdivisionSchemeAttr().Set("none")
    extent = UsdGeom.PointBased(dst_mesh).ComputeExtent(dst_mesh.GetPointsAttr().Get())
    dst_mesh.GetExtentAttr().Set(extent)
    src_xform = stage.GetPrimAtPath(src_xform_path)
    if src_xform:
        UsdGeom.Imageable(src_xform).MakeInvisible()
    return dst_root.GetPath(), dst_mesh.GetPath()


def create_stage(cfg):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, PhysxSchema, UsdShade
    from omni.physx.scripts import physicsUtils, utils as physx_utils

    out_usd = PROJECT / cfg["output"]["usd"]
    out_usd.parent.mkdir(parents=True, exist_ok=True)
    src = PROJECT / cfg["source"]["visual_usd"]
    material_readback = json.loads((PROJECT / cfg["source"]["material_readback_json"]).read_text())

    stage = Usd.Stage.CreateNew(str(out_usd))
    UsdGeom.SetStageMetersPerUnit(stage, 0.001)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    world.GetPrim().GetReferences().AddReference(str(src), "/World")

    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0 if not cfg["simulation"]["gravity_enabled"] else 9810.0)
    physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    use_gpu_dynamics = bool(cfg["simulation"]["use_gpu_dynamics"])
    if os.environ.get("BENDING_REAL_TORQUE_USE_GPU_DYNAMICS") is not None:
        use_gpu_dynamics = os.environ["BENDING_REAL_TORQUE_USE_GPU_DYNAMICS"] != "0"
    physx_scene.CreateEnableGPUDynamicsAttr().Set(use_gpu_dynamics)

    root = stage.GetPrimAtPath("/World/soft_hard_geometry")
    UsdPhysics.ArticulationRootAPI.Apply(root)

    part_paths = cfg["parts"]
    centers, bboxes = compute_centers(stage, {k: part_paths[k] for k in ("base", "part4", "part3", "part2", "part1", "silicone")})
    clean_silicone_root, clean_silicone_mesh = create_clean_silicone_copy(
        stage,
        part_paths["silicone_mesh"],
        part_paths["silicone"],
        part_paths["silicone_deformable"],
    )
    pingpong_info = create_fixed_pingpong_ball(stage, cfg, centers)
    contact_only = os.environ.get("BENDING_REAL_TORQUE_CONTACT_ONLY", "0") == "1"
    enable_rigid_colliders = contact_only or os.environ.get("BENDING_REAL_TORQUE_ENABLE_COLLIDERS", "0") == "1"
    rigid_sliding_material_path = None
    if enable_rigid_colliders:
        rigid_sliding_material_path = create_rigid_sliding_material(stage, "/World/Materials/LowFrictionRigidSliding")

    def tune_contact_offsets(root_prim):
        contact_offset = env_float("BENDING_REAL_TORQUE_CONTACT_OFFSET", 0.0001)
        rest_offset = env_float("BENDING_REAL_TORQUE_REST_OFFSET", 0.0)
        for prim in Usd.PrimRange(root_prim):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                physx_collision = PhysxSchema.PhysxCollisionAPI.Apply(prim)
                physx_collision.CreateContactOffsetAttr().Set(contact_offset)
                physx_collision.CreateRestOffsetAttr().Set(rest_offset)
                if rigid_sliding_material_path is not None:
                    physicsUtils.add_physics_material_to_prim(stage, prim, rigid_sliding_material_path)

    for name in ("base", "part4", "part3", "part2", "part1"):
        prim = stage.GetPrimAtPath(part_paths[name])
        rb = UsdPhysics.RigidBodyAPI.Apply(prim)
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        mass = UsdPhysics.MassAPI.Apply(prim)
        rb_cfg = cfg.get("rigid_body", {})
        if name == "base":
            mass_value = float(rb_cfg.get("base_mass_kg", 1.0))
        elif name == "part4":
            mass_value = float(rb_cfg.get("fixed_part_mass_kg", 1.0))
        else:
            mass_value = float(rb_cfg.get("moving_link_mass_kg", 0.2))
        fixed_inertia = rb_cfg.get("fixed_diagonal_inertia", [1e-3, 1e-3, 1e-3])
        moving_inertia = rb_cfg.get("moving_diagonal_inertia", [1e-3, 1e-3, 1e-3])
        inertia = fixed_inertia if name in ("base", "part4") else moving_inertia
        mass.CreateMassAttr().Set(mass_value)
        mass.CreateCenterOfMassAttr().Set(Gf.Vec3f(0, 0, 0))
        mass.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(float(inertia[0]), float(inertia[1]), float(inertia[2])))
        mass.CreatePrincipalAxesAttr().Set(Gf.Quatf(1, 0, 0, 0))
        if enable_rigid_colliders:
            collider_parts = os.environ.get("BENDING_REAL_TORQUE_COLLIDER_PARTS", "base,part4,part3,part2,part1")
            collider_part_set = {p.strip() for p in collider_parts.split(",") if p.strip()}
            if name in collider_part_set:
                approximation = os.environ.get("BENDING_REAL_TORQUE_COLLIDER_APPROX", "convexHull")
                token = getattr(UsdPhysics.Tokens, approximation, approximation)
                physx_utils.setColliderSubtree(prim, token)
                tune_contact_offsets(prim)

    joints = {
        "theta1_part3_to_part4": ("part4", "part3", (centers["part4"] + centers["part3"]) * 0.5),
        "theta2_part2_to_part3": ("part3", "part2", (centers["part3"] + centers["part2"]) * 0.5),
        "theta3_part1_to_part2": ("part2", "part1", (centers["part2"] + centers["part1"]) * 0.5),
    }
    joint_info = {}
    joint_root_path = "/World/soft_hard_geometry/Joints"
    UsdGeom.Scope.Define(stage, joint_root_path)

    fixed_world = UsdPhysics.FixedJoint.Define(stage, f"{joint_root_path}/fixed_base_to_world")
    base_anchor = body_world_center(stage, part_paths["base"])
    preserve_initial_fixed_joint_pose(stage, fixed_world, None, part_paths["base"], base_anchor)
    joint_info["fixed_base_to_world"] = {
        "path": str(fixed_world.GetPath()),
        "type": "fixed",
        "parent": "world",
        "child": "base",
        "anchor_world_stage_units": [float(base_anchor[0]), float(base_anchor[1]), float(base_anchor[2])],
    }
    fixed_part4 = UsdPhysics.FixedJoint.Define(stage, f"{joint_root_path}/fixed_part4_to_base")
    part4_anchor = body_world_center(stage, part_paths["part4"])
    preserve_initial_fixed_joint_pose(stage, fixed_part4, part_paths["base"], part_paths["part4"], part4_anchor)
    joint_info["fixed_part4_to_base"] = {
        "path": str(fixed_part4.GetPath()),
        "type": "fixed",
        "parent": "base",
        "child": "part4",
        "anchor_world_stage_units": [float(part4_anchor[0]), float(part4_anchor[1]), float(part4_anchor[2])],
    }
    for joint_name, (parent, child, pivot) in joints.items():
        joint = UsdPhysics.RevoluteJoint.Define(stage, f"{joint_root_path}/{joint_name}")
        joint.CreateBody0Rel().SetTargets([Sdf.Path(part_paths[parent])])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(part_paths[child])])
        joint.CreateAxisAttr("Z")
        joint.CreateLocalPos0Attr().Set(np_to_vec3f(local_pos_for_body(stage, part_paths[parent], Gf.Vec3d(*pivot))))
        joint.CreateLocalPos1Attr().Set(np_to_vec3f(local_pos_for_body(stage, part_paths[child], Gf.Vec3d(*pivot))))
        joint.CreateLocalRot0Attr().Set(local_rot_for_world_aligned_joint(stage, part_paths[parent]))
        joint.CreateLocalRot1Attr().Set(local_rot_for_world_aligned_joint(stage, part_paths[child]))
        joint.CreateLowerLimitAttr().Set(-120.0)
        joint.CreateUpperLimitAttr().Set(20.0)
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateTypeAttr("force")
        drive.CreateTargetPositionAttr().Set(0.0)
        drive.CreateStiffnessAttr().Set(float(cfg["drive"]["stiffness"]))
        drive.CreateDampingAttr().Set(float(cfg["drive"]["damping"]))
        drive.CreateMaxForceAttr().Set(float(cfg["drive"]["max_force"]))
        joint_info[joint_name] = {"path": str(joint.GetPath()), "parent": parent, "child": child, "pivot_world_stage_units": [float(x) for x in pivot]}

    material = apply_material(stage, material_readback, "/World/Materials/Ecoflex_00_10_real_torque_v1")
    _ = material

    stage.GetRootLayer().Save()
    return (
        out_usd,
        joint_info,
        {**bboxes, "silicone_deformable": {"path": str(clean_silicone_root), "mesh": str(clean_silicone_mesh)}},
        {"pingpong_ball": pingpong_info} if pingpong_info else {},
    )


def plot(rows, out_dir):
    grouped = {}
    for row in rows:
        grouped.setdefault(row["joint_name"], []).append(row)
    plt.figure(figsize=(8, 5), dpi=160)
    for joint, group in grouped.items():
        plt.plot([float(r["actual_position_rad"]) * 180 / math.pi for r in group], [float(r["measured_projected_joint_force_Nm"]) for r in group], label=joint)
    plt.xlabel("Actual joint angle (deg)")
    plt.ylabel("Measured projected joint force/torque (N m)")
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(out_dir / "measured_torque_vs_angle.png")
    plt.close()


def add_camera(stage, name, eye, target):
    from pxr import Gf, UsdGeom

    cam = UsdGeom.Camera.Define(stage, f"/World/{name}")
    direction = Gf.Vec3d(target) - Gf.Vec3d(eye)
    up = Gf.Vec3d(0, 1, 0)
    if abs(direction.GetNormalized().GetDot(up)) > 0.98:
        up = Gf.Vec3d(0, 0, 1)
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(eye), Gf.Vec3d(target), up)
    cam.AddTransformOp().Set(view.GetInverse())
    cam.GetFocalLengthAttr().Set(38.0)
    cam.GetClippingRangeAttr().Set((0.001, 1000000.0))
    return cam.GetPath().pathString


def compute_render_camera(stage, root_path: str):
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(root_path)).ComputeAlignedRange()
    center = (rng.GetMin() + rng.GetMax()) * 0.5
    size = rng.GetMax() - rng.GetMin()
    radius = max(float(size[0]), float(size[1]), float(size[2]), 1.0) * 1.25
    eye = center + Gf.Vec3d(radius * 2.1, radius * 1.65, radius * 1.25)
    return eye, center


def make_video(frame_dir: Path, output_video: Path, fps: int = 24):
    import cv2

    frame_paths = sorted(frame_dir.glob("rgb_*.png"))
    if not frame_paths:
        raise RuntimeError(f"No rendered frames found in {frame_dir}")

    first = cv2.imread(str(frame_paths[0]))
    height, width = first.shape[:2]
    writer = cv2.VideoWriter(
        str(output_video),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (width, height),
    )
    if not writer.isOpened():
        raise RuntimeError(f"Could not open video writer: {output_video}")
    for path in frame_paths:
        frame = cv2.imread(str(path))
        writer.write(frame)
    writer.release()


def setup_optional_render(stage, steps: int):
    render_dir_raw = os.environ.get("BENDING_REAL_TORQUE_RENDER_DIR")
    if not render_dir_raw:
        return None

    import omni.replicator.core as rep

    render_dir = Path(render_dir_raw)
    if not render_dir.is_absolute():
        render_dir = PROJECT / render_dir
    frame_dir = render_dir / "frames"
    if frame_dir.exists():
        shutil.rmtree(frame_dir)
    frame_dir.mkdir(parents=True, exist_ok=True)

    eye, target = compute_render_camera(stage, "/World/soft_hard_geometry")
    cam_path = add_camera(stage, "RealTorqueRenderCamera", eye, target)
    width = int(os.environ.get("BENDING_REAL_TORQUE_RENDER_WIDTH", "1600"))
    height = int(os.environ.get("BENDING_REAL_TORQUE_RENDER_HEIGHT", "1200"))
    render_product = rep.create.render_product(cam_path, (width, height))
    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(output_dir=str(frame_dir), rgb=True)
    writer.attach([render_product])

    target_frames = int(os.environ.get("BENDING_REAL_TORQUE_RENDER_FRAMES", "72"))
    stride = max(1, steps // max(target_frames - 1, 1))
    return {
        "rep": rep,
        "writer": writer,
        "frame_dir": frame_dir,
        "video_path": render_dir / f"{render_dir.name}.mp4",
        "write_video": os.environ.get("BENDING_REAL_TORQUE_RENDER_VIDEO", "1") != "0",
        "fps": int(os.environ.get("BENDING_REAL_TORQUE_RENDER_FPS", "24")),
        "stride": stride,
        "camera_path": cam_path,
        "resolution": [width, height],
    }


def require_finite_array(name: str, values, t: float):
    arr = np.asarray(values, dtype=float)
    if not np.all(np.isfinite(arr)):
        bad = np.argwhere(~np.isfinite(arr)).flatten().tolist()
        raise RuntimeError(f"non-finite {name} at t={t:.10g}, indices={bad}, values={arr.tolist()}")


def require_stable_articulation(pos, vel, desired, t: float):
    pos = np.asarray(pos, dtype=float)
    vel = np.asarray(vel, dtype=float)
    err = pos[: len(desired)] - np.asarray(desired, dtype=float)
    if np.max(np.abs(pos)) > 10.0:
        raise RuntimeError(f"unstable articulation position at t={t:.10g}, positions={pos.tolist()}")
    if np.max(np.abs(err)) > 2.0:
        raise RuntimeError(f"unstable articulation tracking at t={t:.10g}, errors={err.tolist()}")
    if np.max(np.abs(vel)) > 500.0:
        raise RuntimeError(f"unstable articulation velocity at t={t:.10g}, velocities={vel.tolist()}")


def run_sim(app, cfg, usd_path, joint_info):
    import omni.timeline
    import omni.usd
    import warp as wp
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.experimental.prims import Articulation, DeformablePrim
    from omni.physx.scripts import deformableUtils
    from pxr import Sdf, UsdShade

    out_dir = PROJECT / os.environ.get("BENDING_REAL_TORQUE_RESULTS_DIR", cfg["output"]["results_dir"])
    out_dir.mkdir(parents=True, exist_ok=True)
    for stale_name in ("joint_torque_measured.csv", "measured_torque_vs_angle.png"):
        stale_path = out_dir / stale_name
        if stale_path.exists():
            stale_path.unlink()
    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd_path))
    for _ in range(60):
        app.update()

    stage = ctx.get_stage()
    silicone = cfg["parts"]["silicone_deformable"]
    attachments = {}
    diagnostic_skip_silicone = os.environ.get("BENDING_REAL_TORQUE_SKIP_SILICONE", "0") == "1"
    diagnostic_skip_attachments = os.environ.get("BENDING_REAL_TORQUE_SKIP_ATTACHMENTS", "0") == "1"
    contact_only = os.environ.get("BENDING_REAL_TORQUE_CONTACT_ONLY", "0") == "1"
    interface_model = os.environ.get("BENDING_REAL_TORQUE_INTERFACE_MODEL", "attachment")
    kinematic_boundary = interface_model == "kinematic_boundary"
    if contact_only and os.environ.get("BENDING_REAL_TORQUE_ALLOW_ATTACHMENTS_WITH_CONTACT", "0") != "1":
        diagnostic_skip_attachments = True
    if kinematic_boundary:
        diagnostic_skip_attachments = True
        SimulationManager.set_backend("warp")
        SimulationManager.set_device(os.environ.get("BENDING_REAL_TORQUE_PHYSICS_DEVICE", "cuda:0"))
    attach_after_settle = os.environ.get("BENDING_REAL_TORQUE_ATTACH_AFTER_SETTLE", "0") == "1"

    def create_configured_attachments():
        created = {}
        attach_parts = cfg["attachments"]["attach_to"]
        if os.environ.get("BENDING_REAL_TORQUE_ATTACH_PARTS"):
            attach_parts = [p.strip() for p in os.environ["BENDING_REAL_TORQUE_ATTACH_PARTS"].split(",") if p.strip()]
        attachment_mode = os.environ.get("BENDING_REAL_TORQUE_ATTACHMENT_MODE", "manual_vtx_xform")
        for part in attach_parts:
            apath = Sdf.Path(f"/World/Attachments/silicone_to_{part}")
            attach_target = cfg["parts"][part]
            if os.environ.get("BENDING_REAL_TORQUE_ATTACH_TO_MESH", "0") == "1":
                mesh_target = f"{attach_target}/Mesh"
                if not stage.GetPrimAtPath(mesh_target):
                    raise RuntimeError(f"attachment mesh target not found: {mesh_target}")
                attach_target = mesh_target
            if attachment_mode == "manual_vtx_xform":
                mask_cfg = cfg["attachments"].get("mask_regions_stage_units", {}).get(part)
                if not mask_cfg:
                    raise RuntimeError(f"missing attachment mask for {part}")
                manual_cfg = cfg["attachments"].get("manual_vertex_attachment", {})
                vertex_indices, local_positions = select_attachment_vertices(
                    stage,
                    sim_mesh,
                    attach_target,
                    mask_cfg,
                    int(manual_cfg.get("max_vertices_per_part", 6)),
                )
                created[part] = create_manual_vtx_xform_attachment(
                    stage,
                    str(apath),
                    sim_mesh,
                    attach_target,
                    vertex_indices,
                    local_positions,
                    float(os.environ.get("BENDING_REAL_TORQUE_ATTACHMENT_STIFFNESS", manual_cfg.get("stiffness", 5000.0))),
                    float(os.environ.get("BENDING_REAL_TORQUE_ATTACHMENT_DAMPING", manual_cfg.get("damping", 20.0))),
                )
            elif attachment_mode == "auto_masked":
                mask_cfg = cfg["attachments"].get("mask_regions_stage_units", {}).get(part)
                if not mask_cfg:
                    raise RuntimeError(f"missing attachment mask for {part}")
                ok = create_masked_auto_attachment(
                    stage,
                    str(apath),
                    silicone,
                    attach_target,
                    f"/World/AttachmentMasks/{part}",
                    mask_cfg["center"],
                    mask_cfg["size"],
                )
                created[part] = {"path": str(apath), "created": bool(ok), "mode": "auto_masked"}
            else:
                ok = deformableUtils.create_auto_deformable_attachment(
                    stage, apath, Sdf.Path(silicone), Sdf.Path(attach_target)
                )
                created[part] = {"path": str(apath), "created": bool(ok), "mode": "auto_unmasked"}
            if not created[part].get("created"):
                raise RuntimeError(f"create_auto_deformable_attachment failed for {part}")
        return created

    deformable = None
    if not diagnostic_skip_silicone:
        deformable = DeformablePrim(silicone, deformable_type="volume")
        material = UsdShade.Material(stage.GetPrimAtPath("/World/Materials/Ecoflex_00_10_real_torque_v1"))
        UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(silicone)).Bind(material)
        sim_mesh = f"{silicone}/simulation_mesh"
        if stage.GetPrimAtPath(sim_mesh):
            UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(sim_mesh)).Bind(material)
        if not diagnostic_skip_attachments and not attach_after_settle:
            attachments.update(create_configured_attachments())
        stage.GetRootLayer().Save()

    art = Articulation("/World/soft_hard_geometry")
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(30):
        app.update()
    kinematic_driver = None
    if not diagnostic_skip_silicone and kinematic_boundary:
        attach_parts = cfg["attachments"]["attach_to"]
        if os.environ.get("BENDING_REAL_TORQUE_ATTACH_PARTS"):
            attach_parts = [p.strip() for p in os.environ["BENDING_REAL_TORQUE_ATTACH_PARTS"].split(",") if p.strip()]
        kinematic_driver = create_kinematic_boundary_driver(stage, deformable, cfg, attach_parts)
    if not diagnostic_skip_silicone and not diagnostic_skip_attachments and attach_after_settle:
        attachments.update(create_configured_attachments())
        stage.GetRootLayer().Save()
        for _ in range(30):
            app.update()

    dof_names = list(art.dof_names)
    physics_dt = float(os.environ.get("BENDING_REAL_TORQUE_PHYSICS_DT", cfg["simulation"]["physics_dt"]))
    settle = float(os.environ.get("BENDING_REAL_TORQUE_SETTLE_S", cfg["simulation"]["settle_s"]))
    duration = float(os.environ.get("BENDING_REAL_TORQUE_DURATION_S", cfg["simulation"]["duration_s"]))
    steps = int((settle + duration) / physics_dt)
    rows = []
    targets = load_target_overrides(cfg["drive"]["targets_deg"])
    target_scale = float(os.environ.get("BENDING_REAL_TORQUE_TARGET_SCALE", "1.0"))
    render = setup_optional_render(stage, steps)

    for step in range(steps + 1):
        t = step * physics_dt
        frac = 0.0 if t < settle else min((t - settle) / duration, 1.0)
        desired = np.array([math.radians(targets[name]) * target_scale * frac for name in dof_names], dtype=np.float32)
        if kinematic_driver is not None:
            update_kinematic_boundary_driver(stage, deformable, kinematic_driver)
        try:
            art.set_dof_position_targets(wp.array(desired.reshape(1, -1), dtype=wp.float32, device="cuda"))
        except Exception:
            art.set_dof_position_targets(desired.reshape(1, -1))
        app.update()
        if render is not None and (step % render["stride"] == 0 or step == steps):
            render["rep"].orchestrator.step()
        try:
            pos = art.get_dof_positions().numpy()[0]
            vel = art.get_dof_velocities().numpy()[0]
            measured = art.get_dof_projected_joint_forces().numpy()[0]
            commanded = art.get_dof_efforts().numpy()[0]
        except Exception as exc:
            raise RuntimeError(f"articulation measurement failed at t={t}: {exc}") from exc
        require_finite_array("dof_positions", pos, t)
        require_finite_array("dof_velocities", vel, t)
        require_finite_array("projected_joint_forces", measured, t)
        require_finite_array("commanded_dof_efforts", commanded, t)
        require_stable_articulation(pos, vel, desired, t)
        for i, name in enumerate(dof_names):
            rows.append(
                {
                    "time_s": f"{t:.10g}",
                    "joint_name": name,
                    "commanded_position_rad": f"{float(desired[i]):.12g}" if i < len(desired) else "",
                    "actual_position_rad": f"{float(pos[i]):.12g}",
                    "position_error_rad": f"{float(pos[i] - desired[i]):.12g}" if i < len(desired) else "",
                    "velocity_rad_s": f"{float(vel[i]):.12g}",
                    "measured_projected_joint_force_Nm": f"{float(measured[i]):.12g}",
                    "commanded_actuation_effort_Nm": f"{float(commanded[i]):.12g}",
                    "measurement_source": "Articulation.get_dof_projected_joint_forces",
                }
            )

    timeline.stop()
    render_summary = None
    if render is not None:
        render["writer"].detach()
        if render["write_video"]:
            make_video(render["frame_dir"], render["video_path"], render["fps"])
        render_summary = {
            "frame_dir": str(render["frame_dir"]),
            "video_path": str(render["video_path"]) if render["write_video"] else None,
            "camera_path": render["camera_path"],
            "resolution": render["resolution"],
            "fps": render["fps"],
            "render_stride_steps": render["stride"],
            "frame_count": len(list(render["frame_dir"].glob("rgb_*.png"))),
            "video_written": render["write_video"],
        }
    write_csv(out_dir / "joint_torque_measured.csv", rows)
    plot(rows, out_dir)
    summary = {
        "status": "completed",
        "physx_volume_deformable_run": not diagnostic_skip_silicone,
        "soft_hard_attachments_created": bool(attachments),
        "contact_mode": "sliding_contact_only" if contact_only else interface_model,
        "attachment_mode": "none_contact_only" if contact_only or kinematic_boundary else os.environ.get("BENDING_REAL_TORQUE_ATTACHMENT_MODE", "manual_vtx_xform"),
        "diagnostic_skip_silicone": diagnostic_skip_silicone,
        "diagnostic_skip_attachments": diagnostic_skip_attachments,
        "attachments": attachments,
        "kinematic_boundary": {
            "enabled": bool(kinematic_driver),
            "parts": {
                part: {"body_path": info["body_path"], "node_count": info["node_count"], "node_indices": info["node_indices"]}
                for part, info in (kinematic_driver or {"parts": {}})["parts"].items()
            },
        },
        "deformable_path": silicone,
        "sliding_contact": {
            "enabled": contact_only,
            "rigid_static_friction": env_float("BENDING_REAL_TORQUE_RIGID_STATIC_FRICTION", 0.02),
            "rigid_dynamic_friction": env_float("BENDING_REAL_TORQUE_RIGID_DYNAMIC_FRICTION", 0.01),
            "silicone_static_friction": env_float(
                "BENDING_REAL_TORQUE_SILICONE_STATIC_FRICTION",
                float(cfg.get("material_readback", {}).get("staticFriction", 1.0)),
            ),
            "silicone_dynamic_friction": env_float(
                "BENDING_REAL_TORQUE_SILICONE_DYNAMIC_FRICTION",
                float(cfg.get("material_readback", {}).get("dynamicFriction", 0.8)),
            ),
            "friction_combine_mode": os.environ.get("BENDING_REAL_TORQUE_FRICTION_COMBINE_MODE", "min"),
        },
        "measured_torque_source": "Articulation.get_dof_projected_joint_forces",
        "dof_names": dof_names,
        "targets_deg": targets,
        "target_scale": target_scale,
        "duration_s": duration,
        "physics_dt_s": physics_dt,
        "full_grasp_experiment_run": False,
        "max_abs_measured_projected_joint_force_Nm": max(abs(float(r["measured_projected_joint_force_Nm"])) for r in rows),
        "nan_or_inf_detected": False,
        "render": render_summary,
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    return summary


def main():
    cfg = yaml.safe_load(CONFIG.read_text())
    out_dir = PROJECT / os.environ.get("BENDING_REAL_TORQUE_RESULTS_DIR", cfg["output"]["results_dir"])
    log_dir = PROJECT / os.environ.get("BENDING_REAL_TORQUE_LOGS_DIR", cfg["output"]["logs_dir"])
    out_dir.mkdir(parents=True, exist_ok=True)
    log_dir.mkdir(parents=True, exist_ok=True)
    app_cfg = {"headless": True}
    if os.environ.get("BENDING_REAL_TORQUE_RENDER_DIR"):
        app_cfg["renderer"] = "RaytracedLighting"
    app = SimulationApp(app_cfg)
    try:
        usd, joint_info, bboxes, attachments = create_stage(cfg)
        (out_dir / "scene_creation.json").write_text(json.dumps({"usd": str(usd), "joint_info": joint_info, "attachments": attachments}, indent=2))
        summary = run_sim(app, cfg, usd, joint_info)
        print(json.dumps(summary, indent=2))
    except Exception as exc:
        failure = {
            "status": "failed",
            "failure_category": "unknown",
            "error": str(exc),
            "traceback": traceback.format_exc(),
            "full_grasp_experiment_run": False,
        }
        msg = str(exc).lower()
        if "non-finite" in msg or "nan" in msg or "inf" in msg:
            failure["failure_category"] = "deformable_or_articulation_nan"
        elif "unstable articulation" in msg:
            failure["failure_category"] = "joint_tracking_error"
        elif "volume_deformable" in msg or "cook" in msg or "deformable_hierarchy" in msg:
            failure["failure_category"] = "tet_cooking_failed"
        elif "attachment" in msg:
            failure["failure_category"] = "attachment_failure"
        elif "articulation" in msg or "dof" in msg:
            failure["failure_category"] = "joint_tracking_or_effort_measurement_failed"
        (out_dir / "summary.json").write_text(json.dumps(failure, indent=2))
        (log_dir / "run.log").write_text(failure["traceback"])
        print(json.dumps(failure, indent=2))
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
