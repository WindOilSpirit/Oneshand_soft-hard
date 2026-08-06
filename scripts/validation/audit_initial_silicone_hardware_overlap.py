#!/usr/bin/env python3
"""Audit initial silicone collision mesh overlap against hard finger colliders.

This is a geometric audit, not a visual inspection. It builds the current
deformable scene, enables candidate rigid colliders for inspection, and reports
mesh-pair distances/penetrations plus collision/material schema settings.
"""

from __future__ import annotations

import csv
import json
import math
import os
import traceback
import importlib.util
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial import cKDTree

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
CONFIG = PROJECT / "configs/bending_with_silicone_real_torque_v1.yaml"
OUT_DIR = PROJECT / "results/contact_exploration"


def load_run_module():
    path = PROJECT / "scripts/experiments/run_bending_with_silicone_real_torque_v1.py"
    spec = importlib.util.spec_from_file_location("run_bending_with_silicone_real_torque_v1", path)
    module = importlib.util.module_from_spec(spec)
    assert spec and spec.loader
    spec.loader.exec_module(module)
    return module


def gf_to_np(matrix):
    return np.array([[matrix[i][j] for j in range(4)] for i in range(4)], dtype=np.float64)


def transform_points(matrix, points):
    if len(points) == 0:
        return points
    hom = np.concatenate([points, np.ones((points.shape[0], 1), dtype=np.float64)], axis=1)
    return (hom @ matrix.T)[:, :3]


def mesh_points_faces_world(stage, prim):
    from pxr import UsdGeom

    mesh = UsdGeom.Mesh(prim)
    pts = mesh.GetPointsAttr().Get() or []
    points = np.array([[float(p[0]), float(p[1]), float(p[2])] for p in pts], dtype=np.float64)
    cache = UsdGeom.XformCache()
    points = transform_points(gf_to_np(cache.GetLocalToWorldTransform(prim)), points)
    counts = list(mesh.GetFaceVertexCountsAttr().Get() or [])
    indices = list(mesh.GetFaceVertexIndicesAttr().Get() or [])
    faces = []
    offset = 0
    for c in counts:
        f = indices[offset : offset + c]
        if c == 3:
            faces.append([int(v) for v in f])
        elif c > 3:
            for i in range(1, c - 1):
                faces.append([int(f[0]), int(f[i]), int(f[i + 1])])
        offset += c
    return points, np.array(faces, dtype=np.int64)


def attr_value(prim, names):
    for name in names:
        attr = prim.GetAttribute(name)
        if attr and attr.HasAuthoredValueOpinion():
            return attr.Get()
    return None


def tetmesh_points_faces_world(stage, prim):
    from pxr import UsdGeom

    pts = prim.GetAttribute("points").Get() or []
    points = np.array([[float(p[0]), float(p[1]), float(p[2])] for p in pts], dtype=np.float64)
    cache = UsdGeom.XformCache()
    points = transform_points(gf_to_np(cache.GetLocalToWorldTransform(prim)), points)
    values = attr_value(prim, ["surfaceFaceVertexIndices"]) or []
    faces = []
    for v in values:
        if hasattr(v, "__len__"):
            face = [int(v[i]) for i in range(len(v))]
            if len(face) == 3:
                faces.append(face)
            elif len(face) > 3:
                for i in range(1, len(face) - 1):
                    faces.append([face[0], face[i], face[i + 1]])
    return points, np.array(faces, dtype=np.int64)


def prim_points_faces_world(stage, prim):
    from pxr import UsdGeom

    if prim.IsA(UsdGeom.Mesh):
        return mesh_points_faces_world(stage, prim)
    if prim.GetTypeName() == "TetMesh":
        return tetmesh_points_faces_world(stage, prim)
    return np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int64)


def subtree_meshes(stage, root_path: str):
    from pxr import Usd, UsdGeom

    root = stage.GetPrimAtPath(root_path)
    if not root:
        return []
    return [p for p in Usd.PrimRange(root) if p.IsA(UsdGeom.Mesh)]


def combined_mesh(stage, root_path: str):
    points_all = []
    faces_all = []
    base = 0
    mesh_paths = []
    for prim in subtree_meshes(stage, root_path):
        pts, faces = mesh_points_faces_world(stage, prim)
        if len(pts) == 0:
            continue
        points_all.append(pts)
        if len(faces):
            faces_all.append(faces + base)
        base += len(pts)
        mesh_paths.append(str(prim.GetPath()))
    if not points_all:
        return np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int64), mesh_paths
    points = np.vstack(points_all)
    faces = np.vstack(faces_all) if faces_all else np.zeros((0, 3), dtype=np.int64)
    return points, faces, mesh_paths


def bbox(points):
    if len(points) == 0:
        return None
    return np.min(points, axis=0), np.max(points, axis=0)


def bbox_signed_separation(a_points, b_points):
    a = bbox(a_points)
    b = bbox(b_points)
    if a is None or b is None:
        return None
    amin, amax = a
    bmin, bmax = b
    sep_axis = np.maximum.reduce([bmin - amax, amin - bmax, np.zeros(3)])
    min_sep = float(np.linalg.norm(sep_axis))
    overlap_axis = np.minimum(amax, bmax) - np.maximum(amin, bmin)
    if np.all(overlap_axis > 0):
        penetration = float(np.min(overlap_axis))
    else:
        penetration = 0.0
    return min_sep, penetration


def closed_triangle_mesh(faces):
    edge_counts = {}
    for f in faces:
        for a, b in zip(f, f[1:] + f[:1]):
            key = tuple(sorted((int(a), int(b))))
            edge_counts[key] = edge_counts.get(key, 0) + 1
    return bool(edge_counts) and all(count == 2 for count in edge_counts.values())


def signed_penetration_depth(a_points, a_faces, b_points, b_faces):
    if len(a_points) == 0 or len(b_points) == 0 or len(a_faces) == 0 or len(b_faces) == 0:
        return None, "unavailable_empty_mesh"
    if not closed_triangle_mesh(a_faces):
        return None, "unavailable_silicone_collision_mesh_not_closed"
    if not closed_triangle_mesh(b_faces):
        return None, "unavailable_hardware_mesh_not_closed"
    try:
        import trimesh

        a_mesh = trimesh.Trimesh(vertices=a_points, faces=a_faces, process=False)
        b_mesh = trimesh.Trimesh(vertices=b_points, faces=b_faces, process=False)
        a_inside_b = b_mesh.contains(a_points)
        b_inside_a = a_mesh.contains(b_points)
        depths = []
        if np.any(a_inside_b):
            _, dist, _ = trimesh.proximity.closest_point(b_mesh, a_points[a_inside_b])
            depths.extend(float(v) for v in dist)
        if np.any(b_inside_a):
            _, dist, _ = trimesh.proximity.closest_point(a_mesh, b_points[b_inside_a])
            depths.extend(float(v) for v in dist)
        return (max(depths) if depths else 0.0), "computed_from_closed_mesh_containment"
    except Exception as exc:
        return None, f"unavailable_trimesh_error: {exc}"


def nearest_point_summary(a_points, b_points):
    if len(a_points) == 0 or len(b_points) == 0:
        return None
    tree = cKDTree(b_points)
    dists, idxs = tree.query(a_points, k=1)
    i = int(np.argmin(dists))
    j = int(idxs[i])
    delta = a_points[i] - b_points[j]
    norm = float(np.linalg.norm(delta))
    normal = delta / norm if norm > 1e-12 else np.array([0.0, 0.0, 0.0])
    return {
        "minimum_vertex_distance_stage_units": float(dists[i]),
        "silicone_point_stage_units": a_points[i].tolist(),
        "hardware_point_stage_units": b_points[j].tolist(),
        "normal_from_hardware_to_silicone": normal.tolist(),
    }


def approx_contact_count(a_points, b_points, threshold_stage):
    if len(a_points) == 0 or len(b_points) == 0:
        return 0
    tree = cKDTree(b_points)
    return int(np.count_nonzero(tree.query(a_points, k=1)[0] <= threshold_stage))


def first_attr(prim, names):
    return attr_value(prim, names)


def material_info(stage, prim):
    from pxr import UsdShade

    rel = UsdShade.MaterialBindingAPI(prim).GetDirectBindingRel()
    targets = rel.GetTargets() if rel else []
    mat_path = str(targets[0]) if targets else None
    mat_prim = stage.GetPrimAtPath(mat_path) if mat_path else None
    return {
        "material_path": mat_path,
        "static_friction": first_attr(mat_prim, ["physics:staticFriction"]) if mat_prim else None,
        "dynamic_friction": first_attr(mat_prim, ["physics:dynamicFriction"]) if mat_prim else None,
        "friction_combine_mode": first_attr(mat_prim, ["physxMaterial:frictionCombineMode"]) if mat_prim else None,
    }


def collision_info(stage, root_path):
    from pxr import Usd, UsdPhysics, PhysxSchema

    root = stage.GetPrimAtPath(root_path)
    colliders = []
    if root:
        for prim in Usd.PrimRange(root):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                physx = PhysxSchema.PhysxCollisionAPI(prim)
                colliders.append(
                    {
                        "path": str(prim.GetPath()),
                        "type": prim.GetTypeName(),
                        "apis": list(prim.GetAppliedSchemas()),
                        "approximation": first_attr(prim, ["physics:approximation", "physxCollision:approximation"]),
                        "contactOffset": physx.GetContactOffsetAttr().Get() if physx and physx.GetContactOffsetAttr() else None,
                        "restOffset": physx.GetRestOffsetAttr().Get() if physx and physx.GetRestOffsetAttr() else None,
                        "material": material_info(stage, prim),
                    }
                )
    return colliders


def main() -> None:
    # Enable all named rigid colliders for geometry auditing only. This script
    # does not run a contact experiment.
    os.environ["BENDING_REAL_TORQUE_CONTACT_ONLY"] = "1"
    os.environ["BENDING_REAL_TORQUE_COLLIDER_PARTS"] = "base,part1,part2,part3,part4"
    os.environ.setdefault("BENDING_REAL_TORQUE_COLLIDER_APPROX", "convexHull")

    app = SimulationApp({"headless": True})
    try:
        import omni.usd
        from isaacsim.core.experimental.prims import DeformablePrim
        from pxr import Usd, UsdGeom, UsdPhysics

        cfg = yaml.safe_load(CONFIG.read_text())
        create_stage = load_run_module().create_stage
        usd_path, _, _, _ = create_stage(cfg)
        ctx = omni.usd.get_context()
        ctx.open_stage(str(usd_path))
        for _ in range(80):
            app.update()
        stage = ctx.get_stage()
        silicone_root = cfg["parts"]["silicone_deformable"]
        DeformablePrim(silicone_root, deformable_type="volume")
        for _ in range(80):
            app.update()
        stage.GetRootLayer().Save()

        meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(stage))
        silicone_collision_candidates = [
            p
            for p in Usd.PrimRange(stage.GetPrimAtPath(silicone_root))
            if (p.IsA(UsdGeom.Mesh) or p.GetTypeName() == "TetMesh")
            and (p.HasAPI(UsdPhysics.CollisionAPI) or "collision" in p.GetName().lower())
        ]
        if silicone_collision_candidates:
            silicone_collision_root = str(silicone_collision_candidates[0].GetPath())
            silicone_points, silicone_faces = prim_points_faces_world(stage, silicone_collision_candidates[0])
        else:
            silicone_collision_root = f"{silicone_root}/Mesh"
            silicone_points, silicone_faces, _ = combined_mesh(stage, silicone_collision_root)

        silicone_collider_info = collision_info(stage, silicone_root)
        deformable_material = None
        if silicone_collider_info:
            deformable_material = silicone_collider_info[0].get("material")
        else:
            deformable_material = material_info(stage, stage.GetPrimAtPath(silicone_root))

        rows = []
        positive_penetrations = []
        parts = ["base", "part1", "part2", "part3", "part4"]
        for part in parts:
            root_path = cfg["parts"][part]
            hard_points, hard_faces, hard_meshes = combined_mesh(stage, root_path)
            nearest = nearest_point_summary(silicone_points, hard_points)
            bbox_sep = bbox_signed_separation(silicone_points, hard_points)
            min_sep_stage = nearest["minimum_vertex_distance_stage_units"] if nearest else None
            bbox_overlap_stage = bbox_sep[1] if bbox_sep else None
            penetration_stage, penetration_method = signed_penetration_depth(silicone_points, silicone_faces, hard_points, hard_faces)
            row = {
                "pair": f"silicone_collision_vs_{part}",
                "hardware_part": part,
                "silicone_collision_mesh": silicone_collision_root,
                "hardware_meshes": ";".join(hard_meshes),
                "minimum_separation_m": "" if min_sep_stage is None else min_sep_stage * meters_per_unit,
                "penetration_depth_m": "" if penetration_stage is None else penetration_stage * meters_per_unit,
                "penetration_method": penetration_method,
                "bbox_overlap_depth_m": "" if bbox_overlap_stage is None else bbox_overlap_stage * meters_per_unit,
                "closest_silicone_point_stage_units": "" if not nearest else json.dumps(nearest["silicone_point_stage_units"]),
                "closest_hardware_point_stage_units": "" if not nearest else json.dumps(nearest["hardware_point_stage_units"]),
                "initial_contact_point_count": approx_contact_count(
                    silicone_points,
                    hard_points,
                    float(os.environ.get("BENDING_REAL_TORQUE_CONTACT_OFFSET", "0.0001")) / meters_per_unit,
                ),
                "initial_contact_normal": "" if not nearest else json.dumps(nearest["normal_from_hardware_to_silicone"]),
                "collision_approximation": json.dumps(collision_info(stage, root_path)),
                "deformable_collider_info": json.dumps(silicone_collider_info),
                "rigid_material": json.dumps(collision_info(stage, root_path)[0]["material"]) if collision_info(stage, root_path) else "",
                "deformable_material": json.dumps(deformable_material),
                "dynamic_friction": deformable_material.get("dynamic_friction") if deformable_material else "",
                "friction_combine_mode": "",
            }
            rows.append(row)
            if penetration_stage and penetration_stage > 0:
                positive_penetrations.append(row)

        helper_rows = []
        for prim in Usd.PrimRange(stage.GetPseudoRoot()):
            path = str(prim.GetPath()).lower()
            if ("joint" in path or "pin" in path or "axis" in path or "helper" in path) and prim.HasAPI(UsdPhysics.CollisionAPI):
                helper_rows.append(str(prim.GetPath()))

        OUT_DIR.mkdir(parents=True, exist_ok=True)
        csv_path = OUT_DIR / "initial_pair_audit.csv"
        with csv_path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

        lines = [
            "# Initial Silicone-Hardware Collision Audit",
            "",
            f"Stage meters per unit: {meters_per_unit}",
            f"Silicone collision source used: `{silicone_collision_root}`",
            f"Silicone collision candidate count: {len(silicone_collision_candidates)}",
            "",
            "## Positive Penetrations",
            "",
        ]
        if positive_penetrations:
            for row in positive_penetrations:
                lines.append(
                    f"- {row['pair']}: penetration_depth_m={row['penetration_depth_m']}, "
                    f"minimum_vertex_distance_m={row['minimum_separation_m']}"
                )
        else:
            lines.append("- None computed. For this asset, exact signed penetration is unavailable because the silicone collision mesh is not closed.")
        lines.extend(["", "## Bounding-Box Overlap Risks", ""])
        for row in rows:
            lines.append(f"- {row['pair']}: bbox_overlap_depth_m={row['bbox_overlap_depth_m']}, penetration_method={row['penetration_method']}")
        lines.extend(["", "## Pair Summary", ""])
        for row in rows:
            lines.append(
                f"- {row['pair']}: min_separation_m={row['minimum_separation_m']}, "
                f"penetration_depth_m={row['penetration_depth_m']}, "
                f"bbox_overlap_depth_m={row['bbox_overlap_depth_m']}, "
                f"initial_contact_point_count={row['initial_contact_point_count']}"
            )
        lines.extend(["", "## Joint/Helper Collision Prims", ""])
        if helper_rows:
            lines.extend(f"- `{p}`" for p in helper_rows)
        else:
            lines.append("- No joint/helper collision prims found with CollisionAPI in this audit stage.")
        lines.extend(
            [
                "",
                "## Notes",
                "",
                "- This audit uses geometry and collision schema data, not render mesh visual inspection.",
                "- Positive penetration is reported separately and must be resolved before treating a contact experiment as physically valid.",
                "- Collision contact points are approximated from mesh vertex distances at the configured contact offset; raw solver contacts are recorded during dynamic scans.",
            ]
        )
        (OUT_DIR / "initial_overlap_report.md").write_text("\n".join(lines) + "\n")
        print(csv_path)
        print(OUT_DIR / "initial_overlap_report.md")
    except Exception as exc:
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        (OUT_DIR / "initial_overlap_report.md").write_text(
            "# Initial Silicone-Hardware Collision Audit\n\n"
            f"FAILED: {exc}\n\n"
            "```text\n"
            f"{traceback.format_exc()}"
            "```\n"
        )
        with (OUT_DIR / "initial_pair_audit.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=["status", "error", "traceback"])
            writer.writeheader()
            writer.writerow({"status": "failed", "error": str(exc), "traceback": traceback.format_exc()})
        print(OUT_DIR / "initial_pair_audit.csv")
        print(OUT_DIR / "initial_overlap_report.md")
    finally:
        app.close()


if __name__ == "__main__":
    main()
