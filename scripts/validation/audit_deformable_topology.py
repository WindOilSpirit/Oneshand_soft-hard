#!/usr/bin/env python3
"""Audit the cooked silicone deformable USD topology and applied schemas."""

from __future__ import annotations

import json
import math
import os
import traceback
import importlib.util
from pathlib import Path

import numpy as np
import yaml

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


def attr_value(prim, names):
    for name in names:
        attr = prim.GetAttribute(name)
        if attr and attr.HasAuthoredValueOpinion():
            return attr.Get()
    return None


def prim_points_np(prim):
    pts = prim.GetAttribute("points").Get() or []
    return np.array([[float(p[0]), float(p[1]), float(p[2])] for p in pts], dtype=np.float64)


def points_np(mesh):
    return prim_points_np(mesh.GetPrim())


def vec_array_to_lists(values):
    out = []
    for v in values or []:
        try:
            out.append([int(x) for x in v])
        except TypeError:
            out.append(int(v))
    return out


def tet_indices_flat(prim):
    values = attr_value(prim, ["tetVertexIndices", "omniphysics:restTetVtxIndices", "omniphysics:tetVertexIndices"]) or []
    flat = []
    for v in values:
        if hasattr(v, "__len__"):
            flat.extend(int(v[i]) for i in range(len(v)))
        else:
            flat.append(int(v))
    return flat


def surface_faces_from_tetmesh(prim):
    values = attr_value(prim, ["surfaceFaceVertexIndices"]) or []
    faces = []
    for v in values:
        if hasattr(v, "__len__"):
            faces.append([int(v[i]) for i in range(len(v))])
    return faces


def face_indices(mesh):
    counts = list(mesh.GetFaceVertexCountsAttr().Get() or [])
    indices = list(mesh.GetFaceVertexIndicesAttr().Get() or [])
    faces = []
    offset = 0
    for c in counts:
        face = indices[offset : offset + c]
        if c == 3:
            faces.append(face)
        elif c > 3:
            for i in range(1, c - 1):
                faces.append([face[0], face[i], face[i + 1]])
        offset += c
    return faces


def median_mesh_edge_length(points, faces, meters_per_unit):
    edges = set()
    for f in faces:
        if len(f) < 2:
            continue
        for a, b in zip(f, f[1:] + f[:1]):
            if a != b:
                edges.add(tuple(sorted((int(a), int(b)))))
    lengths = [np.linalg.norm(points[a] - points[b]) * meters_per_unit for a, b in edges if a < len(points) and b < len(points)]
    return float(np.median(lengths)) if lengths else None


def median_tet_edge_length(points, tet_indices, meters_per_unit):
    edges = set()
    for i in range(0, len(tet_indices), 4):
        tet = [int(v) for v in tet_indices[i : i + 4]]
        if len(tet) != 4:
            continue
        for a_i in range(4):
            for b_i in range(a_i + 1, 4):
                edges.add(tuple(sorted((tet[a_i], tet[b_i]))))
    lengths = [np.linalg.norm(points[a] - points[b]) * meters_per_unit for a, b in edges if a < len(points) and b < len(points)]
    return float(np.median(lengths)) if lengths else None


def is_closed_triangle_mesh(faces):
    edge_counts = {}
    for f in faces:
        for a, b in zip(f, f[1:] + f[:1]):
            key = tuple(sorted((int(a), int(b))))
            edge_counts[key] = edge_counts.get(key, 0) + 1
    if not edge_counts:
        return None
    boundary = [e for e, c in edge_counts.items() if c != 2]
    return {"closed": len(boundary) == 0, "non_manifold_or_boundary_edge_count": len(boundary), "edge_count": len(edge_counts)}


def prim_record(prim):
    return {
        "path": str(prim.GetPath()),
        "type": prim.GetTypeName(),
        "applied_apis": list(prim.GetAppliedSchemas()),
    }


def main() -> None:
    app = SimulationApp({"headless": True})
    try:
        import omni.usd
        from isaacsim.core.experimental.prims import DeformablePrim
        from pxr import Usd, UsdGeom, UsdPhysics, PhysxSchema

        cfg = yaml.safe_load(CONFIG.read_text())
        create_stage = load_run_module().create_stage
        usd_path, _, _, _ = create_stage(cfg)
        ctx = omni.usd.get_context()
        ctx.open_stage(str(usd_path))
        for _ in range(80):
            app.update()
        stage = ctx.get_stage()
        silicone_root = cfg["parts"]["silicone_deformable"]
        deformable = DeformablePrim(silicone_root, deformable_type="volume")
        _ = deformable
        for _ in range(80):
            app.update()
        stage.GetRootLayer().Save()

        meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(stage))
        scene_prim = stage.GetPrimAtPath("/World/PhysicsScene")
        gpu_dynamics = None
        if scene_prim:
            api = PhysxSchema.PhysxSceneAPI(scene_prim)
            attr = api.GetEnableGPUDynamicsAttr()
            gpu_dynamics = attr.Get() if attr else None

        records = []
        api_lines = []
        deformable_prims = []
        collision_api_prims = []
        silicone_subtree = stage.GetPrimAtPath(silicone_root)
        for prim in Usd.PrimRange(silicone_subtree):
            rec = prim_record(prim)
            records.append(rec)
            api_lines.append(f"{rec['path']} [{rec['type']}]: {', '.join(rec['applied_apis']) or '(none)'}")
            if any("Deformable" in s for s in rec["applied_apis"]) or "Deformable" in prim.GetTypeName():
                deformable_prims.append(rec)
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                collision_api_prims.append(rec)

        meshes = [p for p in Usd.PrimRange(silicone_subtree) if p.IsA(UsdGeom.Mesh) or p.GetTypeName() == "TetMesh"]
        sim_candidates = []
        collision_candidates = []
        render_candidates = []
        for p in meshes:
            name = p.GetName().lower()
            apis = list(p.GetAppliedSchemas())
            if "simulation" in name or attr_value(p, ["omniphysics:tetVertexIndices", "physxDeformable:simulationRestPoints"]):
                sim_candidates.append(p)
            if p.HasAPI(UsdPhysics.CollisionAPI) or "collision" in name:
                collision_candidates.append(p)
            if "mesh" == p.GetName().lower() or (not ("simulation" in name or "collision" in name)):
                render_candidates.append(p)

        sim_prim = sim_candidates[0] if sim_candidates else None
        coll_prim = collision_candidates[0] if collision_candidates else None
        render_prim = stage.GetPrimAtPath(f"{silicone_root}/Mesh")
        if not render_prim:
            render_prim = render_candidates[0] if render_candidates else None

        sim_stats = None
        if sim_prim:
            pts = prim_points_np(sim_prim)
            tet_indices = tet_indices_flat(sim_prim)
            sim_stats = {
                "path": str(sim_prim.GetPath()),
                "node_count": int(len(pts)),
                "tet_count": int(len(tet_indices) // 4),
                "median_edge_length_m": median_tet_edge_length(pts, list(tet_indices), meters_per_unit),
                "apis": list(sim_prim.GetAppliedSchemas()),
            }

        collision_stats = None
        if coll_prim:
            pts = prim_points_np(coll_prim)
            faces = surface_faces_from_tetmesh(coll_prim)
            if not faces and coll_prim.IsA(UsdGeom.Mesh):
                faces = face_indices(UsdGeom.Mesh(coll_prim))
            collision_stats = {
                "path": str(coll_prim.GetPath()),
                "vertex_count": int(len(pts)),
                "triangle_count": int(len(faces)),
                "median_edge_length_m": median_mesh_edge_length(pts, faces, meters_per_unit),
                "closed": is_closed_triangle_mesh(faces),
                "apis": list(coll_prim.GetAppliedSchemas()),
            }

        duplicate_collision_meshes = [str(p.GetPath()) for p in collision_candidates]
        render_collision = bool(render_prim and render_prim.HasAPI(UsdPhysics.CollisionAPI))
        old_visual = []
        old_trajectory_driven_visual = False
        visual_silicone = cfg["parts"]["silicone"]
        if stage.GetPrimAtPath(visual_silicone):
            visibility = UsdGeom.Imageable(stage.GetPrimAtPath(visual_silicone)).ComputeVisibility()
            old_visual.append(
                {
                    "path": visual_silicone,
                    "exists": True,
                    "visibility": visibility,
                }
            )
            old_trajectory_driven_visual = visibility != "invisible"

        topology = {
            "usd_path": str(usd_path),
            "stage_meters_per_unit": meters_per_unit,
            "physics_scene": {"path": "/World/PhysicsScene", "gpu_dynamics_enabled": gpu_dynamics},
            "deformable_root_prim": prim_record(stage.GetPrimAtPath(silicone_root)),
            "simulation_tetmesh_prim": sim_stats,
            "collision_mesh_prim": collision_stats,
            "render_mesh_prim": prim_record(render_prim) if render_prim else None,
            "silicone_subtree_api_inventory": records,
            "deformable_body_count": 1 if stage.GetPrimAtPath(silicone_root) else 0,
            "deformable_body_prims": deformable_prims,
            "effective_deformable_collider_count": len(collision_candidates),
            "effective_deformable_collider_prims": [prim_record(p) for p in collision_candidates],
            "render_mesh_has_collision_api": render_collision,
            "duplicate_collision_meshes_detected": len(collision_candidates) > 1,
            "duplicate_collision_meshes": duplicate_collision_meshes,
            "render_mesh_driven_by_simulation_mesh_embedding_or_skinning": "unverified_by_usd_static_schema",
            "old_trajectory_driven_visual_silicone_present": old_trajectory_driven_visual,
            "old_visual_silicone": old_visual,
            "one_collider_per_deformable_requirement": "Omni PhysX supports one effective collider per deformable; all candidates are listed and not silently removed.",
        }
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        (OUT_DIR / "deformable_topology.json").write_text(json.dumps(topology, indent=2))
        (OUT_DIR / "deformable_api_inventory.txt").write_text("\n".join(api_lines) + "\n")
        print(OUT_DIR / "deformable_topology.json")
        print(OUT_DIR / "deformable_api_inventory.txt")
    except Exception as exc:
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        (OUT_DIR / "deformable_topology.json").write_text(
            json.dumps({"status": "failed", "error": str(exc), "traceback": traceback.format_exc()}, indent=2)
        )
        (OUT_DIR / "deformable_api_inventory.txt").write_text(f"FAILED\n{traceback.format_exc()}\n")
        print(OUT_DIR / "deformable_topology.json")
        print(OUT_DIR / "deformable_api_inventory.txt")
    finally:
        app.close()


if __name__ == "__main__":
    main()
