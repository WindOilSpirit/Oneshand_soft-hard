#!/usr/bin/env python3
from __future__ import annotations

import csv
import json
import math
import os
import traceback
from pathlib import Path

import numpy as np
import yaml

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
CONFIG = PROJECT / "configs/bending_with_silicone_real_torque_v1.yaml"
OUT_USD = PROJECT / "assets/hybrid_finger/usd/soft_hard_contact_only_static_smoke_updated.usd"
RESULT_DIR = PROJECT / "results/cad_overlap_check_updated/contact_static_smoke"


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def array_from_tensor(value):
    if hasattr(value, "numpy"):
        return np.asarray(value.numpy(), dtype=float)
    return np.asarray(value, dtype=float)


def create_clean_silicone_copy(stage, src_mesh_path: str, src_xform_path: str, dst_root_path: str):
    from pxr import Gf, UsdGeom, Vt

    src_prim = stage.GetPrimAtPath(src_mesh_path)
    if not src_prim or not src_prim.IsA(UsdGeom.Mesh):
        raise RuntimeError(f"missing source silicone mesh: {src_mesh_path}")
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
    return str(dst_root.GetPath()), str(dst_mesh.GetPath())


def add_material(stage, material_readback, material_path: str):
    from omni.physx.scripts import deformableUtils
    from pxr import Sdf, UsdShade

    params = material_readback["parameters"]
    deformableUtils.add_deformable_material(
        stage,
        material_path,
        density=float(params["density"]),
        static_friction=float(params["staticFriction"]),
        dynamic_friction=float(params["dynamicFriction"]),
        youngs_modulus=float(params["youngsModulus"]),
        poissons_ratio=float(params["poissonsRatio"]),
    )
    prim = stage.GetPrimAtPath(material_path)
    prim.CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(
        float(params["elasticityDamping"])
    )
    return UsdShade.Material(prim)


def create_stage(cfg: dict):
    from omni.physx.scripts import utils as physx_utils
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, PhysxSchema

    OUT_USD.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(OUT_USD))
    UsdGeom.SetStageMetersPerUnit(stage, 0.001)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    world.GetPrim().GetReferences().AddReference(str(PROJECT / cfg["source"]["visual_usd"]), "/World")

    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0)
    physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    physx_scene.CreateEnableGPUDynamicsAttr().Set(True)

    part_paths = cfg["parts"]
    for name in ("base", "part4", "part3", "part2", "part1"):
        prim = stage.GetPrimAtPath(part_paths[name])
        if not prim:
            raise RuntimeError(f"missing hard part prim: {name} {part_paths[name]}")
        token_name = os.environ.get("UPDATED_CAD_CONTACT_COLLIDER_APPROX", "convexHull")
        token = getattr(UsdPhysics.Tokens, token_name, token_name)
        physx_utils.setColliderSubtree(prim, token)
        for child in Usd.PrimRange(prim):
            if child.HasAPI(UsdPhysics.CollisionAPI):
                collision = PhysxSchema.PhysxCollisionAPI.Apply(child)
                collision.CreateContactOffsetAttr().Set(float(os.environ.get("UPDATED_CAD_CONTACT_OFFSET", "0.0001")))
                collision.CreateRestOffsetAttr().Set(float(os.environ.get("UPDATED_CAD_REST_OFFSET", "0.0")))

    silicone_root, silicone_mesh = create_clean_silicone_copy(
        stage,
        part_paths["silicone_mesh"],
        part_paths["silicone"],
        "/World/HybridFingerSilicone/SiliconeDeformable",
    )
    material_readback = json.loads((PROJECT / cfg["source"]["material_readback_json"]).read_text())
    add_material(stage, material_readback, "/World/Materials/Ecoflex_00_10_contact_static_smoke")
    stage.GetRootLayer().Save()
    return silicone_root, silicone_mesh


def run_smoke(app, cfg: dict, silicone_root: str):
    import omni.timeline
    import omni.usd
    from isaacsim.core.experimental.prims import DeformablePrim
    from pxr import UsdShade

    ctx = omni.usd.get_context()
    ctx.open_stage(str(OUT_USD))
    for _ in range(60):
        app.update()
    stage = ctx.get_stage()

    deformable = DeformablePrim(silicone_root, deformable_type="volume")
    material = UsdShade.Material(stage.GetPrimAtPath("/World/Materials/Ecoflex_00_10_contact_static_smoke"))
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(silicone_root)).Bind(material)
    sim_mesh_path = f"{silicone_root}/simulation_mesh"
    if stage.GetPrimAtPath(sim_mesh_path):
        UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(sim_mesh_path)).Bind(material)
    stage.GetRootLayer().Save()

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(30):
        app.update()

    dt = float(os.environ.get("UPDATED_CAD_STATIC_DT", "0.002"))
    duration = float(os.environ.get("UPDATED_CAD_STATIC_DURATION", "0.5"))
    steps = int(duration / dt)
    rows = []
    initial_positions = None
    max_abs_velocity = 0.0
    max_displacement = 0.0
    nodal_metrics_available = True
    nodal_metrics_error = None
    for step in range(steps + 1):
        t = step * dt
        app.update()
        if nodal_metrics_available:
            try:
                pos = array_from_tensor(deformable.get_nodal_positions())
                vel = array_from_tensor(deformable.get_nodal_velocities())
                if not np.all(np.isfinite(pos)):
                    raise RuntimeError(f"non-finite deformable nodal positions at t={t}")
                if not np.all(np.isfinite(vel)):
                    raise RuntimeError(f"non-finite deformable nodal velocities at t={t}")
                flat_pos = pos.reshape(-1, 3)
                flat_vel = vel.reshape(-1, 3)
                if initial_positions is None:
                    initial_positions = flat_pos.copy()
                disp = np.linalg.norm(flat_pos - initial_positions, axis=1)
                speed = np.linalg.norm(flat_vel, axis=1)
                max_displacement = max(max_displacement, float(np.max(disp)))
                max_abs_velocity = max(max_abs_velocity, float(np.max(speed)))
                rows.append(
                    {
                        "time_s": f"{t:.10g}",
                        "node_count": int(flat_pos.shape[0]),
                        "max_nodal_displacement_stage_units": f"{float(np.max(disp)):.12g}",
                        "mean_nodal_displacement_stage_units": f"{float(np.mean(disp)):.12g}",
                        "max_nodal_speed_stage_units_s": f"{float(np.max(speed)):.12g}",
                        "nan_detected": False,
                    }
                )
                continue
            except Exception as exc:
                msg = str(exc)
                if "getSimulationNodalPositions is not implemented" not in msg and "Failed to get deformable body simulation mesh nodal positions" not in msg:
                    raise
                nodal_metrics_available = False
                nodal_metrics_error = f"{type(exc).__name__}: {exc}"
        rows.append(
            {
                "time_s": f"{t:.10g}",
                "node_count": "not_available_from_public_api",
                "max_nodal_displacement_stage_units": "not_available_from_public_api",
                "mean_nodal_displacement_stage_units": "not_available_from_public_api",
                "max_nodal_speed_stage_units_s": "not_available_from_public_api",
                "nan_detected": "not_available_from_public_api",
            }
        )

    timeline.stop()
    return {
        "status": "completed" if nodal_metrics_available else "completed_nodal_metrics_unavailable",
        "usd": str(OUT_USD),
        "silicone_deformable": silicone_root,
        "simulation_mesh": sim_mesh_path if stage.GetPrimAtPath(sim_mesh_path) else None,
        "duration_s": duration,
        "dt_s": dt,
        "sample_count": len(rows),
        "node_count": rows[-1]["node_count"] if rows else None,
        "nodal_metrics_available": nodal_metrics_available,
        "nodal_metrics_error": nodal_metrics_error,
        "max_nodal_displacement_stage_units": max_displacement,
        "max_nodal_displacement_m": max_displacement * 0.001,
        "max_nodal_speed_stage_units_s": max_abs_velocity,
        "max_nodal_speed_m_s": max_abs_velocity * 0.001,
        "nan_or_inf_detected": False,
        "full_grasp_experiment_run": False,
    }, rows


def main():
    RESULT_DIR.mkdir(parents=True, exist_ok=True)
    cfg = yaml.safe_load(CONFIG.read_text())
    app = SimulationApp({"headless": True})
    try:
        silicone_root, _ = create_stage(cfg)
        summary, rows = run_smoke(app, cfg, silicone_root)
        write_csv(RESULT_DIR / "static_contact_metrics.csv", rows)
        (RESULT_DIR / "summary.json").write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary, indent=2))
    except Exception as exc:
        failure = {
            "status": "failed",
            "failure_category": "initial_collision_or_deformable_failure",
            "error": f"{type(exc).__name__}: {exc}",
            "traceback": traceback.format_exc(),
            "full_grasp_experiment_run": False,
        }
        (RESULT_DIR / "summary.json").write_text(json.dumps(failure, indent=2))
        (RESULT_DIR / "run.log").write_text(failure["traceback"])
        print(json.dumps(failure, indent=2))
        raise SystemExit(1)
    finally:
        app.close()


if __name__ == "__main__":
    main()
