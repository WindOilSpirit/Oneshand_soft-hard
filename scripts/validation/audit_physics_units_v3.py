#!/usr/bin/env python3
"""Unit audit gate for the v3 contact/torque experiment.

This script creates an independent v3 physics USD from the confirmed visual USD
and reads authored USD values back without modifying the source visual asset.
"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import yaml

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/contact_torque_v3/unit_audit"
BASE_CONFIG = PROJECT / "configs/bending_with_silicone_real_torque_v1.yaml"
PHYSICS_USD = PROJECT / "assets/hybrid_finger/usd/contact_torque_v3_unit_audit_source.usd"
MATERIAL_PATH = "/World/Materials/Ecoflex_00_10_real_torque_v1"
PHYSICS_SCENE_PATH = "/World/PhysicsScene"
LINK_NAMES = ("base", "part4", "part3", "part2", "part1")
JOINT_NAMES = ("theta1_part3_to_part4", "theta2_part2_to_part3", "theta3_part1_to_part2")


def _attr(prim, name, default=None):
    attr = prim.GetAttribute(name)
    if not attr:
        return default
    value = attr.Get()
    return default if value is None else value


def _vec(value):
    if value is None:
        return None
    return [float(value[i]) for i in range(len(value))]


def _mesh_volume_stage_units(stage, mesh_path: str) -> float | None:
    """Signed triangle volume in stage length units^3."""
    from pxr import UsdGeom

    prim = stage.GetPrimAtPath(mesh_path)
    if not prim or not prim.IsA(UsdGeom.Mesh):
        return None
    mesh = UsdGeom.Mesh(prim)
    pts = mesh.GetPointsAttr().Get()
    counts = mesh.GetFaceVertexCountsAttr().Get()
    indices = mesh.GetFaceVertexIndicesAttr().Get()
    if not pts or not counts or not indices:
        return None
    cache = UsdGeom.XformCache()
    mat = cache.GetLocalToWorldTransform(prim)
    world_pts = np.array([[float(q[0]), float(q[1]), float(q[2])] for q in (mat.Transform(p) for p in pts)])
    cursor = 0
    volume = 0.0
    for count in counts:
        face = list(indices[cursor : cursor + count])
        cursor += count
        if len(face) < 3:
            continue
        p0 = world_pts[face[0]]
        for j in range(1, len(face) - 1):
            p1 = world_pts[face[j]]
            p2 = world_pts[face[j + 1]]
            volume += float(np.dot(p0, np.cross(p1, p2))) / 6.0
    return abs(volume)


def _read_units(stage):
    from pxr import UsdGeom, UsdPhysics

    return {
        "metersPerUnit": float(UsdGeom.GetStageMetersPerUnit(stage)),
        "kilogramsPerUnit": float(UsdPhysics.GetStageKilogramsPerUnit(stage)),
        "kilogramsPerUnit_authored": stage.HasAuthoredMetadata("kilogramsPerUnit"),
        "upAxis": str(UsdGeom.GetStageUpAxis(stage)),
        "timeCodesPerSecond": float(stage.GetTimeCodesPerSecond()),
    }


def _read_scene(stage):
    from pxr import PhysxSchema

    prim = stage.GetPrimAtPath(PHYSICS_SCENE_PATH)
    physx = PhysxSchema.PhysxSceneAPI(prim)
    return {
        "path": PHYSICS_SCENE_PATH,
        "gravityDirection": _vec(_attr(prim, "physics:gravityDirection")),
        "gravityMagnitude": _attr(prim, "physics:gravityMagnitude"),
        "timeStepsPerSecond": physx.GetTimeStepsPerSecondAttr().Get() if physx else None,
        "enableGPUDynamics": physx.GetEnableGPUDynamicsAttr().Get() if physx else None,
    }


def _read_links(stage, cfg):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, PhysxSchema

    out = {}
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)
    for name in LINK_NAMES:
        prim = stage.GetPrimAtPath(cfg["parts"][name])
        mass_api = UsdPhysics.MassAPI(prim)
        rng = cache.ComputeWorldBound(prim).ComputeAlignedRange() if prim else None
        colliders = []
        if prim:
            for child in Usd.PrimRange(prim):
                if child.HasAPI(UsdPhysics.CollisionAPI):
                    physx_collision = PhysxSchema.PhysxCollisionAPI(child)
                    child_rng = cache.ComputeWorldBound(child).ComputeAlignedRange()
                    colliders.append(
                        {
                            "path": str(child.GetPath()),
                            "type": child.GetTypeName(),
                            "contactOffset": physx_collision.GetContactOffsetAttr().Get() if physx_collision else None,
                            "restOffset": physx_collision.GetRestOffsetAttr().Get() if physx_collision else None,
                            "approximation": child.GetAttribute("physics:approximation").Get()
                            if child.GetAttribute("physics:approximation")
                            else None,
                            "aabb_min": _vec(child_rng.GetMin()),
                            "aabb_max": _vec(child_rng.GetMax()),
                        }
                    )
        out[name] = {
            "path": cfg["parts"][name],
            "mass": mass_api.GetMassAttr().Get() if mass_api else None,
            "centerOfMass": _vec(mass_api.GetCenterOfMassAttr().Get()) if mass_api else None,
            "diagonalInertia": _vec(mass_api.GetDiagonalInertiaAttr().Get()) if mass_api else None,
            "principalAxes": str(mass_api.GetPrincipalAxesAttr().Get()) if mass_api else None,
            "aabb_min": _vec(rng.GetMin()) if rng else None,
            "aabb_max": _vec(rng.GetMax()) if rng else None,
            "colliders": colliders,
        }
    return out


def _read_joints(stage):
    from pxr import UsdPhysics

    out = {}
    for name in JOINT_NAMES:
        path = f"/World/soft_hard_geometry/Joints/{name}"
        prim = stage.GetPrimAtPath(path)
        drive = UsdPhysics.DriveAPI(prim, "angular")
        out[name] = {
            "path": path,
            "axis": _attr(prim, "physics:axis"),
            "lowerLimit": _attr(prim, "physics:lowerLimit"),
            "upperLimit": _attr(prim, "physics:upperLimit"),
            "body0": [str(p) for p in prim.GetRelationship("physics:body0").GetTargets()] if prim else [],
            "body1": [str(p) for p in prim.GetRelationship("physics:body1").GetTargets()] if prim else [],
            "driveType": drive.GetTypeAttr().Get() if drive else None,
            "targetPosition": drive.GetTargetPositionAttr().Get() if drive else None,
            "targetVelocity": drive.GetTargetVelocityAttr().Get() if drive else None,
            "stiffness": drive.GetStiffnessAttr().Get() if drive else None,
            "damping": drive.GetDampingAttr().Get() if drive else None,
            "maxForce": drive.GetMaxForceAttr().Get() if drive else None,
        }
    return out


def _read_material(stage):
    prim = stage.GetPrimAtPath(MATERIAL_PATH)
    keys = [
        "omniphysics:density",
        "omniphysics:youngsModulus",
        "omniphysics:poissonsRatio",
        "omniphysics:staticFriction",
        "omniphysics:dynamicFriction",
        "physxDeformableMaterial:elasticityDamping",
    ]
    return {key: _attr(prim, key) for key in keys}


def _converted(raw, cfg):
    units = raw["stage_units"]
    mpu = float(units["metersPerUnit"])
    kpu = float(units["kilogramsPerUnit"])
    mat = raw["deformable_material"]
    # PhysX deformable schema uses stage mass/(stage length * s^2) for Young's modulus.
    young_si = None if mat["omniphysics:youngsModulus"] is None else float(mat["omniphysics:youngsModulus"]) * kpu / mpu
    # Density raw unit is stage mass/stage length^3.
    density_si = None if mat["omniphysics:density"] is None else float(mat["omniphysics:density"]) * kpu / (mpu**3)
    links = {}
    for name, info in raw["rigid_links"].items():
        mass_si = None if info["mass"] is None else float(info["mass"]) * kpu
        inertia_si = None
        if info["diagonalInertia"] is not None:
            inertia_si = [float(v) * kpu * (mpu**2) for v in info["diagonalInertia"]]
        colliders = []
        for col in info["colliders"]:
            colliders.append(
                {
                    "path": col["path"],
                    "contactOffset_m": None if col["contactOffset"] is None else float(col["contactOffset"]) * mpu,
                    "contactOffset_mm": None if col["contactOffset"] is None else float(col["contactOffset"]) * mpu * 1000.0,
                    "contactOffset_um": None if col["contactOffset"] is None else float(col["contactOffset"]) * mpu * 1.0e6,
                    "restOffset_m": None if col["restOffset"] is None else float(col["restOffset"]) * mpu,
                    "restOffset_mm": None if col["restOffset"] is None else float(col["restOffset"]) * mpu * 1000.0,
                }
            )
        links[name] = {"mass_kg": mass_si, "diagonalInertia_kg_m2": inertia_si, "colliders": colliders}
    sim_volume_stage = raw["silicone_mesh"]["simulation_volume_stage_units3"]
    render_volume_stage = raw["silicone_mesh"]["render_volume_stage_units3"]
    density_claimed = float(cfg["material_readback"]["parameters"]["density"])
    return {
        "stage_units": units,
        "deformable_material": {
            "density_kg_m3_if_raw_stage_units": density_si,
            "youngsModulus_Pa_if_raw_stage_units": young_si,
            "poissonsRatio": mat["omniphysics:poissonsRatio"],
            "elasticityDamping": mat["physxDeformableMaterial:elasticityDamping"],
        },
        "rigid_links": links,
        "silicone_mesh": {
            "simulation_volume_m3": None if sim_volume_stage is None else sim_volume_stage * (mpu**3),
            "render_volume_m3": None if render_volume_stage is None else render_volume_stage * (mpu**3),
            "expected_mass_from_claimed_density_kg_sim": None
            if sim_volume_stage is None
            else density_claimed * sim_volume_stage * (mpu**3),
            "expected_mass_from_raw_density_interpreted_as_stage_kg_sim": None
            if sim_volume_stage is None or mat["omniphysics:density"] is None
            else float(mat["omniphysics:density"]) * sim_volume_stage * kpu,
        },
        "claims": {
            "density_kg_m3": density_claimed,
            "youngsModulus_Pa": float(cfg["material_readback"]["parameters"]["youngsModulus"]),
            "poissonsRatio": float(cfg["material_readback"]["parameters"]["poissonsRatio"]),
        },
    }


def _report(raw, converted):
    claims = converted["claims"]
    mat = converted["deformable_material"]
    young_ratio = mat["youngsModulus_Pa_if_raw_stage_units"] / claims["youngsModulus_Pa"]
    density_ratio = mat["density_kg_m3_if_raw_stage_units"] / claims["density_kg_m3"]
    lines = [
        "# Unit Consistency Report",
        "",
        f"- metersPerUnit: `{raw['stage_units']['metersPerUnit']}`",
        f"- kilogramsPerUnit readback: `{raw['stage_units']['kilogramsPerUnit']}`; authored: `{raw['stage_units']['kilogramsPerUnit_authored']}`",
        f"- upAxis: `{raw['stage_units']['upAxis']}`",
        f"- gravityMagnitude raw: `{raw['physics_scene']['gravityMagnitude']}`",
        f"- timeStepsPerSecond raw: `{raw['physics_scene']['timeStepsPerSecond']}`",
        "",
        "## Material Conversion",
        "",
        f"- Authored Young's modulus raw: `{raw['deformable_material']['omniphysics:youngsModulus']}`",
        f"- Converted Young's modulus: `{mat['youngsModulus_Pa_if_raw_stage_units']:.6g} Pa`",
        f"- Claimed Young's modulus: `{claims['youngsModulus_Pa']:.6g} Pa`",
        f"- Ratio converted/claimed: `{young_ratio:.6g}`",
        f"- Authored density raw: `{raw['deformable_material']['omniphysics:density']}`",
        f"- Converted density: `{mat['density_kg_m3_if_raw_stage_units']:.6g} kg/m^3`",
        f"- Claimed density: `{claims['density_kg_m3']:.6g} kg/m^3`",
        f"- Ratio converted/claimed: `{density_ratio:.6g}`",
        "",
        "## Contact Offsets",
        "",
    ]
    for link, info in converted["rigid_links"].items():
        for col in info["colliders"]:
            lines.append(
                f"- {link} `{col['path']}`: contactOffset `{col['contactOffset_m']} m`, "
                f"`{col['contactOffset_mm']} mm`, `{col['contactOffset_um']} um`; "
                f"restOffset `{col['restOffset_m']} m`, `{col['restOffset_mm']} mm`"
            )
    lines += [
        "",
        "## Rigid Inertia",
        "",
    ]
    for link, info in converted["rigid_links"].items():
        lines.append(f"- {link}: mass `{info['mass_kg']} kg`, diagonal inertia `{info['diagonalInertia_kg_m2']} kg*m^2`")
    lines += [
        "",
        "## Gate Result",
        "",
    ]
    if abs(math.log10(max(young_ratio, 1e-30))) > 1 or abs(math.log10(max(density_ratio, 1e-30))) > 1:
        lines.append("- FAILED: at least one material value differs from the claimed SI value by more than 10x if the authored USD values are interpreted as stage units.")
    else:
        lines.append("- PASSED: material values are within 10x of claimed SI under the current conversion assumption.")
    if not raw["stage_units"]["kilogramsPerUnit_authored"]:
        lines.append("- WARNING: kilogramsPerUnit is not explicitly authored on the stage.")
    lines.append("- NOTE: runtime deformable mass/free-fall response is not yet measured by this static audit.")
    return "\n".join(lines) + "\n"


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    cfg = yaml.safe_load(BASE_CONFIG.read_text())
    cfg["output"]["usd"] = str(PHYSICS_USD.relative_to(PROJECT))
    cfg["output"]["results_dir"] = "results/contact_torque_v3/unit_audit/source_stage"
    cfg["output"]["logs_dir"] = "logs/contact_torque_v3/unit_audit"
    cfg["pingpong_ball"]["enabled"] = False
    cfg["simulation"]["gravity_enabled"] = False
    cfg["material_readback"] = json.loads((PROJECT / cfg["source"]["material_readback_json"]).read_text())

    # Create an independent USD using the existing stage-builder, but no old
    # result directory is touched.
    app = SimulationApp({"headless": True})
    try:
        sys.path.insert(0, str(PROJECT / "scripts"))
        import run_bending_with_silicone_real_torque_v1 as v1
        from pxr import Usd, UsdGeom, UsdPhysics

        os.environ["BENDING_REAL_TORQUE_ENABLE_COLLIDERS"] = "1"
        os.environ["BENDING_REAL_TORQUE_COLLIDER_PARTS"] = "base,part1,part2,part3,part4"
        usd_path, joint_info, _, _ = v1.create_stage(cfg)
        stage = Usd.Stage.Open(str(usd_path))
        raw = {
            "usd": str(usd_path),
            "stage_units": _read_units(stage),
            "physics_scene": _read_scene(stage),
            "rigid_links": _read_links(stage, cfg),
            "joints": _read_joints(stage),
            "deformable_material": _read_material(stage),
            "joint_info_from_builder": joint_info,
            "silicone_mesh": {
                "render_mesh_path": cfg["parts"]["silicone_mesh"],
                "simulation_mesh_path": cfg["parts"]["silicone_deformable"] + "/simulation_mesh",
                "collision_mesh_path": cfg["parts"]["silicone_deformable"] + "/collision_mesh",
                "render_volume_stage_units3": _mesh_volume_stage_units(stage, cfg["parts"]["silicone_mesh"]),
                "simulation_volume_stage_units3": _mesh_volume_stage_units(stage, cfg["parts"]["silicone_deformable"] + "/simulation_mesh"),
            },
            "source_code_evidence": {
                "deformableUtils": os.environ.get("ISAACSIM_DEFORMABLE_UTILS_PATH", "<set ISAACSIM_DEFORMABLE_UTILS_PATH to inspect installed deformableUtils.py>"),
                "youngs_default_formula": "5.0e5 * metersPerUnit / kilogramsPerUnit",
            },
            "claimed_values": cfg["material_readback"]["parameters"],
        }
        converted = _converted(raw, cfg)
        (OUT / "raw_usd_values.json").write_text(json.dumps(raw, indent=2))
        (OUT / "converted_si_values.json").write_text(json.dumps(converted, indent=2))
        (OUT / "unit_consistency_report.md").write_text(_report(raw, converted))
        print(json.dumps({"status": "completed", "unit_audit_dir": str(OUT)}, indent=2))
        return 0
    finally:
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())
