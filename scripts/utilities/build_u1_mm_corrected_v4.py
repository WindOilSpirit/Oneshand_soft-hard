#!/usr/bin/env python3
"""Build an independent U1 millimeter-stage corrected physics USD."""

from __future__ import annotations

import csv
import json
import os
import sys
from pathlib import Path

import yaml

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/validated/unit_timing_v4/u1_mm"
USD_PATH = PROJECT / "assets/hybrid_finger/usd/soft_hard_u1_mm_corrected_v4.usd"
BASE_CONFIG = PROJECT / "configs/bending_with_silicone_real_torque_v1.yaml"
L = 0.001
M = 1.0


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


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    app = SimulationApp({"headless": True})
    try:
        sys.path.insert(0, str(PROJECT / "scripts"))
        import run_bending_with_silicone_real_torque_v1 as v1
        from pxr import PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

        cfg = yaml.safe_load(BASE_CONFIG.read_text())
        cfg["output"]["usd"] = str(USD_PATH.relative_to(PROJECT))
        cfg["output"]["results_dir"] = "results/validated/unit_timing_v4/u1_mm/source_stage"
        cfg["output"]["logs_dir"] = "logs/unit_timing_v4/u1_mm"
        cfg["pingpong_ball"]["enabled"] = False
        cfg["simulation"]["gravity_enabled"] = True
        cfg["simulation"]["physics_dt"] = 0.002
        cfg["drive"]["targets_deg"] = {
            "theta1_part3_to_part4": 0.0,
            "theta2_part2_to_part3": -30.0,
            "theta3_part1_to_part2": 0.0,
        }
        cfg["material_readback"] = json.loads((PROJECT / cfg["source"]["material_readback_json"]).read_text())

        old_env = {k: os.environ.get(k) for k in ("BENDING_REAL_TORQUE_ENABLE_COLLIDERS", "BENDING_REAL_TORQUE_SKIP_SILICONE")}
        os.environ["BENDING_REAL_TORQUE_ENABLE_COLLIDERS"] = "0"
        os.environ["BENDING_REAL_TORQUE_SKIP_SILICONE"] = "0"
        try:
            usd, joint_info, _, _ = v1.create_stage(cfg)
        finally:
            for k, v in old_env.items():
                if v is None:
                    os.environ.pop(k, None)
                else:
                    os.environ[k] = v

        stage = Usd.Stage.Open(str(usd))
        UsdGeom.SetStageMetersPerUnit(stage, L)
        UsdPhysics.SetStageKilogramsPerUnit(stage, M)
        stage.SetTimeCodesPerSecond(500)
        scene = stage.GetPrimAtPath("/World/PhysicsScene")
        scene.GetAttribute("physics:gravityMagnitude").Set(9810.0)
        physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene)
        physx_scene.CreateTimeStepsPerSecondAttr().Set(500)

        mat = stage.GetPrimAtPath("/World/Materials/Ecoflex_00_10_real_torque_v1")
        mat.GetAttribute("omniphysics:density").Set(1.04e-6)
        mat.GetAttribute("omniphysics:youngsModulus").Set(55.0)
        mat.GetAttribute("omniphysics:poissonsRatio").Set(0.42)
        mat.GetAttribute("omniphysics:dynamicFriction").Set(0.8)
        mat.GetAttribute("physxDeformableMaterial:elasticityDamping").Set(0.1)

        rb_cfg = cfg["rigid_body"]
        inertia_si = {
            "base": rb_cfg["fixed_diagonal_inertia"],
            "part4": rb_cfg["fixed_diagonal_inertia"],
            "part3": rb_cfg["moving_diagonal_inertia"],
            "part2": rb_cfg["moving_diagonal_inertia"],
            "part1": rb_cfg["moving_diagonal_inertia"],
        }
        mass_targets = {
            "base": rb_cfg["base_mass_kg"],
            "part4": rb_cfg["fixed_part_mass_kg"],
            "part3": rb_cfg["moving_link_mass_kg"],
            "part2": rb_cfg["moving_link_mass_kg"],
            "part1": rb_cfg["moving_link_mass_kg"],
        }
        for name, path in cfg["parts"].items():
            if name not in mass_targets:
                continue
            prim = stage.GetPrimAtPath(path)
            mass_api = UsdPhysics.MassAPI.Apply(prim)
            mass_api.CreateMassAttr().Set(float(mass_targets[name]) / M)
            mass_api.CreateCenterOfMassAttr().Set((0.0, 0.0, 0.0))
            mass_api.CreateDiagonalInertiaAttr().Set(tuple(float(v) / (M * L * L) for v in inertia_si[name]))

        authored = {
            "usd": str(usd),
            "metersPerUnit": UsdGeom.GetStageMetersPerUnit(stage),
            "kilogramsPerUnit": UsdPhysics.GetStageKilogramsPerUnit(stage),
            "timeStepsPerSecond": physx_scene.GetTimeStepsPerSecondAttr().Get(),
            "gravityMagnitude": scene.GetAttribute("physics:gravityMagnitude").Get(),
            "material": {
                "density": mat.GetAttribute("omniphysics:density").Get(),
                "youngsModulus": mat.GetAttribute("omniphysics:youngsModulus").Get(),
                "poissonsRatio": mat.GetAttribute("omniphysics:poissonsRatio").Get(),
                "dynamicFriction": mat.GetAttribute("omniphysics:dynamicFriction").Get(),
                "elasticityDamping": mat.GetAttribute("physxDeformableMaterial:elasticityDamping").Get(),
            },
            "joint_info": joint_info,
        }
        stage.GetRootLayer().Save()

        converted = {
            "density_kg_m3": authored["material"]["density"] * M / (L**3),
            "youngsModulus_Pa": authored["material"]["youngsModulus"] * M / L,
            "gravity_m_s2": authored["gravityMagnitude"] * L,
        }
        mass_rows = []
        for name in ("base", "part4", "part3", "part2", "part1"):
            prim = stage.GetPrimAtPath(cfg["parts"][name])
            mass_api = UsdPhysics.MassAPI(prim)
            raw_i = _vec(mass_api.GetDiagonalInertiaAttr().Get())
            mass_rows.append(
                {
                    "link": name,
                    "mass_raw": mass_api.GetMassAttr().Get(),
                    "mass_kg_si": mass_api.GetMassAttr().Get() * M,
                    "diagonal_inertia_raw": raw_i,
                    "diagonal_inertia_kg_m2_si": [v * M * L * L for v in raw_i],
                }
            )
        drive_rows = []
        for joint in ("theta1_part3_to_part4", "theta2_part2_to_part3", "theta3_part1_to_part2"):
            prim = stage.GetPrimAtPath(f"/World/soft_hard_geometry/Joints/{joint}")
            drive = UsdPhysics.DriveAPI(prim, "angular")
            stiffness = drive.GetStiffnessAttr().Get()
            damping = drive.GetDampingAttr().Get()
            max_force = drive.GetMaxForceAttr().Get()
            drive_rows.append(
                {
                    "joint": joint,
                    "drive_type": drive.GetTypeAttr().Get(),
                    "angular_stiffness_raw": stiffness,
                    "angular_stiffness_Nm_per_rad_if_stage_torque": stiffness * M * L * L,
                    "angular_damping_raw": damping,
                    "angular_damping_Nm_s_per_rad_if_stage_torque": damping * M * L * L,
                    "maxForce_raw": max_force,
                    "max_torque_Nm_if_stage_torque": max_force * M * L * L,
                    "targetPosition": drive.GetTargetPositionAttr().Get(),
                    "targetVelocity": drive.GetTargetVelocityAttr().Get(),
                }
            )

        (OUT / "authored_values.json").write_text(json.dumps(authored, indent=2))
        (OUT / "converted_si_values.json").write_text(json.dumps(converted, indent=2))
        with (OUT / "rigid_mass_inertia.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(mass_rows[0].keys()))
            writer.writeheader()
            writer.writerows(mass_rows)
        with (OUT / "drive_conversion.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(drive_rows[0].keys()))
            writer.writeheader()
            writer.writerows(drive_rows)
        (OUT / "report.md").write_text(
            "# U1 mm corrected v4\n\n"
            "- Authored density: `1.04e-6` stage_mass/stage_length^3.\n"
            "- Authored Young's modulus: `55.0` stage pressure units.\n"
            "- Authored gravity: `9810` stage_length/s^2.\n"
            "- Rigid inertia authored from SI inertia using `inertia_stage = inertia_SI / (M * L^2)`.\n"
            "- Hardware-silicone contact and attachment are not enabled in this USD.\n"
        )
        print(json.dumps({"status": "completed", "usd": str(usd), "out": str(OUT)}, indent=2))
    finally:
        app.close()


if __name__ == "__main__":
    main()
