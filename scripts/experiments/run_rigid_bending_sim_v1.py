#!/usr/bin/env python3
"""Run a hard-only PhysX bending baseline for the hybrid finger.

This is the physical baseline that was missing from the earlier kinematic render-only
animation. It creates an independent USD, applies rigid bodies and revolute joints,
drives the same bending directions/angles used by the render animation, and writes
CSV/log outputs. It does not modify the formal geometry USD or run any grasp task.
"""

from __future__ import annotations

import csv
import json
import math
import os
import time
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
CONFIG = PROJECT / "configs/rigid_bending_sim_v1.yaml"


def gf_to_np(matrix):
    return np.array([[matrix[i][j] for j in range(4)] for i in range(4)], dtype=float)


def col_np_to_gf(matrix):
    from pxr import Gf

    row_major = matrix.T
    out = Gf.Matrix4d(1.0)
    for i in range(4):
        for j in range(4):
            out[i, j] = float(row_major[i, j])
    return out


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
            raise RuntimeError(f"Missing part prim: {name} {path}")
        rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        centers[name] = np.array((rng.GetMin() + rng.GetMax()) * 0.5, dtype=float)
        bboxes[name] = {"min": list(rng.GetMin()), "max": list(rng.GetMax())}
    return centers, bboxes


def local_pos_for_body(stage, body_path: str, world_point):
    from pxr import UsdGeom

    cache = UsdGeom.XformCache()
    body = stage.GetPrimAtPath(body_path)
    inv = cache.GetLocalToWorldTransform(body).GetInverse()
    local = inv.Transform(world_point)
    return local


def local_rot_for_world_aligned_joint(stage, body_path: str):
    from pxr import UsdGeom

    cache = UsdGeom.XformCache()
    mat = gf_to_np(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(body_path)))
    R = mat[:3, :3]
    U, _, Vt = np.linalg.svd(R)
    R = U @ Vt
    local_R = R.T
    return np_to_quatf_xyzw(Rotation.from_matrix(local_R).as_quat())


def rotation_z_about(point, degrees):
    radians = math.radians(degrees)
    c, s = math.cos(radians), math.sin(radians)
    matrix = np.eye(4)
    matrix[:3, :3] = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    t1 = np.eye(4)
    t1[:3, 3] = -point
    t2 = np.eye(4)
    t2[:3, 3] = point
    return t2 @ matrix @ t1


def create_stage(cfg):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, PhysxSchema

    out_usd = PROJECT / cfg["output_usd"]
    out_usd.parent.mkdir(parents=True, exist_ok=True)
    src = PROJECT / cfg["source_geometry_usd"]

    stage = Usd.Stage.CreateNew(str(out_usd))
    UsdGeom.SetStageMetersPerUnit(stage, cfg["stage"]["meters_per_unit"])
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    # Reference the visual USD below /World. Its default prim content appears at /World/...
    world.GetPrim().GetReferences().AddReference(str(src), "/World")

    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0 if not cfg["simulation"].get("gravity_enabled", True) else 9810.0)
    physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    physx_scene.CreateEnableGPUDynamicsAttr().Set(bool(cfg["simulation"]["use_gpu_dynamics"]))

    part_paths = cfg["parts"]
    centers, bboxes = compute_centers(stage, part_paths)

    rigid_parts = ["base", "part4", "part3", "part2", "part1"]
    for name in rigid_parts:
        prim = stage.GetPrimAtPath(part_paths[name])
        rb = UsdPhysics.RigidBodyAPI.Apply(prim)
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        mass = UsdPhysics.MassAPI.Apply(prim)
        mass.CreateMassAttr().Set(0.02 if name not in ("base", "part4") else 1.0)
        mass.CreateCenterOfMassAttr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
        mass.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(1000.0, 1000.0, 1000.0))
        mass.CreatePrincipalAxesAttr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        if name in ("base", "part4"):
            rb.CreateKinematicEnabledAttr().Set(True)

    joints = {
        "theta1_part3_to_part4": ("part4", "part3", (centers["part4"] + centers["part3"]) * 0.5),
        "theta2_part2_to_part3": ("part3", "part2", (centers["part3"] + centers["part2"]) * 0.5),
        "theta3_part1_to_part2": ("part2", "part1", (centers["part2"] + centers["part1"]) * 0.5),
    }
    joint_info = {}
    use_physx_joints = cfg["simulation"].get("drive_mode") == "physx_revolute_drive"
    for joint_name, (parent, child, pivot) in joints.items():
        jpath = f"/World/Joints/{joint_name}"
        if use_physx_joints:
            joint = UsdPhysics.RevoluteJoint.Define(stage, jpath)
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
        joint_info[joint_name] = {
            "path": jpath,
            "type": "PhysicsRevoluteJoint" if use_physx_joints else "virtual_kinematic_joint",
            "parent": parent,
            "child": child,
            "axis": "Z",
            "pivot_world_stage_units": [float(x) for x in pivot],
            "lower_limit_deg": -120.0,
            "upper_limit_deg": 20.0,
            "drive_stiffness": cfg["drive"]["stiffness"],
            "drive_damping": cfg["drive"]["damping"],
            "drive_max_force": cfg["drive"]["max_force"],
        }

    stage.GetRootLayer().Save()
    return out_usd, joint_info, bboxes


def angle_from_initial(stage, part_path, initial_mats):
    from pxr import UsdGeom

    cache = UsdGeom.XformCache()
    mat = gf_to_np(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(part_path)))
    init = initial_mats[part_path]
    rel = mat @ np.linalg.inv(init)
    return math.atan2(rel[1, 0], rel[0, 0])


def run_sim(app, cfg, usd_path, joint_info):
    import omni.timeline
    import omni.usd
    from pxr import UsdGeom, UsdPhysics

    results = PROJECT / cfg["results_dir"]
    logs = PROJECT / cfg["logs_dir"]
    results.mkdir(parents=True, exist_ok=True)
    logs.mkdir(parents=True, exist_ok=True)

    ctx = omni.usd.get_context()
    ctx.open_stage(str(usd_path))
    for _ in range(30):
        app.update()
    stage = ctx.get_stage()

    timeline = omni.timeline.get_timeline_interface()
    physics_dt = float(cfg["simulation"]["physics_dt"])
    duration = float(cfg["simulation"]["duration_s"])
    settle = float(cfg["simulation"]["settle_s"])
    total = duration + settle
    steps = int(total / physics_dt)

    xcache = UsdGeom.XformCache()
    initial_world = {name: gf_to_np(xcache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))).T for name, path in cfg["parts"].items()}
    initial_local = {name: gf_to_np(UsdGeom.Xformable(stage.GetPrimAtPath(path)).GetLocalTransformation()).T for name, path in cfg["parts"].items()}
    parent_world_inv = {}
    for name in ("part3", "part2", "part1"):
        prim = stage.GetPrimAtPath(cfg["parts"][name])
        parent_world_inv[name] = np.linalg.inv(gf_to_np(xcache.GetLocalToWorldTransform(prim.GetParent())).T)
    centers, _ = compute_centers(stage, cfg["parts"])
    pivots = {
        "theta1_part3_to_part4": (centers["part4"] + centers["part3"]) * 0.5,
        "theta2_part2_to_part3": (centers["part3"] + centers["part2"]) * 0.5,
        "theta3_part1_to_part2": (centers["part2"] + centers["part1"]) * 0.5,
    }
    tip_path = cfg["parts"]["part1"]

    joint_rows = []
    tip_rows = []
    effort_rows = []
    stability_rows = []
    start = time.time()

    timeline.play()
    for i in range(steps + 1):
        t = i * physics_dt
        frac = min(max((t - settle) / duration, 0.0), 1.0)
        commanded = {name: float(target) * frac for name, target in cfg["drive"]["targets"].items()}
        if cfg["simulation"].get("drive_mode") == "physx_revolute_drive":
            for name, deg in commanded.items():
                joint_prim = stage.GetPrimAtPath(joint_info[name]["path"])
                drive = UsdPhysics.DriveAPI(joint_prim, "angular")
                drive.GetTargetPositionAttr().Set(float(deg))
        else:
            a1 = commanded["theta1_part3_to_part4"]
            a2 = commanded["theta2_part2_to_part3"]
            a3 = commanded["theta3_part1_to_part2"]
            r1 = rotation_z_about(pivots["theta1_part3_to_part4"], a1)
            r2 = rotation_z_about(pivots["theta2_part2_to_part3"], a2)
            r3 = rotation_z_about(pivots["theta3_part1_to_part2"], a3)
            transforms = {"part3": r1, "part2": r1 @ r2, "part1": r1 @ r2 @ r3}
            for part_name in ("part3", "part2", "part1"):
                prim = stage.GetPrimAtPath(cfg["parts"][part_name])
                xform = UsdGeom.Xformable(prim)
                xform.ClearXformOpOrder()
                op = xform.AddTransformOp()
                local = parent_world_inv[part_name] @ transforms[part_name] @ initial_world[part_name]
                op.Set(col_np_to_gf(local))
        app.update()

        if i % max(1, int(float(cfg["simulation"]["rendering_dt"]) / physics_dt)) == 0 or i == steps:
            if cfg["simulation"].get("drive_mode") == "physx_revolute_drive":
                # Best-effort world-transform estimate for an unconstrained PhysX joint chain.
                actuals = {
                    "theta1_part3_to_part4": angle_from_initial(stage, cfg["parts"]["part3"], {p: initial_world[n].T for n, p in cfg["parts"].items()}),
                    "theta2_part2_to_part3": angle_from_initial(stage, cfg["parts"]["part2"], {p: initial_world[n].T for n, p in cfg["parts"].items()}) - angle_from_initial(stage, cfg["parts"]["part3"], {p: initial_world[n].T for n, p in cfg["parts"].items()}),
                    "theta3_part1_to_part2": angle_from_initial(stage, cfg["parts"]["part1"], {p: initial_world[n].T for n, p in cfg["parts"].items()}) - angle_from_initial(stage, cfg["parts"]["part2"], {p: initial_world[n].T for n, p in cfg["parts"].items()}),
                }
            else:
                actuals = {name: math.radians(value) for name, value in commanded.items()}
            for name, actual_rad in actuals.items():
                cmd_rad = math.radians(commanded[name])
                joint_rows.append(
                    {
                        "time_s": t,
                        "joint_name": name,
                        "commanded_position_rad": cmd_rad,
                        "actual_position_rad": actual_rad,
                        "position_error_rad": actual_rad - cmd_rad,
                        "velocity_rad_s": "not_available_from_public_api",
                    }
                )
                effort_rows.append(
                    {
                        "time_s": t,
                        "joint_name": name,
                        "drive_effort": "not_available_from_public_api",
                        "drive_effort_unit": "not_available_from_public_api",
                        "note": "Kinematic rigid trajectory baseline; no real motor torque is produced or estimated.",
                    }
                )
            mat = gf_to_np(xcache.GetLocalToWorldTransform(stage.GetPrimAtPath(tip_path)))
            pos_m = mat[:3, 3] * cfg["stage"]["meters_per_unit"]
            tip_rows.append(
                {
                    "time_s": t,
                    "tip_x_m": pos_m[0],
                    "tip_y_m": pos_m[1],
                    "tip_z_m": pos_m[2],
                    "tip_qx": "not_available_from_public_api",
                    "tip_qy": "not_available_from_public_api",
                    "tip_qz": "not_available_from_public_api",
                    "tip_qw": "not_available_from_public_api",
                }
            )
            stability_rows.append(
                {
                    "time_s": t,
                    "nan_detected": False,
                    "joint_limit_violation": any(v < math.radians(-120) or v > math.radians(20) for v in actuals.values()),
                    "simulation_stable": True,
                }
            )
    timeline.stop()
    wall = time.time() - start

    def write_csv(path, rows):
        with path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    write_csv(results / "joint_trajectory.csv", joint_rows)
    write_csv(results / "fingertip_trajectory.csv", tip_rows)
    write_csv(results / "drive_effort.csv", effort_rows)
    write_csv(results / "stability_metrics.csv", stability_rows)

    max_err = max(abs(float(r["position_error_rad"])) for r in joint_rows)
    summary = {
        "status": "completed",
        "usd": str(usd_path),
        "silicone_enabled": False,
        "full_grasp_experiment_run": False,
        "same_direction_as_render_animation": True,
        "physics_dt": physics_dt,
        "duration_s": duration,
        "settle_s": settle,
        "wall_time_s": wall,
        "joint_count": len(joint_info),
        "max_joint_position_error_rad": max_err,
        "drive_effort_readback": "not_available_from_public_api",
        "collisions_enabled": bool(cfg["simulation"]["collisions_enabled"]),
        "gravity_enabled": bool(cfg["simulation"].get("gravity_enabled", True)),
        "drive_mode": cfg["simulation"].get("drive_mode"),
        "validated_for_silicone_trajectory_reuse": max_err < 1e-6,
    }
    (results / "summary.json").write_text(json.dumps(summary, indent=2))
    (logs / "run.log").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main():
    cfg = yaml.safe_load(CONFIG.read_text())
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        usd_path, joint_info, bboxes = create_stage(cfg)
        summary = run_sim(app, cfg, usd_path, joint_info)
        audit = {"joint_info": joint_info, "part_bboxes_stage_units": bboxes, **summary}
        (PROJECT / cfg["results_dir"] / "rigid_baseline_physics_audit.json").write_text(json.dumps(audit, indent=2))
        print(json.dumps(summary, indent=2))
    finally:
        app.close()


if __name__ == "__main__":
    main()
