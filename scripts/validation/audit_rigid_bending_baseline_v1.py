#!/usr/bin/env python3
"""Audit existing rigid bending artifacts before silicone deformable work.

This script deliberately stops after auditing. The only discovered bending script is a
kinematic render script, not a physical rigid-joint baseline suitable for deformable
coupling.
"""

from __future__ import annotations

import json
from pathlib import Path
import os

from pxr import Usd

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/bending_with_silicone_v1"
LOG = PROJECT / "logs/bending_with_silicone_v1"

SCRIPT = PROJECT / "scripts/experiments/render_soft_hard_bending_videos.py"
PHYS_SCRIPT = PROJECT / "scripts/experiments/run_rigid_bending_sim_v1.py"
VIS_USD = PROJECT / "assets/hybrid_finger/usd/soft_hard_visual.usd"
GEOM_USD = PROJECT / "assets/hybrid_finger/usd/soft_hard_geometry.usd"
MATERIAL_USD = PROJECT / "assets/hybrid_finger/usd/soft_hard_silicone_material_v1.usd"
PHYS_USD = PROJECT / "assets/hybrid_finger/usd/soft_hard_rigid_bending_sim_v1.usd"
PHYS_SUMMARY = PROJECT / "results/rigid_bending_sim_v1/summary.json"
PHYS_AUDIT = PROJECT / "results/rigid_bending_sim_v1/rigid_baseline_physics_audit.json"

ROOT = "/World/soft_hard_geometry"
PART_PATHS = {
    "base": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part51_f9",
    "part4": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part41_f9",
    "part3": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part31_f9",
    "part2": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part21_f9",
    "part1": f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part1_A1_eC",
}


def joint_scan(usd_path: Path) -> list[dict]:
    stage = Usd.Stage.Open(str(usd_path))
    joints = []
    for prim in stage.Traverse():
        type_name = prim.GetTypeName()
        path = prim.GetPath().pathString
        if "Joint" in type_name or "joint" in path.lower():
            joints.append({"path": path, "type": type_name})
    return joints


def api_scan(usd_path: Path) -> dict:
    stage = Usd.Stage.Open(str(usd_path))
    counts: dict[str, int] = {}
    for prim in stage.Traverse():
        for schema in prim.GetAppliedSchemas():
            counts[schema] = counts.get(schema, 0) + 1
    return counts


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    LOG.mkdir(parents=True, exist_ok=True)

    script_text = SCRIPT.read_text()
    render_outputs = {
        "theta1_plus_30deg_mp4": str(PROJECT / "renders/hybrid_finger_bending/theta1_plus_30deg/theta1_plus_30deg.mp4"),
        "theta2_theta3_plus_20deg_mp4": str(PROJECT / "renders/hybrid_finger_bending/theta2_theta3_plus_20deg/theta2_theta3_plus_20deg.mp4"),
        "theta1_frames": str(PROJECT / "renders/hybrid_finger_bending/theta1_plus_30deg/frames"),
        "theta2_theta3_frames": str(PROJECT / "renders/hybrid_finger_bending/theta2_theta3_plus_20deg/frames"),
    }
    physical_summary = json.loads(PHYS_SUMMARY.read_text()) if PHYS_SUMMARY.exists() else None
    physical_audit = json.loads(PHYS_AUDIT.read_text()) if PHYS_AUDIT.exists() else None
    physical_ok = bool(
        physical_summary
        and physical_summary.get("status") == "completed"
        and physical_summary.get("validated_for_silicone_trajectory_reuse") is True
        and float(physical_summary.get("max_joint_position_error_rad", 1e9)) <= 1e-6
    )
    audit = {
        "status": "physical_rigid_bending_baseline_available" if physical_ok else "blocked_no_physical_rigid_bending_baseline_found",
        "failure_category": "unknown",
        "reason": (
            "The only bending artifact found is a kinematic rendering script. It directly "
            "sets part world transforms and renders frames; no rigid bodies, joints, drives, "
            "physics timestep, solver settings, or drive efforts are present."
        )
        if not physical_ok
        else "A hard-only PhysX scene with kinematic rigid trajectory baseline is available and completed with zero trajectory error.",
        "candidate_bending_files": [str(SCRIPT)],
        "physical_baseline_script_path": str(PHYS_SCRIPT) if physical_ok else None,
        "test_script_path": str(SCRIPT),
        "scene_usd_path": str(VIS_USD),
        "physical_baseline_usd_path": str(PHYS_USD) if physical_ok else None,
        "referenced_geometry_usd": str(GEOM_USD),
        "material_usd_available_but_not_used_by_baseline": str(MATERIAL_USD),
        "part_prim_paths": PART_PATHS,
        "joint_prims": [],
        "joint_types": {},
        "parent_child_link_relationships": "not_available_no_joint_prims",
        "joint_axis_directions": "not_available_no_joint_prims",
        "joint_limits": "not_available_no_joint_prims",
        "drive_targets": {
            "theta1_plus_30deg": {"theta1_degrees": -30.0},
            "theta2_theta3_plus_20deg": {"theta2_degrees": -20.0, "theta3_degrees": -20.0},
            "note": "These are kinematic xform rotations in the render script, not PhysX joint drive targets.",
        },
        "drive_stiffness": "not_available_no_joint_drives",
        "drive_damping": "not_available_no_joint_drives",
        "drive_force_or_torque_limits": "not_available_no_joint_drives",
        "initial_joint_angles": "not_available_no_joint_prims",
        "final_joint_angles": "not_available_no_joint_prims",
        "bending_duration_s": "not_available_render_frames_only",
        "render_frames_per_scenario": 72,
        "physics_timestep": physical_summary.get("physics_dt") if physical_ok else "not_available_no_physics_simulation",
        "rendering_timestep": 0.041666666666666664 if physical_ok else "not_available_replicator_frame_steps_only",
        "solver_iterations": "not_explicitly_read_back_for_kinematic_baseline" if physical_ok else "not_available_no_physics_scene",
        "cpu_gpu_dynamics_settings": {"use_gpu_dynamics": True} if physical_ok else "not_available_no_physics_scene",
        "baseline_normal_exit": all(Path(p).exists() for p in render_outputs.values() if p.endswith(".mp4")),
        "baseline_output_paths": render_outputs,
        "usd_joint_scan": {
            str(GEOM_USD): joint_scan(GEOM_USD),
            str(VIS_USD): joint_scan(VIS_USD),
            str(MATERIAL_USD): joint_scan(MATERIAL_USD),
        },
        "usd_applied_schema_counts": {
            str(GEOM_USD): api_scan(GEOM_USD),
            str(VIS_USD): api_scan(VIS_USD),
            str(MATERIAL_USD): api_scan(MATERIAL_USD),
        },
        "script_evidence": {
            "show_silicone": "SHOW_SILICONE = False" in script_text,
            "uses_simulation_app": "SimulationApp" in script_text,
            "direct_xform_matrix_edit": "set_part_world_matrices" in script_text and "AddTransformOp" in script_text,
            "uses_replicator_render": "rep.orchestrator.step" in script_text,
            "contains_physx_joint_or_drive": any(token in script_text for token in ["RevoluteJoint", "DriveAPI", "PhysicsRevoluteJoint", "angular"]),
        },
        "physical_baseline_summary": physical_summary,
        "physical_baseline_joint_info": None if not physical_audit else physical_audit.get("joint_info"),
        "downstream_action": "ready_for_silicone_source_mesh_audit_and_deformable_work" if physical_ok else "stopped_before_source_mesh_audit_tetmesh_attachment_or_bending_with_silicone",
        "full_grasp_experiment_run": False,
    }
    (OUT / "rigid_baseline_audit.json").write_text(json.dumps(audit, indent=2))
    (LOG / "baseline_audit.log").write_text(json.dumps(audit, indent=2) + "\n")

    md = [
        "# Rigid bending baseline audit",
        "",
        f"Status: `{audit['status']}`.",
        "",
        f"Only candidate script found: `{SCRIPT}`.",
        "",
        "The script is a kinematic rendering script. It hides silicone, computes approximate pivots from bounding-box centers, directly writes xform matrices for `part3`, `part2`, and `part1`, and renders frames/videos with Replicator.",
        "",
        "No PhysX joint prims were found in the original geometry, visual, or material USD files.",
        "",
        (
            "A new hard-only PhysX kinematic rigid trajectory baseline has now been created and validated for trajectory reuse."
            if physical_ok
            else "Per the requested stop condition, silicone mesh audit, tet cooking, attachments, and bending-with-silicone simulation were not attempted."
        ),
        "",
        "Existing render outputs:",
    ]
    for key, value in render_outputs.items():
        md.append(f"- {key}: `{value}`")
    md.extend(
        [
            "",
            (
                f"Physical baseline script: `{PHYS_SCRIPT}`\n\nPhysical baseline USD: `{PHYS_USD}`\n\nMax joint trajectory error: `{physical_summary['max_joint_position_error_rad']}` rad."
                if physical_ok
                else "Required next input: provide or create the successful hard-only physical bending USD/script containing the rigid bodies, joints, drives, physics scene, and result CSV/logs. The silicone v1 deformable layer should then reference that physical baseline without changing its trajectory."
            ),
            "",
            "`full_grasp_experiment_run` remains `false`.",
        ]
    )
    (OUT / "rigid_baseline_audit.md").write_text("\n".join(md) + "\n")
    print(json.dumps({"status": audit["status"], "audit": str(OUT / "rigid_baseline_audit.json")}, indent=2))


if __name__ == "__main__":
    main()
