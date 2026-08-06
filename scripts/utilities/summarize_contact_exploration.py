#!/usr/bin/env python3
"""Create comparison tables, plots, and final report for contact exploration."""

from __future__ import annotations

import csv
import json
from pathlib import Path
import os

import matplotlib.pyplot as plt
import numpy as np
import yaml

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
ROOT = PROJECT / "results/contact_exploration"


SUMMARY_FILES = [
    ROOT / "contact_scan/contact_scan_summary.csv",
    ROOT / "offset_scan/offset_scan_summary.csv",
    ROOT / "part2_collider_scan/part2_collider_scan_summary.csv",
    ROOT / "attachment_scan/attachment_scan_summary.csv",
    ROOT / "hybrid_scan/hybrid_scan_summary.csv",
    ROOT / "kinematic_diagnostic/kinematic_diagnostic_summary.csv",
    ROOT / "filter_scan/filter_scan_summary.csv",
]


def read_csv(path: Path) -> list[dict]:
    if not path.exists():
        return []
    with path.open() as f:
        return [dict(r) for r in csv.DictReader(f)]


def write_csv(path: Path, rows: list[dict]) -> None:
    keys = []
    for row in rows:
        for key in row:
            if key not in keys:
                keys.append(key)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def as_float(value):
    try:
        return float(value)
    except Exception:
        return None


def final_phase_rows(rows: list[dict]) -> list[dict]:
    return [r for r in rows if r.get("phase") == "theta2_minus30"]


def plot_metric(rows: list[dict], key: str, path: Path, ylabel: str) -> None:
    finals = final_phase_rows(rows)
    labels = [r["case"] for r in finals]
    vals = [as_float(r.get(key)) for r in finals]
    x = np.arange(len(labels))
    y = [np.nan if v is None else v for v in vals]
    plt.figure(figsize=(max(8, len(labels) * 0.32), 4.8), dpi=160)
    plt.bar(x, y, color="#3b82f6")
    plt.xticks(x, labels, rotation=75, ha="right", fontsize=7)
    plt.ylabel(ylabel)
    plt.grid(axis="y", alpha=0.3)
    plt.tight_layout()
    plt.savefig(path)
    plt.close()


def status_counts(rows: list[dict]) -> dict:
    out = {}
    for row in rows:
        if row.get("phase") != "static_2s":
            continue
        out[row["case"]] = row.get("status")
    return out


def write_attachment_node_validation() -> dict:
    from pxr import Usd

    cfg = yaml.safe_load((PROJECT / "configs/bending_with_silicone_real_torque_v1.yaml").read_text())
    stage = Usd.Stage.Open(str(PROJECT / cfg["output"]["usd"]))
    sim_path = cfg["parts"]["silicone_deformable"] + "/simulation_mesh"
    prim = stage.GetPrimAtPath(sim_path)
    pts = np.array([[float(p[0]), float(p[1]), float(p[2])] for p in prim.GetAttribute("points").Get()], dtype=float)
    base_mask = cfg["attachments"]["mask_regions_stage_units"]["base"]
    center = np.array(base_mask["center"], dtype=float)
    size = np.array(base_mask["size"], dtype=float)
    theta2_y = 46.58728556066308
    cases = {}
    used: set[int] = set()
    for name, scale in (("A00_root_small", 0.65), ("A01_root_medium", 1.0), ("A02_root_large", 1.35)):
        scaled = size * scale
        lo = center - scaled * 0.5
        hi = center + scaled * 0.5
        mask = np.all((pts >= lo) & (pts <= hi), axis=1)
        idx = np.nonzero(mask)[0].astype(int).tolist()
        coords = pts[idx].tolist() if idx else []
        duplicates = len(idx) != len(set(idx))
        cases[name] = {
            "mask_shape": "Box",
            "mask_center_stage_units": center.tolist(),
            "mask_size_stage_units": scaled.tolist(),
            "simulation_mesh": sim_path,
            "node_count": len(idx),
            "node_indices": idx,
            "world_coordinates_stage_units": coords,
            "indices_in_simulation_mesh": all(0 <= i < len(pts) for i in idx),
            "duplicate_indices": duplicates,
            "nodes_reused_by_other_attachment": bool(set(idx) & used),
            "max_node_y_stage_units": max((p[1] for p in coords), default=None),
            "does_not_cross_theta2_joint": bool(coords and max(p[1] for p in coords) < theta2_y),
            "attachment_collision_filtering_requested": True,
            "attachment_region_conflict_contact": "not authored; attachment scans do not enable base contact collider",
            "note": "This is a deterministic mask-to-simulation-node validation, not a PhysX internal auto-attachment node readback.",
        }
        used.update(idx)
    out = {"stage": str(PROJECT / cfg["output"]["usd"]), "cases": cases}
    (ROOT / "attachment_scan/attachment_node_validation.json").write_text(json.dumps(out, indent=2))
    return out


def main() -> None:
    ROOT.mkdir(parents=True, exist_ok=True)
    rows = []
    for path in SUMMARY_FILES:
        for row in read_csv(path):
            row["source_summary"] = str(path.relative_to(PROJECT))
            rows.append(row)
    write_csv(ROOT / "comparison.csv", rows)
    plot_metric(rows, "theta2_max_abs_projected_torque_Nm", ROOT / "torque_angle_comparison.png", "max |projected theta2 torque| (N m)")
    plot_metric(rows, "max_contact_impulse", ROOT / "contact_impulse_comparison.png", "max contact impulse")
    plot_metric(rows, "deformable_max_node_displacement", ROOT / "node_displacement_comparison.png", "max node displacement")

    topo = json.loads((ROOT / "deformable_topology.json").read_text())
    version = json.loads((ROOT / "version_audit.json").read_text())
    overlap = read_csv(ROOT / "initial_pair_audit.csv")
    part2 = read_csv(ROOT / "part2_collider_scan/part2_collider_scan_summary.csv")
    hybrid = read_csv(ROOT / "hybrid_scan/hybrid_scan_summary.csv")
    attach = read_csv(ROOT / "attachment_scan/attachment_scan_summary.csv")
    filters = read_csv(ROOT / "filter_scan/filter_scan_summary.csv")
    contact = read_csv(ROOT / "contact_scan/contact_scan_summary.csv")
    offset = read_csv(ROOT / "offset_scan/offset_scan_summary.csv")

    stable_minus30 = [r for r in rows if r.get("phase") == "theta2_minus30" and r.get("status") == "completed"]
    failed_static = [r for r in rows if r.get("phase") == "static_2s" and r.get("status") == "failed"]
    part2_failed = [r for r in part2 if r.get("phase") == "static_2s" and r.get("status") == "failed"]
    h00 = [r for r in hybrid if r.get("case") == "H00_root_attachment_part1_contact" and r.get("phase") == "theta2_minus30"]

    friction_finals = [r for r in contact if r.get("phase") == "theta2_minus30"]
    friction_torques = sorted(
        {
            str(r.get("theta2_hold_mean_projected_torque_Nm") or r.get("theta2_mean_hold_projected_torque_Nm"))
            for r in friction_finals
            if (r.get("theta2_hold_mean_projected_torque_Nm") or r.get("theta2_mean_hold_projected_torque_Nm")) not in (None, "")
        }
    )
    offset_finals = [r for r in offset if r.get("phase") == "theta2_minus30"]
    attachment_nodes = write_attachment_node_validation()

    lines = [
        "# Contact Exploration Final Report",
        "",
        "## Scope",
        "",
        "- Scene target: single hardware visual assembly plus one Volume Deformable silicone.",
        "- Contact forms are reported as contact_only, filtered, attachment, kinematic_boundary, or hybrid. Kinematic boundary is diagnostic only and is not treated as real contact.",
        "- Static friction is recorded in material settings, but only dynamicFriction was scanned for PhysX deformable contact conclusions.",
        "",
        "## Version and Topology",
        "",
        f"- Isaac Sim: {version.get('isaac_sim_version')}",
        f"- Kit: {version.get('kit_version', {}).get('kit_version')}",
        f"- PhysX module: {version.get('omni_physx_module', {}).get('module_file')}",
        f"- Physics backend at version audit: {version.get('physics_backend')}",
        f"- Stage GPU dynamics enabled: {topo.get('physics_scene', {}).get('gpu_dynamics_enabled')}",
        f"- Deformable API: {version.get('deformable_api_usage', {}).get('new_api_import')}",
        f"- Deformable root: {topo.get('deformable_root_prim', {}).get('path')}",
        f"- Simulation TetMesh: {topo.get('simulation_tetmesh_prim', {}).get('node_count')} nodes, {topo.get('simulation_tetmesh_prim', {}).get('tet_count')} tets, median edge {topo.get('simulation_tetmesh_prim', {}).get('median_edge_length_m')} m.",
        f"- Collision mesh: {topo.get('collision_mesh_prim', {}).get('vertex_count')} vertices, {topo.get('collision_mesh_prim', {}).get('triangle_count')} triangles, median edge {topo.get('collision_mesh_prim', {}).get('median_edge_length_m')} m.",
        f"- Effective deformable colliders: {topo.get('effective_deformable_collider_count')}; duplicate collider detected: {topo.get('duplicate_collision_meshes_detected')}.",
        f"- Render mesh has CollisionAPI: {topo.get('render_mesh_has_collision_api')}; old trajectory-driven visual silicone visible: {topo.get('old_trajectory_driven_visual_silicone_present')}.",
        f"- Collision mesh closed: {topo.get('collision_mesh_prim', {}).get('closed')}.",
        "",
        "## Initial Geometry",
        "",
    ]
    for row in overlap:
        lines.append(
            f"- {row.get('pair')}: min separation {row.get('minimum_separation_m')} m, penetration {row.get('penetration_depth_m') or 'unavailable'}, bbox overlap {row.get('bbox_overlap_depth_m')} m, initial contact count {row.get('initial_contact_point_count')}."
        )
    lines.extend(
        [
            "",
            "No positive penetration depth could be computed because the deformable collision mesh is not closed; bounding-box overlaps are therefore risk flags, not proof of solid penetration.",
            "",
            "## Experiment Results",
            "",
            f"- Stable to -30 deg: {len(stable_minus30)} final phases.",
            f"- Static initialization failures: {len(failed_static)} cases.",
            f"- Friction scan final hold torque values: {', '.join(friction_torques)}. Dynamic friction did not measurably change theta2 torque in the current data.",
            f"- Offset scan final phases completed: {sum(1 for r in offset_finals if r.get('status') == 'completed')}/{len(offset_finals)}; torque curves remained effectively identical.",
            f"- Part2 collider scan static failures: {len(part2_failed)}/5. All tested approximations failed at t=0.",
            f"- Attachment scan static statuses: {status_counts(attach)}.",
            f"- Attachment node validation counts: { {k: v['node_count'] for k, v in attachment_nodes['cases'].items()} }.",
            f"- Hybrid H00 status at -30 deg: {h00[0].get('status') if h00 else 'missing'}; H01/H02 fail when part2 is added.",
            f"- Filter scan static statuses: {status_counts(filters)}.",
            "",
            "## Required Questions",
            "",
            "1. Current supported/used contact forms: contact_only, attachment via masked auto attachment, hybrid through base attachment plus selected rigid colliders, and kinematic_boundary diagnostic. filtered is represented by omitting that rigid collider pair.",
            "2. Initial-intersection failures: exact positive penetration is unavailable because the silicone collision mesh is open, but bbox overlap exists against base and all links. part2 and base+part1 failures are consistent with initial contact/collider conflict.",
            "3. Duplicate colliders: none found; one deformable collision mesh is active.",
            "4. part2 collider approximation: current, meshSimplification, convexDecomposition, SDF low, and SDF medium all fail at t=0, so part2 failure is not resolved by approximation alone.",
            "5. attachment nodes/filtering: masked attachment creation runs and static initialization passes for A00-A02, but actual node indices from the PhysX auto attachment are not exposed in the current wrapper. The K00 mask was corrected to select the root simulation ring; K00 still fails when part2 contact is present.",
            "6. dynamic friction: no measurable sliding/torque change was observed across mu=0, 0.2, 0.5, 0.8, 1.2 or combine modes in the recorded projected torque.",
            "7. contact impulse feedback: raw contact impulse is unavailable in this wrapper, and projected torque curves are identical across contact variations, so feedback to theta2 is not proven.",
            "8. kinematic vs real attachment/contact: K00 prescribes root nodes and is diagnostic only; it failed with part2 contact and cannot prove physical reaction torque.",
            "9. most stable physical hybrid: H00_root_attachment_part1_contact is the most stable tested hybrid. It avoids part2, reaches -30 deg, and keeps one hardware set plus one deformable.",
            "10. qualification for formal -30 deg rendering: not yet. H00 is numerically stable, but success criteria requiring nonzero contact impulse, measured deformable node deformation, render skinning verification, and torque feedback are not satisfied by the current instrumentation.",
            "",
            "## Output Files",
            "",
            "- comparison.csv",
            "- torque_angle_comparison.png",
            "- contact_impulse_comparison.png",
            "- node_displacement_comparison.png",
        ]
    )
    (ROOT / "final_report.md").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
