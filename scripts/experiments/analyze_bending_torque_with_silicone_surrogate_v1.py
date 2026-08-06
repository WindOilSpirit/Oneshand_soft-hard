#!/usr/bin/env python3
"""Estimate forced-angle bending torque with a silicone sheath surrogate.

This is deliberately not labeled as a PhysX deformable result. The project does
not yet contain a cooked silicone tetmesh or validated soft-hard attachments, so
the script augments the rigid kinematic torque estimate with a reproducible
silicone beam/inertia surrogate using the Ecoflex v1 material values.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from pxr import Usd, UsdGeom

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
CONFIG = PROJECT / "configs/bending_torque_with_silicone_surrogate_v1.yaml"


def read_csv_rows(path: Path) -> list[dict]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def group_rows(rows: list[dict]) -> dict[str, list[dict]]:
    grouped: dict[str, list[dict]] = {}
    for row in rows:
        grouped.setdefault(row["joint_name"], []).append(row)
    for name in grouped:
        grouped[name].sort(key=lambda r: float(r["time_s"]))
    return grouped


def silicone_world_points(stage: Usd.Stage, mesh_path: str, scale: float) -> np.ndarray:
    prim = stage.GetPrimAtPath(mesh_path)
    if not prim or not prim.IsA(UsdGeom.Mesh):
        raise RuntimeError(f"Missing silicone mesh prim: {mesh_path}")
    mesh = UsdGeom.Mesh(prim)
    points = np.array(mesh.GetPointsAttr().Get(), dtype=float)
    xform = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
    world = []
    for p in points:
        q = xform.Transform(tuple(float(v) for v in p))
        world.append([float(q[0]) * scale, float(q[1]) * scale, float(q[2]) * scale])
    return np.array(world, dtype=float)


def silicone_mesh_signed_volume_m3(stage: Usd.Stage, mesh_path: str, scale: float) -> float:
    prim = stage.GetPrimAtPath(mesh_path)
    mesh = UsdGeom.Mesh(prim)
    points = silicone_world_points(stage, mesh_path, scale)
    counts = list(mesh.GetFaceVertexCountsAttr().Get())
    indices = list(mesh.GetFaceVertexIndicesAttr().Get())
    cursor = 0
    volume = 0.0
    for count in counts:
        face = indices[cursor : cursor + count]
        cursor += count
        if count < 3:
            continue
        p0 = points[face[0]]
        for i in range(1, count - 1):
            p1 = points[face[i]]
            p2 = points[face[i + 1]]
            volume += float(np.dot(p0, np.cross(p1, p2)) / 6.0)
    return volume


def load_silicone_geometry(cfg: dict) -> dict:
    usd_path = PROJECT / cfg["silicone"].get("geometry_usd_for_bending_frame", cfg["silicone"]["material_usd"])
    stage = Usd.Stage.Open(str(usd_path))
    if stage is None:
        raise RuntimeError(f"Could not open USD: {usd_path}")
    scale = float(cfg["silicone"]["geometry_scale_to_meters"])
    points = silicone_world_points(stage, cfg["silicone"]["mesh_prim"], scale)
    mins = points.min(axis=0)
    maxs = points.max(axis=0)
    dims = maxs - mins
    signed_volume = silicone_mesh_signed_volume_m3(stage, cfg["silicone"]["mesh_prim"], scale)
    bbox_volume = float(np.prod(dims))
    volume = abs(signed_volume)
    volume_source = "closed_mesh_signed_volume_abs"
    if not math.isfinite(volume) or volume <= 0.0 or volume > bbox_volume:
        volume = bbox_volume
        volume_source = "bbox_volume_fallback"
    length_y = float(max(dims[1], 1e-12))
    cross_area = float(volume / length_y)
    width_x = float(max(dims[0], 1e-12))
    second_moment_z = float(cross_area * width_x**2 / 12.0)
    return {
        "bbox_min_m": mins.tolist(),
        "bbox_max_m": maxs.tolist(),
        "bbox_dims_m": dims.tolist(),
        "bbox_volume_m3": bbox_volume,
        "mesh_signed_volume_m3": signed_volume,
        "effective_volume_m3": volume,
        "volume_source": volume_source,
        "cross_section_area_m2": cross_area,
        "second_moment_area_z_m4": second_moment_z,
    }


def compute_joint_silicone_properties(cfg: dict, audit: dict, geom: dict, material: dict) -> dict:
    density = float(material["parameters"]["density"])
    E = float(material["parameters"]["youngsModulus"])
    damping = float(material["parameters"]["elasticityDamping"])
    y_min = float(geom["bbox_min_m"][1])
    y_max = float(geom["bbox_max_m"][1])
    x_width = float(geom["bbox_dims_m"][0])
    area = float(geom["cross_section_area_m2"])
    I_area_z = float(geom["second_moment_area_z_m4"])
    mass_per_length = density * area
    joints = audit["joint_info"]
    joint_names = ["theta1_part3_to_part4", "theta2_part2_to_part3", "theta3_part1_to_part2"]
    props = {}
    for i, joint_name in enumerate(joint_names):
        pivot = np.array(joints[joint_name]["pivot_world_stage_units"], dtype=float) * 0.001
        if i < len(joint_names) - 1:
            next_pivot = np.array(joints[joint_names[i + 1]]["pivot_world_stage_units"], dtype=float) * 0.001
            segment_length = max(abs(float(next_pivot[1] - pivot[1])), 1e-6)
        else:
            segment_length = max(abs(y_max - float(pivot[1])), 1e-6)
        downstream_start = max(float(pivot[1]), y_min)
        downstream_end = y_max
        downstream_length = max(downstream_end - downstream_start, 0.0)
        downstream_mass = mass_per_length * downstream_length
        line_inertia_y = mass_per_length * downstream_length**3 / 3.0
        width_inertia = downstream_mass * x_width**2 / 12.0
        silicone_inertia = line_inertia_y + width_inertia
        k_theta = E * I_area_z / segment_length
        c_theta = damping * silicone_inertia
        props[joint_name] = {
            "pivot_m": pivot.tolist(),
            "effective_segment_length_m": segment_length,
            "downstream_silicone_length_m": downstream_length,
            "downstream_silicone_mass_kg": downstream_mass,
            "silicone_effective_inertia_kg_m2": silicone_inertia,
            "silicone_rotational_stiffness_Nm_per_rad": k_theta,
            "silicone_rotational_damping_Nm_s_per_rad_surrogate": c_theta,
        }
    return props


def build_rows(rigid_rows: list[dict], joint_props: dict, cfg: dict) -> list[dict]:
    rows = []
    source = cfg["surrogate_model"]["torque_source"]
    for row in rigid_rows:
        joint = row["joint_name"]
        props = joint_props[joint]
        theta = float(row["angle_rad"])
        velocity = float(row["velocity_rad_s"])
        acceleration = float(row["acceleration_rad_s2"])
        rigid_tau = float(row["estimated_torque_Nm"])
        silicone_inertial = props["silicone_effective_inertia_kg_m2"] * acceleration
        silicone_elastic = props["silicone_rotational_stiffness_Nm_per_rad"] * theta
        silicone_damping = props["silicone_rotational_damping_Nm_s_per_rad_surrogate"] * velocity
        total = rigid_tau + silicone_inertial + silicone_elastic + silicone_damping
        rows.append(
            {
                "time_s": row["time_s"],
                "joint_name": joint,
                "angle_rad": row["angle_rad"],
                "angle_deg": row["angle_deg"],
                "velocity_rad_s": row["velocity_rad_s"],
                "acceleration_rad_s2": row["acceleration_rad_s2"],
                "rigid_estimated_torque_Nm": f"{rigid_tau:.12g}",
                "silicone_inertial_torque_Nm": f"{silicone_inertial:.12g}",
                "silicone_elastic_torque_Nm": f"{silicone_elastic:.12g}",
                "silicone_damping_torque_Nm": f"{silicone_damping:.12g}",
                "estimated_torque_Nm": f"{total:.12g}",
                "silicone_rotational_stiffness_Nm_per_rad": f"{props['silicone_rotational_stiffness_Nm_per_rad']:.12g}",
                "silicone_effective_inertia_kg_m2": f"{props['silicone_effective_inertia_kg_m2']:.12g}",
                "torque_source": source,
                "notes": "silicone_beam_surrogate_not_physx_deformable_readback",
            }
        )
    return rows


def assert_finite(rows: list[dict]) -> None:
    numeric = [
        "time_s",
        "angle_rad",
        "velocity_rad_s",
        "acceleration_rad_s2",
        "rigid_estimated_torque_Nm",
        "silicone_inertial_torque_Nm",
        "silicone_elastic_torque_Nm",
        "silicone_damping_torque_Nm",
        "estimated_torque_Nm",
    ]
    for row in rows:
        for key in numeric:
            if not math.isfinite(float(row[key])):
                raise RuntimeError(f"NaN/Inf in {key}: {row}")


def plot(rows: list[dict], out_dir: Path) -> None:
    grouped = group_rows(rows)
    plt.figure(figsize=(8, 5), dpi=160)
    for joint, group in grouped.items():
        plt.plot(
            [float(r["angle_deg"]) for r in group],
            [float(r["estimated_torque_Nm"]) for r in group],
            marker=".",
            linewidth=1.4,
            label=joint,
        )
    plt.xlabel("Joint angle (deg)")
    plt.ylabel("Estimated torque with silicone surrogate (N m)")
    plt.title("Forced bending torque vs angle with Ecoflex v1 surrogate")
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(out_dir / "torque_vs_angle.png")
    plt.close()

    plt.figure(figsize=(8, 5), dpi=160)
    for joint, group in grouped.items():
        plt.plot(
            [float(r["time_s"]) for r in group],
            [float(r["estimated_torque_Nm"]) for r in group],
            marker=".",
            linewidth=1.4,
            label=joint,
        )
    plt.xlabel("Time (s)")
    plt.ylabel("Estimated torque with silicone surrogate (N m)")
    plt.title("Forced bending torque over time with Ecoflex v1 surrogate")
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(out_dir / "torque_vs_time.png")
    plt.close()

    for joint, group in grouped.items():
        plt.figure(figsize=(7, 4.5), dpi=160)
        angle = [float(r["angle_deg"]) for r in group]
        total = [float(r["estimated_torque_Nm"]) for r in group]
        elastic = [float(r["silicone_elastic_torque_Nm"]) for r in group]
        rigid = [float(r["rigid_estimated_torque_Nm"]) for r in group]
        plt.plot(angle, total, label="total", linewidth=1.7)
        plt.plot(angle, elastic, label="silicone elastic", linewidth=1.2)
        plt.plot(angle, rigid, label="rigid inertial", linewidth=1.2)
        plt.xlabel("Joint angle (deg)")
        plt.ylabel("Torque (N m)")
        plt.title(joint)
        plt.grid(True, alpha=0.3)
        plt.legend(fontsize=8)
        plt.tight_layout()
        plt.savefig(out_dir / f"{joint}_torque_vs_angle.png")
        plt.close()


def summarize(rows: list[dict], material: dict, geom: dict, joint_props: dict, rigid_summary: dict) -> dict:
    grouped = group_rows(rows)
    joint_summary = {}
    for joint, group in grouped.items():
        total = np.array([float(r["estimated_torque_Nm"]) for r in group], dtype=float)
        elastic = np.array([float(r["silicone_elastic_torque_Nm"]) for r in group], dtype=float)
        rigid = np.array([float(r["rigid_estimated_torque_Nm"]) for r in group], dtype=float)
        angle = np.array([float(r["angle_rad"]) for r in group], dtype=float)
        joint_summary[joint] = {
            "min_angle_rad": float(np.min(angle)),
            "max_angle_rad": float(np.max(angle)),
            "max_abs_total_estimated_torque_Nm": float(np.max(np.abs(total))),
            "max_abs_silicone_elastic_torque_Nm": float(np.max(np.abs(elastic))),
            "max_abs_rigid_estimated_torque_Nm": float(np.max(np.abs(rigid))),
            **joint_props[joint],
        }
    return {
        "status": "completed_surrogate_estimate",
        "experiment": "bending_torque_with_silicone_surrogate_v1",
        "same_forced_angle_trajectory_as_rigid_torque_v1": True,
        "torque_source": "estimated_rigid_inertia_plus_silicone_beam_surrogate_not_measured_drive_torque",
        "measured_physx_drive_torque_available": False,
        "physx_volume_deformable_run": False,
        "blocking_reason_for_true_deformable_torque": "no cooked silicone tetmesh or validated soft-hard attachment scene exists yet",
        "full_grasp_experiment_run": False,
        "material_parameters": material["parameters"],
        "estimated_initial_values": material["estimated_initial_values"],
        "silicone_geometry": geom,
        "rigid_reference": rigid_summary,
        "joint_summary": joint_summary,
    }


def write_report(out_dir: Path, summary: dict) -> None:
    lines = [
        "# Bending Torque With Silicone Surrogate v1",
        "",
        "This run uses the same forced-angle trajectory as the rigid torque estimate.",
        "It adds Ecoflex 00-10 v1 material values through a simple beam/inertia surrogate.",
        "",
        f"- PhysX Volume Deformable run: `{summary['physx_volume_deformable_run']}`",
        f"- Measured PhysX drive torque available: `{summary['measured_physx_drive_torque_available']}`",
        f"- Full grasp experiment run: `{summary['full_grasp_experiment_run']}`",
        f"- Torque source: `{summary['torque_source']}`",
        "",
        "## Material",
        "",
    ]
    for k, v in summary["material_parameters"].items():
        tag = "estimated_initial_value" if k in summary["estimated_initial_values"] else "lab_approximate_material_table"
        lines.append(f"- {k}: {v} ({tag})")
    lines += [
        "",
        "## Joint Results",
        "",
        "| joint | k_theta N m/rad | silicone inertia kg m^2 | max total N m | max elastic N m | max rigid N m |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for joint, row in summary["joint_summary"].items():
        lines.append(
            "| {joint} | {k:.6g} | {I:.6g} | {tt:.6g} | {te:.6g} | {tr:.6g} |".format(
                joint=joint,
                k=row["silicone_rotational_stiffness_Nm_per_rad"],
                I=row["silicone_effective_inertia_kg_m2"],
                tt=row["max_abs_total_estimated_torque_Nm"],
                te=row["max_abs_silicone_elastic_torque_Nm"],
                tr=row["max_abs_rigid_estimated_torque_Nm"],
            )
        )
    lines += [
        "",
        "## Limitations",
        "",
        "This is not a substitute for the future silicone Volume Deformable test.",
        "It does not model local attachment stress, tet inversion, contact, self-contact, or nonlinear silicone deformation.",
        "Friction is not used because this experiment has no external contact.",
    ]
    (out_dir / "torque_report.md").write_text("\n".join(lines) + "\n")


def main() -> None:
    cfg = yaml.safe_load(CONFIG.read_text())
    out_dir = PROJECT / cfg["output"]["results_dir"]
    out_dir.mkdir(parents=True, exist_ok=True)
    rigid_rows = read_csv_rows(PROJECT / cfg["baseline"]["rigid_torque_csv"])
    rigid_summary = json.loads((PROJECT / cfg["baseline"]["rigid_torque_summary"]).read_text())
    audit = json.loads((PROJECT / cfg["baseline"]["physics_audit_json"]).read_text())
    material = json.loads((PROJECT / cfg["silicone"]["material_readback_json"]).read_text())
    geom = load_silicone_geometry(cfg)
    joint_props = compute_joint_silicone_properties(cfg, audit, geom, material)
    rows = build_rows(rigid_rows, joint_props, cfg)
    assert_finite(rows)
    write_csv(out_dir / "joint_torque_estimate.csv", rows)
    (out_dir / "silicone_surrogate_properties.json").write_text(
        json.dumps({"geometry": geom, "joint_properties": joint_props, "model": cfg["surrogate_model"]}, indent=2)
    )
    plot(rows, out_dir)
    summary = summarize(rows, material, geom, joint_props, rigid_summary)
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    write_report(out_dir, summary)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
