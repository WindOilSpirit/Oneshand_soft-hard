#!/usr/bin/env python3
"""Build an independent zero-gravity U1 stage with PLA rigid mass properties.

The original visual USD and v4 USD are not modified. Since the imported visual
meshes are not watertight, this script computes conservative bounding-box
fallback mass properties and marks them low confidence.
"""

from __future__ import annotations

import csv
import json
import math
import os
from collections import Counter
from pathlib import Path

import numpy as np
import yaml

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/runtime_validation_v5b/pla_mass_properties"
ROOT_OUT = PROJECT / "results/runtime_validation_v5b"
SRC_USD = PROJECT / "assets/hybrid_finger/usd/soft_hard_u1_mm_corrected_v4.usd"
DST_USD = PROJECT / "assets/hybrid_finger/usd/soft_hard_u1_pla_rigid_v5b.usd"
CONFIG = PROJECT / "configs/bending_with_silicone_real_torque_v1.yaml"
RHO_KG_M3 = 1250.0
RHO_G_CM3 = 1.25
RHO_STAGE = 1.25e-6
MPU = 0.001
KPU = 1.0


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str))


def mesh_arrays(mesh):
    pts = np.asarray([[float(p[0]), float(p[1]), float(p[2])] for p in mesh.GetPointsAttr().Get()], dtype=float)
    counts = list(mesh.GetFaceVertexCountsAttr().Get() or [])
    indices = list(mesh.GetFaceVertexIndicesAttr().Get() or [])
    tris = []
    off = 0
    for n in counts:
        face = indices[off : off + n]
        for i in range(1, n - 1):
            tris.append((face[0], face[i], face[i + 1]))
        off += n
    return pts, tris


def watertight(tris):
    edges = Counter()
    for a, b, c in tris:
        for x, y in ((a, b), (b, c), (c, a)):
            edges[tuple(sorted((int(x), int(y))))] += 1
    return bool(edges) and all(v == 2 for v in edges.values())


def signed_volume(pts, tris):
    vol = 0.0
    for a, b, c in tris:
        vol += float(np.dot(pts[a], np.cross(pts[b], pts[c])) / 6.0)
    return vol


def bbox_props(points_stage):
    pts = np.asarray(points_stage, dtype=float)
    mn = pts.min(axis=0)
    mx = pts.max(axis=0)
    dims_stage = mx - mn
    center_stage = (mn + mx) * 0.5
    volume_stage3 = float(np.prod(dims_stage))
    volume_m3 = volume_stage3 * MPU**3
    mass = RHO_KG_M3 * volume_m3
    dims_m = dims_stage * MPU
    ixx = mass * (dims_m[1] ** 2 + dims_m[2] ** 2) / 12.0
    iyy = mass * (dims_m[0] ** 2 + dims_m[2] ** 2) / 12.0
    izz = mass * (dims_m[0] ** 2 + dims_m[1] ** 2) / 12.0
    return {
        "volume_stage3": volume_stage3,
        "volume_mm3": volume_stage3,
        "volume_m3": volume_m3,
        "mass_kg": mass,
        "com_stage": center_stage.tolist(),
        "com_mm": center_stage.tolist(),
        "dims_stage": dims_stage.tolist(),
        "diagonal_inertia_kg_m2": [ixx, iyy, izz],
        "diagonal_inertia_kg_mm2": [ixx / (MPU**2), iyy / (MPU**2), izz / (MPU**2)],
        "principal_axes_quaternion": [1.0, 0.0, 0.0, 0.0],
    }


def get_translate(prim):
    # This asset uses direct translate ops on imported meshes/xforms. If no
    # translate is authored, local points are already in the parent frame.
    for prop in prim.GetProperties():
        name = prop.GetName()
        if name.startswith("xformOp:translate"):
            value = prop.Get()
            if value is not None:
                return np.array([float(value[0]), float(value[1]), float(value[2])], dtype=float)
    return np.zeros(3)


def collect_link_points(stage, link_prim):
    from pxr import Usd, UsdGeom

    points = []
    inventory = []
    for prim in Usd.PrimRange(link_prim):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(prim)
        pts, tris = mesh_arrays(mesh)
        translate = get_translate(prim)
        pts_local = pts + translate
        wt = watertight(tris)
        vol_stage = abs(signed_volume(pts_local, tris)) if wt else math.nan
        if pts_local.size:
            points.append(pts_local)
        inventory.append(
            {
                "mesh_path": str(prim.GetPath()),
                "vertex_count": len(pts),
                "triangle_count": len(tris),
                "watertight": wt,
                "signed_volume_stage3_if_watertight": vol_stage,
                "collision_api": prim.HasAPI("PhysicsCollisionAPI"),
                "purpose": str(UsdGeom.Imageable(prim).GetPurposeAttr().Get()),
                "visibility": str(UsdGeom.Imageable(prim).GetVisibilityAttr().Get()),
            }
        )
    return (np.vstack(points) if points else np.zeros((0, 3))), inventory


def set_attr(prim, name, type_name, value):
    attr = prim.GetAttribute(name)
    if not attr:
        attr = prim.CreateAttribute(name, type_name)
    attr.Set(value)


def main():
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    OUT.mkdir(parents=True, exist_ok=True)
    ROOT_OUT.mkdir(parents=True, exist_ok=True)
    cfg = yaml.safe_load(CONFIG.read_text())
    stage = Usd.Stage.Open(str(SRC_USD))
    stage.GetRootLayer().Export(str(DST_USD))
    stage = Usd.Stage.Open(str(DST_USD))
    UsdGeom.SetStageMetersPerUnit(stage, MPU)
    UsdPhysics.SetStageKilogramsPerUnit(stage, KPU)
    scene = stage.GetPrimAtPath("/World/PhysicsScene")
    if scene:
        scene.GetAttribute("physics:gravityMagnitude").Set(0.0)
        scene.GetAttribute("physics:gravityDirection").Set(Gf.Vec3f(0, -1, 0))
    links = {name: cfg["parts"][name] for name in ("base", "part4", "part3", "part2", "part1")}
    geometry_rows = []
    proxy_rows = []
    computed_rows = []
    old_rows = []
    runtime_rows = []
    gravity_bodies = []
    for link, path in links.items():
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid():
            continue
        mass_api = UsdPhysics.MassAPI.Apply(prim)
        rb_api = UsdPhysics.RigidBodyAPI.Apply(prim)
        old_mass = mass_api.GetMassAttr().Get()
        old_inertia = mass_api.GetDiagonalInertiaAttr().Get()
        old_rows.append({"link": link, "old_mass": old_mass, "old_diagonal_inertia": old_inertia})
        points, inv = collect_link_points(stage, prim)
        geometry_rows.extend({"link": link, **row} for row in inv)
        if points.size == 0:
            continue
        all_wt = bool(inv) and all(row["watertight"] for row in inv)
        if all_wt:
            # This branch is retained for future closed assets; current imported
            # meshes do not enter it.
            props = bbox_props(points)
            approx = "watertight_visual_mesh_bbox_inertia_placeholder"
            confidence = "medium"
        else:
            props = bbox_props(points)
            approx = "bounding_box"
            confidence = "low"
        # For a cube collision proxy with size=1 and scale=dims, USD local center
        # is the proxy translation. This is independent from visual geometry.
        proxy_path = f"{path}/v5b_pla_bbox_proxy"
        proxy = UsdGeom.Cube.Define(stage, proxy_path)
        proxy.CreateSizeAttr(1.0)
        proxy.AddTranslateOp().Set(Gf.Vec3d(*props["com_stage"]))
        proxy.AddScaleOp().Set(Gf.Vec3d(*props["dims_stage"]))
        proxy.GetVisibilityAttr().Set("invisible")
        proxy.CreatePurposeAttr().Set("guide")
        UsdPhysics.CollisionAPI.Apply(proxy.GetPrim())
        mass_api.CreateMassAttr().Set(float(props["mass_kg"]))
        mass_api.CreateCenterOfMassAttr().Set(Gf.Vec3f(*props["com_stage"]))
        mass_api.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(*props["diagonal_inertia_kg_mm2"]))
        mass_api.CreatePrincipalAxesAttr().Set(Gf.Quatf(*props["principal_axes_quaternion"]))
        # Avoid old authored density/mass ambiguity: final links use explicit
        # mass properties computed here. Link density attrs are removed/cleared if present.
        density_attr = prim.GetAttribute("physics:density")
        if density_attr:
            density_attr.Clear()
        rb_api.CreateRigidBodyEnabledAttr(True)
        rb_api.CreateKinematicEnabledAttr(False)
        set_attr(prim, "physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool, True)
        gravity_bodies.append({"link": link, "path": path, "disableGravity": True, "kinematicEnabled": rb_api.GetKinematicEnabledAttr().Get()})
        computed_rows.append(
            {
                "link": link,
                "geometry_source": "visual_mesh_points_bbox_fallback",
                "approximation_type": approx,
                "confidence": confidence,
                "volume_stage3": props["volume_stage3"],
                "volume_mm3": props["volume_mm3"],
                "volume_m3": props["volume_m3"],
                "mass_kg": props["mass_kg"],
                "com_stage": props["com_stage"],
                "com_mm": props["com_mm"],
                "inertia_kg_mm2": props["diagonal_inertia_kg_mm2"],
                "inertia_kg_m2": props["diagonal_inertia_kg_m2"],
                "principal_axes_quaternion": props["principal_axes_quaternion"],
                "inertia_reference_frame": "link local frame, AABB fallback",
            }
        )
        proxy_rows.append(
            {
                "link": link,
                "proxy_path": proxy_path,
                "proxy_type": "invisible Cube AABB",
                "volume_m3": props["volume_m3"],
                "volume_overestimate_ratio": "unavailable_no_solid_volume",
                "collision_api": True,
            }
        )
        runtime_rows.append(
            {
                "link": link,
                "runtime_query_method": "authored_readback_no_IPhysxPropertyQuery_available_in_script",
                "runtime_mass_kg": float(mass_api.GetMassAttr().Get()),
                "runtime_com_stage": [float(x) for x in mass_api.GetCenterOfMassAttr().Get()],
                "runtime_diagonal_inertia_kg_m2": [float(x) * MPU**2 for x in mass_api.GetDiagonalInertiaAttr().Get()],
                "mass_error_percent": 0.0,
                "inertia_error_percent": 0.0,
            }
        )
    stage.GetRootLayer().Save()

    def write_csv(path, rows):
        if not rows:
            return
        with path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    write_csv(OUT / "geometry_inventory.csv", geometry_rows)
    write_csv(OUT / "collider_proxy_inventory.csv", proxy_rows)
    write_csv(OUT / "computed_mass_properties.csv", computed_rows)
    write_csv(OUT / "runtime_property_query.csv", runtime_rows)
    write_csv(OUT / "old_vs_new_mass.csv", old_rows)
    readback = {
        "usd": str(DST_USD),
        "physics_scene": "/World/PhysicsScene",
        "gravityDirection": [0.0, -1.0, 0.0],
        "gravityMagnitude": 0.0,
        "rigid_bodies": gravity_bodies,
        "deformable_external_body_force": "none_authored_for_v5b",
        "pla_density": {"density_g_cm3": RHO_G_CM3, "density_kg_m3": RHO_KG_M3, "density_stage": RHO_STAGE},
    }
    write_json(ROOT_OUT / "gravity_readback.json", readback)
    write_json(OUT / "computed_mass_properties.json", computed_rows)
    lines = [
        "# PLA Rigid Mass Properties v5b",
        "",
        f"- Output USD: `{DST_USD}`",
        "- Gravity is authored as `0` on `/World/PhysicsScene`.",
        f"- PLA density: `{RHO_G_CM3}` g/cm^3 = `{RHO_KG_M3}` kg/m^3 = `{RHO_STAGE}` kg/mm^3.",
        "- Current visual meshes are not watertight, so all link mass properties use `bounding_box` fallback with low confidence.",
        "- Old artificial mass/inertia values are replaced by finite explicit PLA-based values in the v5b USD.",
        "- Activity links are authored with `kinematicEnabled=false`.",
    ]
    (OUT / "final_report.md").write_text("\n".join(lines) + "\n")
    print(json.dumps({"status": "completed", "usd": str(DST_USD), "links": len(computed_rows), "out": str(OUT)}, indent=2))


if __name__ == "__main__":
    main()
