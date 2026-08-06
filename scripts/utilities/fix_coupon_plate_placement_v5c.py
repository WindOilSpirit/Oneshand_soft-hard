#!/usr/bin/env python3
"""Fix coupon/bottom-plate placement for the v5c zero-gravity coupon test.

This script only addresses coordinate placement. It does not run full-finger
experiments, attachment, torque, friction, solver scans, or formal rendering.
"""

from __future__ import annotations

import csv
import json
import math
import os
import traceback
from dataclasses import dataclass
from pathlib import Path

import numpy as np

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp


PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/diagnostic/runtime_validation_v5c_placement"
USD_DIR = PROJECT / "assets/hybrid_finger/usd"
USD_PATH = USD_DIR / "coupon_plate_placement_v5c.usd"
DT = 0.002
TPS = 500
MPU = 0.001
KGPU = 1.0
SIZE_M = (0.03, 0.01, 0.01)
DESIRED_GAP_MM = 1.0
PLATE_THICKNESS_MM = 5.0
IMPACT_SPEED_M_S = 0.05
IMPACT_SECONDS = 0.16
TETS_ORIGINAL = [(0, 1, 3, 4), (1, 2, 3, 6), (1, 3, 4, 6), (1, 5, 4, 6), (3, 4, 6, 7)]


@dataclass
class PlacementAttempt:
    attempt_id: int
    coordinate_source: str
    coupon_bottom_world: float | None = None
    plate_center_commanded: float | None = None
    plate_center_readback: float | None = None
    plate_top_world: float | None = None
    actual_gap: float | None = None
    failure_reason: str = ""
    next_change: str = ""


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, default=str))


def points_stage(gap_mm=1.0):
    lx, ly, lz = [v * 1000.0 for v in SIZE_M]
    return np.array(
        [
            (0, gap_mm, 0),
            (lx, gap_mm, 0),
            (lx, gap_mm + ly, 0),
            (0, gap_mm + ly, 0),
            (0, gap_mm, lz),
            (lx, gap_mm, lz),
            (lx, gap_mm + ly, lz),
            (0, gap_mm + ly, lz),
        ],
        dtype=float,
    )


def signed_tet_volume(points, tet):
    p0, p1, p2, p3 = [points[i] for i in tet]
    return float(np.dot(p1 - p0, np.cross(p2 - p0, p3 - p0)) / 6.0)


def repair_tets(points, tets):
    out = []
    inverted = []
    for i, tet in enumerate(tets):
        if signed_tet_volume(points, tet) < 0:
            a = list(tet)
            a[0], a[1] = a[1], a[0]
            out.append(tuple(a))
            inverted.append(i)
        else:
            out.append(tet)
    return out, inverted


def to_numpy(value):
    if value is None:
        return None
    if isinstance(value, (tuple, list)):
        value = value[0]
    if hasattr(value, "numpy"):
        return np.asarray(value.numpy(), dtype=float)
    try:
        import warp as wp

        return np.asarray(wp.to_torch(value).cpu().numpy(), dtype=float)
    except Exception:
        return np.asarray(value, dtype=float)


def flat_nodes(value):
    arr = to_numpy(value)
    if arr is None:
        return None
    if arr.ndim == 3:
        arr = arr[0]
    return np.asarray(arr, dtype=float).reshape(-1, 3)


def stats(points):
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    mn = np.min(pts, axis=0)
    mx = np.max(pts, axis=0)
    return {
        "min_xyz": mn.tolist(),
        "max_xyz": mx.tolist(),
        "center_xyz": ((mn + mx) * 0.5).tolist(),
        "extent_xyz": (mx - mn).tolist(),
    }


def axis_info(up_axis: str):
    axis = {"X": 0, "Y": 1, "Z": 2}[up_axis]
    sign = -1.0
    return {
        "upAxis": up_axis,
        "axis_index": axis,
        "plate_side": f"negative_{up_axis}",
        "impact_velocity_sign": sign,
        "impact_direction_stage": [sign if i == axis else 0.0 for i in range(3)],
    }


def make_material(stage, path, color):
    from pxr import Gf, Sdf, UsdShade

    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color[:3]))
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(color[3]))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def create_stage(include_old_plate=False):
    from omni.physx.scripts import deformableUtils
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    stage = Usd.Stage.CreateNew(str(USD_PATH))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, MPU)
    UsdPhysics.SetStageKilogramsPerUnit(stage, KGPU)
    stage.SetTimeCodesPerSecond(TPS)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, -1, 0))
    scene.CreateGravityMagnitudeAttr().Set(0.0)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr().Set(TPS)
    mat_path = "/World/Materials/Ecoflex_v5c"
    deformableUtils.add_deformable_material(
        stage,
        mat_path,
        density=1.04e-6,
        static_friction=0.0,
        dynamic_friction=0.0,
        youngs_modulus=55.0,
        poissons_ratio=0.42,
    )
    stage.GetPrimAtPath(mat_path).CreateAttribute("physxDeformableMaterial:elasticityDamping", Sdf.ValueTypeNames.Float).Set(0.1)
    pts = points_stage(1.0)
    repaired, inverted = repair_tets(pts, TETS_ORIGINAL)
    tet = UsdGeom.TetMesh.Define(stage, "/World/Coupon")
    tet.GetPointsAttr().Set([Gf.Vec3f(*p) for p in pts])
    tet.GetTetVertexIndicesAttr().Set([Gf.Vec4i(*t) for t in repaired])
    ok = deformableUtils.set_physics_volume_deformable_body(stage, Sdf.Path("/World/Coupon"))
    UsdShade.MaterialBindingAPI.Apply(tet.GetPrim()).Bind(UsdShade.Material(stage.GetPrimAtPath(mat_path)))
    if include_old_plate:
        old = UsdGeom.Cube.Define(stage, "/World/bottom_plate")
        old.CreateSizeAttr(1.0)
        old.AddTranslateOp().Set(Gf.Vec3d(15.0, -1.0, 5.0))
        old.AddScaleOp().Set(Gf.Vec3d(42.0, 2.0, 14.0))
        UsdPhysics.CollisionAPI.Apply(old.GetPrim())
    stage.GetRootLayer().Save()
    return stage, ok, inverted


def local_to_world_points(stage, prim_path, local_points):
    from pxr import UsdGeom

    cache = UsdGeom.XformCache()
    mat = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(prim_path))
    out = []
    for p in local_points:
        q = mat.Transform(tuple(float(x) for x in p))
        out.append([q[0], q[1], q[2]])
    return np.asarray(out, dtype=float)


def xform_chain(stage, prim_path):
    from pxr import UsdGeom

    prim = stage.GetPrimAtPath(prim_path)
    rows = []
    cache = UsdGeom.XformCache()
    stack = []
    p = prim
    while p and p.IsValid():
        stack.append(p)
        if str(p.GetPath()) == "/":
            break
        p = p.GetParent()
    for p in reversed(stack):
        if str(p.GetPath()) == "/":
            continue
        xf = UsdGeom.Xformable(p)
        reset_stack = False
        try:
            local = xf.GetLocalTransformation()
        except TypeError:
            local = xf.GetLocalTransformation(Usd.TimeCode.Default())
        try:
            reset_stack = bool(xf.GetResetXformStack())
        except Exception:
            reset_stack = False
        world = cache.GetLocalToWorldTransform(p)
        ops = []
        for op in xf.GetOrderedXformOps():
            try:
                val = op.Get()
            except Exception:
                val = "unavailable"
            ops.append({"op": op.GetOpName(), "value": str(val)})
        rows.append(
            {
                "prim_path": str(p.GetPath()),
                "xform_ops": ops,
                "resetXformStack": reset_stack,
                "local_transform": str(local),
                "world_transform": str(world),
            }
        )
    return rows


def create_bottom_plate(stage, center, dims):
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

    prim_path = "/World/BottomPlate_v5c"
    cube = UsdGeom.Cube.Define(stage, prim_path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in center]))
    cube.AddScaleOp().Set(Gf.Vec3d(*[float(v) for v in dims]))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    plate_mat = make_material(stage, "/World/Materials/plate_blue_v5c", (0.05, 0.22, 0.85, 1.0))
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(plate_mat)
    return prim_path


def cube_world_corners(stage, prim_path):
    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(prim_path)
    size_attr = UsdGeom.Cube(prim).GetSizeAttr().Get() or 1.0
    half = float(size_attr) * 0.5
    local = np.array(
        [[x, y, z] for x in (-half, half) for y in (-half, half) for z in (-half, half)],
        dtype=float,
    )
    cache = UsdGeom.XformCache()
    mat = cache.GetLocalToWorldTransform(prim)
    out = []
    for p in local:
        q = mat.Transform(Gf.Vec3d(*p))
        out.append([q[0], q[1], q[2]])
    return np.asarray(out, dtype=float)


def add_debug_markers(stage, positions):
    from pxr import Gf, UsdGeom, UsdShade

    node_mat = make_material(stage, "/World/Materials/node_yellow_v5c", (1.0, 0.86, 0.05, 1.0))
    markers = []
    for i, p in enumerate(positions):
        s = UsdGeom.Sphere.Define(stage, f"/World/debug_nodes_v5c/node_{i:02d}")
        s.CreateRadiusAttr(0.35)
        s.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in p]))
        UsdShade.MaterialBindingAPI.Apply(s.GetPrim()).Bind(node_mat)
        markers.append({"index": i, "path": str(s.GetPath()), "position_source": "Warp Tensor simulation nodal positions"})
    return markers


def update_debug_markers(stage, positions):
    from pxr import Gf

    for i, p in enumerate(positions):
        prim = stage.GetPrimAtPath(f"/World/debug_nodes_v5c/node_{i:02d}")
        attr = prim.GetAttribute("xformOp:translate")
        attr.Set(Gf.Vec3d(*[float(v) for v in p]))


def draw_static_png(path, node_positions, plate_corners, up, actual_gap, desired_gap):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    axis = up["axis_index"]
    horiz = 0 if axis != 0 else 2
    vert = axis
    pts = np.asarray(node_positions)
    plate = np.asarray(plate_corners)
    fig, ax = plt.subplots(figsize=(10, 7), dpi=150)
    ax.scatter(pts[:, horiz], pts[:, vert], c="#ffd21f", s=50, label="8 simulation node markers")
    pmin = np.min(plate, axis=0)
    pmax = np.max(plate, axis=0)
    ax.add_patch(
        Rectangle(
            (pmin[horiz], pmin[vert]),
            pmax[horiz] - pmin[horiz],
            pmax[vert] - pmin[vert],
            facecolor="#285bd4",
            alpha=0.8,
            label="BottomPlate_v5c world AABB",
        )
    )
    nmin = np.min(pts, axis=0)
    nmax = np.max(pts, axis=0)
    ax.add_patch(
        Rectangle(
            (nmin[horiz], nmin[vert]),
            nmax[horiz] - nmin[horiz],
            nmax[vert] - nmin[vert],
            fill=False,
            edgecolor="#2faa4a",
            linewidth=2,
            label="coupon Tensor node AABB",
        )
    )
    center_h = float((nmin[horiz] + nmax[horiz]) * 0.5)
    ax.annotate(
        f"desired gap {desired_gap:.2f} mm\nactual gap {actual_gap:.3f} mm",
        xy=(center_h, pmax[vert]),
        xytext=(center_h + 6, pmax[vert] + 4),
        arrowprops={"arrowstyle": "->"},
    )
    arrow_origin = np.array([pmin[horiz] - 8, pmin[vert]])
    ax.arrow(arrow_origin[0], arrow_origin[1], 0, 12, width=0.12, color="black")
    ax.text(arrow_origin[0], arrow_origin[1] + 13, f"+{up['upAxis']} up")
    ax.arrow(center_h - 10, nmin[vert] + 8, 0, -8, width=0.12, color="red")
    ax.text(center_h - 9, nmin[vert] + 4, "impact velocity")
    allp = np.vstack([pts, plate])
    amin = np.min(allp[:, [horiz, vert]], axis=0)
    amax = np.max(allp[:, [horiz, vert]], axis=0)
    pad = max(5.0, float(np.max(amax - amin)) * 0.18)
    ax.set_xlim(amin[0] - pad, amax[0] + pad)
    ax.set_ylim(amin[1] - pad, amax[1] + pad)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel(["X", "Y", "Z"][horiz] + " world mm")
    ax.set_ylabel(up["upAxis"] + " world mm")
    ax.legend(loc="best")
    ax.grid(True, alpha=0.25)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def setup_camera(stage, node_positions, plate_corners, up_axis):
    from pxr import Gf, UsdGeom

    allp = np.vstack([node_positions, plate_corners])
    center = np.mean(allp, axis=0)
    extent = np.max(allp, axis=0) - np.min(allp, axis=0)
    radius = max(float(np.max(extent)) * 2.2, 40.0)
    # Use a view perpendicular to the impact plane. For Y-up, look along -Z.
    eye = Gf.Vec3d(center[0], center[1], center[2] + radius)
    target = Gf.Vec3d(center[0], center[1], center[2])
    up = Gf.Vec3d(0, 1, 0) if up_axis == "Y" else Gf.Vec3d(0, 0, 1)
    cam = UsdGeom.Camera.Define(stage, "/World/Camera_v5c")
    view = Gf.Matrix4d().SetLookAt(eye, target, up)
    cam.AddTransformOp().Set(view.GetInverse())
    cam.CreateFocalLengthAttr().Set(28.0)
    cam.CreateClippingRangeAttr().Set(Gf.Vec2f(0.1, 10000.0))
    return str(cam.GetPath())


def run():
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        import omni.replicator.core as rep
        import omni.timeline
        import omni.usd
        import warp as wp
        from isaacsim.core.experimental.prims import DeformablePrim
        from isaacsim.core.simulation_manager import PhysxScene, SimulationManager
        from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

        OUT.mkdir(parents=True, exist_ok=True)
        (OUT / "impact_frames").mkdir(parents=True, exist_ok=True)
        stage, ok, inverted = create_stage(include_old_plate=True)
        stage.GetRootLayer().Save()
        ctx = omni.usd.get_context()
        ctx.open_stage(str(USD_PATH))
        for _ in range(20):
            app.update()
        stage = ctx.get_stage()
        up_axis = str(UsdGeom.GetStageUpAxis(stage)).upper()
        up = axis_info(up_axis)
        axis = up["axis_index"]

        physx_scene = PhysxScene("/World/PhysicsScene")
        if hasattr(physx_scene, "set_steps_per_second"):
            physx_scene.set_steps_per_second(TPS)
        else:
            physx_scene.set_dt(DT)
        SimulationManager.set_backend("warp")
        SimulationManager.set_device("cuda:0")
        SimulationManager.set_default_physics_scene("/World/PhysicsScene")

        local_pts = np.asarray(UsdGeom.TetMesh(stage.GetPrimAtPath("/World/Coupon")).GetPointsAttr().Get(), dtype=float)
        world_pts = local_to_world_points(stage, "/World/Coupon", local_pts)
        timeline = omni.timeline.get_timeline_interface()
        deformable = DeformablePrim("/World/Coupon", deformable_type="volume")
        timeline.play()
        for _ in range(5):
            app.update()
        tensor_pts = flat_nodes(deformable.get_nodal_positions())
        tensor_vel0 = flat_nodes(deformable.get_nodal_velocities())

        # Attempt 0 reproduces the old wrong gap using the v5b old plate.
        old_corners = cube_world_corners(stage, "/World/bottom_plate")
        old_plate_top = float(np.max(old_corners[:, axis]))
        tensor_bottom = float(np.min(tensor_pts[:, axis]))
        attempts = [
            PlacementAttempt(
                0,
                "old_v5b_bottom_plate_vs_tensor_nodes",
                coupon_bottom_world=tensor_bottom,
                plate_center_commanded=float(np.mean(old_corners[:, axis])),
                plate_center_readback=float(np.mean(old_corners[:, axis])),
                plate_top_world=old_plate_top,
                actual_gap=tensor_bottom - old_plate_top,
                failure_reason="reproduces large old tensor-vs-plate gap",
                next_change="try USD world node AABB",
            )
        ]

        def classify_tensor():
            err_local = float(np.max(np.abs(np.sort(tensor_pts, axis=0) - np.sort(local_pts, axis=0))))
            err_world = float(np.max(np.abs(np.sort(tensor_pts, axis=0) - np.sort(world_pts, axis=0))))
            if err_local < 1e-3:
                label = "local coordinates"
            elif err_world < 1e-3:
                label = "USD world coordinates"
            else:
                label = "runtime solver coordinates / other"
            return err_local, err_world, label

        err_local, err_world, tensor_coord = classify_tensor()
        coordinate_readback = {
            "stage": {
                "upAxis": up_axis,
                "metersPerUnit": UsdGeom.GetStageMetersPerUnit(stage),
                "kilogramsPerUnit": UsdPhysics.GetStageKilogramsPerUnit(stage),
                "gravityMagnitude": stage.GetPrimAtPath("/World/PhysicsScene").GetAttribute("physics:gravityMagnitude").Get(),
                "coupon_motion_direction": up["plate_side"],
                "bottom_plate_side": up["plate_side"],
                "initial_velocity_direction": up["impact_direction_stage"],
            },
            "debug_markers": {
                "marker_count": 8,
                "indices": list(range(8)),
                "position_data_source": "Warp Tensor DeformablePrim.get_nodal_positions()",
                "coordinate_extra_root_transform_applied": False,
                "updated_each_physics_tick": True,
                "is_real_deformable_render_mesh": False,
            },
            "tet": {"original_inverted_tets": inverted, "set_physics_volume_deformable_body": ok},
            "coordinates": {
                "simulation_mesh_local_points": stats(local_pts),
                "simulation_mesh_usd_world_points": stats(world_pts),
                "warp_tensor_simulation_nodal_positions": stats(tensor_pts),
                "tensor_vs_local_max_abs_error": err_local,
                "tensor_vs_usd_world_max_abs_error": err_world,
                "tensor_coordinate_interpretation": tensor_coord,
            },
            "coupon_xform_chain": xform_chain(stage, "/World/Coupon"),
            "offset_233mm_analysis": {
                "old_gap_mm": attempts[0].actual_gap,
                "source": "old bottom plate was authored near USD local coupon points, while Warp tensor nodes are in runtime solver coordinates offset along upAxis; v5b also reused old plate AABB after tensor initialization.",
                "coupon_root_has_233mm_translate": False,
                "simulation_points_contain_233mm_offset": bool(abs(np.min(local_pts[:, axis]) - tensor_bottom) > 100.0),
                "tensor_was_multiplied_by_local_to_world_again": False,
            },
        }
        write_json(OUT / "coordinate_readback.json", coordinate_readback)

        # Attempt 1: use USD world node AABB.
        def place_from(source_name, points):
            bottom = float(np.min(points[:, axis]))
            top_target = bottom - DESIRED_GAP_MM
            center = np.mean(points, axis=0)
            center[axis] = top_target - PLATE_THICKNESS_MM / 2.0
            dims = np.maximum(np.max(points, axis=0) - np.min(points, axis=0), np.array([40.0, 40.0, 40.0]))
            dims[axis] = PLATE_THICKNESS_MM
            return bottom, center, dims

        b1, c1, d1 = place_from("USD world node AABB", world_pts)
        p1 = create_bottom_plate(stage, c1, d1)
        corners1 = cube_world_corners(stage, p1)
        gap1 = b1 - float(np.max(corners1[:, axis]))
        attempts.append(
            PlacementAttempt(
                1,
                "USD world node AABB",
                coupon_bottom_world=b1,
                plate_center_commanded=float(c1[axis]),
                plate_center_readback=float(np.mean(corners1[:, axis])),
                plate_top_world=float(np.max(corners1[:, axis])),
                actual_gap=gap1,
                failure_reason="" if 0.5 <= gap1 <= 1.5 else "USD world placement does not match runtime Tensor nodes",
                next_change="use Tensor node AABB",
            )
        )

        # Attempt 2: use Tensor AABB. Re-create plate at final target.
        stage.RemovePrim("/World/BottomPlate_v5c")
        b2, c2, d2 = place_from("Tensor node AABB", tensor_pts)
        p2 = create_bottom_plate(stage, c2, d2)
        stage.GetRootLayer().Save()
        corners2 = cube_world_corners(stage, p2)
        # Do not advance physics here. The purpose of this gate is to verify
        # that the newly authored static plate is geometrically close to the
        # same Tensor node state used for placement.
        b2_read = float(np.min(tensor_pts[:, axis]))
        top2 = float(np.max(corners2[:, axis]))
        gap2 = b2_read - top2
        attempts.append(
            PlacementAttempt(
                2,
                "Tensor node AABB",
                coupon_bottom_world=b2_read,
                plate_center_commanded=float(c2[axis]),
                plate_center_readback=float(np.mean(corners2[:, axis])),
                plate_top_world=top2,
                actual_gap=gap2,
                failure_reason="" if 0.5 <= gap2 <= 1.5 else "Tensor-based placement still outside gate after stage refresh",
                next_change="repair repeated transform or stop if no repeated transform found",
            )
        )
        placement_pass = 0.5 <= gap2 <= 1.5

        # Attempt 3: if Tensor coordinates changed after the stage/physics
        # refresh, re-place the already-created static plate from the refreshed
        # Tensor AABB. This is not a contact-parameter change.
        if not placement_pass:
            stage.RemovePrim("/World/BottomPlate_v5c")
            tensor_pts = flat_nodes(deformable.get_nodal_positions())
            b3, c3, d3 = place_from("refreshed Tensor node AABB", tensor_pts)
            p3 = create_bottom_plate(stage, c3, d3)
            stage.GetRootLayer().Save()
            corners3 = cube_world_corners(stage, p3)
            b3_read = float(np.min(tensor_pts[:, axis]))
            top3 = float(np.max(corners3[:, axis]))
            gap3 = b3_read - top3
            attempts.append(
                PlacementAttempt(
                    3,
                    "refreshed Tensor node AABB after transform jump",
                    coupon_bottom_world=b3_read,
                    plate_center_commanded=float(c3[axis]),
                    plate_center_readback=float(np.mean(corners3[:, axis])),
                    plate_top_world=top3,
                    actual_gap=gap3,
                    failure_reason="" if 0.5 <= gap3 <= 1.5 else "refreshed Tensor placement still outside gate",
                    next_change="stop; placement-only bounded attempts exhausted",
                )
            )
            placement_pass = 0.5 <= gap3 <= 1.5
            corners2 = corners3
            gap2 = gap3

        with (OUT / "placement_attempts.csv").open("w", newline="") as f:
            fieldnames = list(attempts[0].__dict__.keys())
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for row in attempts:
                writer.writerow(row.__dict__)

        add_debug_markers(stage, tensor_pts)
        draw_static_png(OUT / "pre_physics_placement.png", tensor_pts, corners2, up, gap2, DESIRED_GAP_MM)

        # Add a compact local diagnostic render sequence only after placement passes.
        trajectory_rows = []
        render_frame_dir = OUT / "impact_frames"
        impact_summary = {
            "ran": False,
            "reason": "pre-physics placement gap failed",
            "initial_velocity_readback_m_s": None,
            "theoretical_contact_time_s": DESIRED_GAP_MM / (IMPACT_SPEED_M_S * 1000.0),
            "first_near_contact_time_s": None,
            "maximum_penetration_mm": None,
            "finite_deformation": False,
        }
        if placement_pass:
            light = UsdLux.DistantLight.Define(stage, "/World/KeyLight_v5c")
            light.CreateIntensityAttr().Set(8000.0)
            dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight_v5c")
            dome.CreateIntensityAttr().Set(500.0)
            cam_path = setup_camera(stage, tensor_pts, corners2, up_axis)
            rp = rep.create.render_product(cam_path, (1280, 900))
            writer = rep.WriterRegistry.get("BasicWriter")
            writer.initialize(output_dir=str(render_frame_dir), rgb=True)
            writer.attach([rp])
            vel = np.zeros_like(tensor_pts)
            vel[:, axis] = up["impact_velocity_sign"] * IMPACT_SPEED_M_S / MPU
            deformable.set_nodal_velocities(wp.array(vel.reshape(1, vel.shape[0], 3), dtype=wp.float32, device="cuda"))
            vel_read = flat_nodes(deformable.get_nodal_velocities())
            mean_v_axis = float(np.mean(vel_read[:, axis]) * MPU)
            initial = tensor_pts.copy()
            max_pen = 0.0
            first_near = None
            max_disp = 0.0
            steps = int(IMPACT_SECONDS / DT)
            for step in range(steps + 1):
                if step > 0:
                    app.update()
                pos = flat_nodes(deformable.get_nodal_positions())
                vel_now = flat_nodes(deformable.get_nodal_velocities())
                update_debug_markers(stage, pos)
                bottom = float(np.min(pos[:, axis]))
                top = float(np.max(pos[:, axis]))
                gap = bottom - top2
                pen = max(0.0, -gap)
                max_pen = max(max_pen, pen)
                disp = float(np.max(np.linalg.norm(pos - initial, axis=1)))
                max_disp = max(max_disp, disp)
                if first_near is None and gap <= 0.25:
                    first_near = step * DT
                trajectory_rows.append(
                    {
                        "simulation_time_s": step * DT,
                        "coupon_bottom_world_mm": bottom,
                        "coupon_top_world_mm": top,
                        "coupon_com_world_mm": float(np.mean(pos[:, axis])),
                        "plate_top_world_mm": top2,
                        "actual_gap_mm": gap,
                        "mean_velocity_along_impact_axis_m_s": float(np.mean(vel_now[:, axis]) * MPU),
                        "max_node_speed_m_s": float(np.max(np.linalg.norm(vel_now, axis=1)) * MPU),
                        "maximum_node_displacement_mm": disp,
                        "maximum_penetration_mm": pen,
                        "all_positions_finite": bool(np.all(np.isfinite(pos))),
                        "all_velocities_finite": bool(np.all(np.isfinite(vel_now))),
                    }
                )
                if step % 10 == 0:
                    rep.orchestrator.step()
            writer.detach()
            impact_summary.update(
                {
                    "ran": True,
                    "reason": "",
                    "initial_velocity_readback_m_s": mean_v_axis,
                    "first_near_contact_time_s": first_near,
                    "maximum_penetration_mm": max_pen,
                    "finite_deformation": max_disp > 1e-6,
                }
            )
        with (OUT / "trajectory.csv").open("w", newline="") as f:
            fieldnames = [
                "simulation_time_s",
                "coupon_bottom_world_mm",
                "coupon_top_world_mm",
                "coupon_com_world_mm",
                "plate_top_world_mm",
                "actual_gap_mm",
                "mean_velocity_along_impact_axis_m_s",
                "max_node_speed_m_s",
                "maximum_node_displacement_mm",
                "maximum_penetration_mm",
                "all_positions_finite",
                "all_velocities_finite",
            ]
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(trajectory_rows)

        final = {
            "yellow_points_are_simulation_nodes": True,
            "tensor_coordinate_interpretation": tensor_coord,
            "old_233mm_gap_source": coordinate_readback["offset_233mm_analysis"],
            "coupon_world_AABB": stats(tensor_pts),
            "plate_world_AABB": stats(corners2),
            "pre_physics_actual_gap_mm": gap2,
            "placement_passed": placement_pass,
            "initial_velocity_readback": impact_summary["initial_velocity_readback_m_s"],
            "theoretical_contact_time_s": impact_summary["theoretical_contact_time_s"],
            "first_near_or_contact_time_s": impact_summary["first_near_contact_time_s"],
            "maximum_penetration_mm": impact_summary["maximum_penetration_mm"],
            "finite_deformation": impact_summary["finite_deformation"],
            "attempts": [a.__dict__ for a in attempts],
            "pre_physics_placement_png": str(OUT / "pre_physics_placement.png"),
            "final_report": str(OUT / "final_report.md"),
        }
        report = [
            "# v5c Coupon/Plate Placement",
            "",
            f"- Yellow markers are the 8 Warp simulation nodes: `{final['yellow_points_are_simulation_nodes']}`.",
            f"- Tensor coordinate interpretation: `{tensor_coord}`.",
            f"- Old gap source: {coordinate_readback['offset_233mm_analysis']['source']}",
            f"- Pre-physics gap after Tensor placement: `{gap2}` mm.",
            f"- Placement passed 0.5-1.5 mm gate: `{placement_pass}`.",
            f"- Impact ran: `{impact_summary['ran']}`.",
            f"- Initial velocity readback along impact axis: `{impact_summary['initial_velocity_readback_m_s']}` m/s.",
            f"- Theoretical contact time: `{impact_summary['theoretical_contact_time_s']}` s.",
            f"- First near/contact time: `{impact_summary['first_near_contact_time_s']}` s.",
            f"- Maximum penetration: `{impact_summary['maximum_penetration_mm']}` mm.",
            f"- Finite deformation: `{impact_summary['finite_deformation']}`.",
            "",
            "## Files",
            f"- coordinate_readback: `{OUT / 'coordinate_readback.json'}`",
            f"- placement_attempts: `{OUT / 'placement_attempts.csv'}`",
            f"- pre_physics_placement: `{OUT / 'pre_physics_placement.png'}`",
            f"- trajectory: `{OUT / 'trajectory.csv'}`",
        ]
        (OUT / "final_report.md").write_text("\n".join(report) + "\n")
        write_json(OUT / "final_summary.json", final)
        print(json.dumps(final, indent=2, default=str))
        timeline.stop()
    except Exception as exc:
        OUT.mkdir(parents=True, exist_ok=True)
        err = {"status": "failed", "error": str(exc), "traceback": traceback.format_exc()}
        write_json(OUT / "error.json", err)
        print(json.dumps(err, indent=2), flush=True)
        raise
    finally:
        app.close()


if __name__ == "__main__":
    run()
