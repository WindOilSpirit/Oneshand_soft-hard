#!/usr/bin/env python3
import asyncio
import traceback
import json
import math
import os
import re
from pathlib import Path

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")

from isaacsim import SimulationApp

SRC_DIR = PROJECT / "assets/hybrid_finger/cad_source/soft_hard_package"
SRC_ASM = SRC_DIR / "soft_hard.SLDASM"
OUT_USD = Path(str(PROJECT / "assets/hybrid_finger/usd/soft_hard_geometry.usd"))
LOG_JSON = PROJECT / "logs/cad_import/soft_hard_geometry_check.json"
RENDER_DIR = PROJECT / "renders/hybrid_finger"

EXPECTED = [
    "soft_hard.SLDASM",
    "base.SLDPRT",
    "part1.SLDPRT",
    "part2.SLDPRT",
    "part3.SLDPRT",
    "part4.SLDPRT",
    "silicone_sheath.SLDPRT",
]
PART_KEYS = ["base", "part1", "part2", "part3", "part4", "silicone_sheath"]


def fail(message, extra=None):
    payload = {"ok": False, "error": message}
    if extra:
        payload.update(extra)
    LOG_JSON.parent.mkdir(parents=True, exist_ok=True)
    LOG_JSON.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(json.dumps(payload, indent=2))
    raise SystemExit(1)


def check_sources():
    files = {}
    missing = []
    empty = []
    for name in EXPECTED:
        path = SRC_DIR / name
        if not path.exists():
            missing.append(name)
            continue
        size = path.stat().st_size
        files[name] = size
        if size <= 0:
            empty.append(name)
    if missing or empty:
        fail("source file validation failed", {"missing": missing, "empty": empty, "files": files})
    return files


def enable_extensions(app):
    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    wanted = [
        "omni.kit.converter.cad",
        "omni.services.convert.cad",
        "omni.kit.converter.hoops_core",
        "omni.kit.converter.hoops",
    ]
    status = {}
    for ext in wanted:
        try:
            manager.set_extension_enabled_immediate(ext, True)
            status[ext] = bool(manager.is_extension_enabled(ext))
        except Exception as exc:
            status[ext] = f"ERROR: {type(exc).__name__}: {exc}"
    for _ in range(10):
        app.update()
    if not status.get("omni.kit.converter.cad"):
        fail("CAD Converter extension is not available", {"extension_status": status})
    return status


async def convert_cad():
    from omni.kit.converter.common import dict_to_args
    from omni.kit.converter.hoops_core import get_instance, is_format_supported

    OUT_USD.parent.mkdir(parents=True, exist_ok=True)
    if OUT_USD.exists():
        OUT_USD.unlink()

    options = {
        "instancing": False,
        "instancingStyle": 0,
        "compositionStyle": 0,
        "globalXforms": False,
        "convertHidden": True,
        "filterStyle": 2,
        "convertMetadata": False,
        "convertCurves": False,
        "convertPhysicsData": False,
        "physicsUseGeometryOnRiBRep": False,
        "bOptimize": False,
        "dedup": True,
        "useNormals": True,
        "useMaterials": True,
        "materialType": 1,
        "tessLOD": 2,
    }
    if not is_format_supported(str(SRC_ASM)):
        fail("CAD Converter reports unsupported input format", {"input": str(SRC_ASM)})
    cad_converter = get_instance()
    if cad_converter is None:
        fail("HOOPS CAD converter core instance is not available")
    result = cad_converter.create_converter_task(str(SRC_ASM), str(OUT_USD), dict_to_args(options))
    if hasattr(result, "__await__"):
        result = await result
    output_path, status = result
    if status.error_code != 0:
        fail(
            "CAD Converter failed",
            {
                "error_code": int(status.error_code),
                "error_msg": str(status.error_msg),
                "output_path": str(output_path),
            },
        )
    return options, result


def vec3_tuple(v):
    return [float(v[0]), float(v[1]), float(v[2])]


def range_to_dict(rng):
    mn = rng.GetMin()
    mx = rng.GetMax()
    size = mx - mn
    center = (mn + mx) * 0.5
    return {"min": vec3_tuple(mn), "max": vec3_tuple(mx), "size": vec3_tuple(size), "center": vec3_tuple(center)}


def inspect_usd():
    from pxr import Gf, Sdf, Usd, UsdGeom

    stage = Usd.Stage.Open(str(OUT_USD))
    if stage is None:
        fail("could not open output USD")

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=True)
    root = stage.GetPseudoRoot()
    all_prims = []
    mesh_prims = []
    empty_meshes = []
    nonfinite = []
    zero_scales = []
    part_hits = {key: [] for key in PART_KEYS}
    part_mesh_hits = {key: [] for key in PART_KEYS}
    missing_refs = []

    for prim in stage.Traverse():
        path = prim.GetPath().pathString
        all_prims.append({"path": path, "type": prim.GetTypeName(), "active": prim.IsActive()})
        lname = path.lower()
        for key in PART_KEYS:
            if key in lname:
                part_hits[key].append(path)

        refs = prim.GetMetadata("references")
        if refs:
            for ref in refs.GetAddedOrExplicitItems():
                asset_path = getattr(ref, "assetPath", "")
                if asset_path and not asset_path.startswith(("omniverse://", "http://", "https://")):
                    resolved = Sdf.ComputeAssetPathRelativeToLayer(stage.GetRootLayer(), asset_path)
                    if not Path(resolved).exists():
                        missing_refs.append({"prim": path, "assetPath": asset_path, "resolved": resolved})

        if prim.IsA(UsdGeom.Mesh):
            mesh_prims.append(path)
            for key in PART_KEYS:
                if key in lname:
                    part_mesh_hits[key].append(path)
            mesh = UsdGeom.Mesh(prim)
            pts = mesh.GetPointsAttr().Get() or []
            faces = mesh.GetFaceVertexCountsAttr().Get() or []
            if len(pts) == 0 or len(faces) == 0:
                empty_meshes.append(path)
            for p in pts:
                if not all(math.isfinite(float(c)) for c in p):
                    nonfinite.append({"path": path, "kind": "point", "value": [float(c) for c in p]})
                    break

        xf = UsdGeom.Xformable(prim)
        if xf:
            try:
                mat = xf.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                vals = [float(mat[i][j]) for i in range(4) for j in range(4)]
                if not all(math.isfinite(v) for v in vals):
                    nonfinite.append({"path": path, "kind": "xform", "value": vals})
                sx = Gf.Vec3d(mat[0][0], mat[0][1], mat[0][2]).GetLength()
                sy = Gf.Vec3d(mat[1][0], mat[1][1], mat[1][2]).GetLength()
                sz = Gf.Vec3d(mat[2][0], mat[2][1], mat[2][2]).GetLength()
                if sx == 0 or sy == 0 or sz == 0:
                    zero_scales.append({"path": path, "scale_lengths": [float(sx), float(sy), float(sz)]})
            except Exception as exc:
                nonfinite.append({"path": path, "kind": "xform_error", "value": str(exc)})

    part_bounds = {}
    for key, paths in part_hits.items():
        boxes = []
        for p in paths:
            prim = stage.GetPrimAtPath(p)
            if not prim:
                continue
            rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if not rng.IsEmpty():
                boxes.append((p, rng))
        if boxes:
            union = Gf.Range3d()
            for _, rng in boxes:
                union.UnionWith(rng)
            part_bounds[key] = range_to_dict(union) | {"matched_prims": [p for p, _ in boxes], "mesh_prims": part_mesh_hits[key]}

    whole = cache.ComputeWorldBound(root).ComputeAlignedRange()
    report = {
        "ok": True,
        "usd": str(OUT_USD),
        "metersPerUnit": float(UsdGeom.GetStageMetersPerUnit(stage)),
        "upAxis": str(UsdGeom.GetStageUpAxis(stage)),
        "prim_count": len(all_prims),
        "mesh_count": len(mesh_prims),
        "all_prims": all_prims,
        "mesh_prims": mesh_prims,
        "part_presence": {key: bool(part_hits[key]) for key in PART_KEYS},
        "part_mesh_presence": {key: bool(part_mesh_hits[key]) for key in PART_KEYS},
        "part_bounds": part_bounds,
        "overall_bounds": range_to_dict(whole),
        "missing_references": missing_refs,
        "empty_meshes": empty_meshes,
        "nonfinite_values": nonfinite,
        "zero_scales": zero_scales,
        "silicone_sheath_independent_mesh": bool(part_mesh_hits["silicone_sheath"]),
    }
    problems = []
    for key in PART_KEYS:
        if not report["part_presence"][key]:
            problems.append(f"missing part prim: {key}")
    if missing_refs:
        problems.append("missing references")
    if empty_meshes:
        problems.append("empty meshes")
    if nonfinite:
        problems.append("NaN/Inf values")
    if zero_scales:
        problems.append("zero scales")
    if not report["silicone_sheath_independent_mesh"]:
        problems.append("silicone_sheath is not an independent Mesh")
    report["problems"] = problems
    report["ok"] = len(problems) == 0
    return report


def add_camera(stage, name, eye, target, focal=70.0):
    from pxr import Gf, UsdGeom

    path = f"/World/{name}"
    cam = UsdGeom.Camera.Define(stage, path)
    direction = Gf.Vec3d(target) - Gf.Vec3d(eye)
    up = Gf.Vec3d(0, 0, 1)
    if abs(direction.GetNormalized().GetDot(up)) > 0.98:
        up = Gf.Vec3d(0, 1, 0)
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(eye), Gf.Vec3d(target), up)
    cam.AddTransformOp().Set(view.GetInverse())
    cam.GetFocalLengthAttr().Set(focal)
    cam.GetClippingRangeAttr().Set((0.001, 1000000.0))
    return path


def render_views(app, report):
    import omni.replicator.core as rep
    import omni.usd
    from pxr import Gf, Usd, UsdGeom, UsdLux

    RENDER_DIR.mkdir(parents=True, exist_ok=True)
    ctx = omni.usd.get_context()
    ctx.open_stage(str(OUT_USD))
    for _ in range(20):
        app.update()
    stage = ctx.get_stage()
    UsdGeom.Xform.Define(stage, "/World")
    UsdLux.DistantLight.Define(stage, "/World/KeyLight").CreateIntensityAttr(4000)
    b = report["overall_bounds"]
    center = Gf.Vec3d(*b["center"])
    size = Gf.Vec3d(*b["size"])
    radius = max(float(size[0]), float(size[1]), float(size[2]), 1.0)
    dist = radius * 2.2
    views = {
        "front": center + Gf.Vec3d(0, -dist, 0.35 * dist),
        "side": center + Gf.Vec3d(dist, 0, 0.35 * dist),
        "iso": center + Gf.Vec3d(dist, -dist, 0.75 * dist),
    }
    render_paths = []
    for name, eye in views.items():
        cam_path = add_camera(stage, f"Camera_{name}", eye, center)
        rp = rep.create.render_product(cam_path, (1280, 960))
        writer = rep.WriterRegistry.get("BasicWriter")
        out_dir = RENDER_DIR / name
        out_dir.mkdir(parents=True, exist_ok=True)
        writer.initialize(output_dir=str(out_dir), rgb=True)
        writer.attach([rp])
        rep.orchestrator.step()
        for _ in range(10):
            app.update()
        writer.detach()
        render_paths.append(str(out_dir))
    return render_paths


def main():
    source_sizes = check_sources()
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        ext_status = enable_extensions(app)
        options, convert_result = asyncio.get_event_loop().run_until_complete(convert_cad())
        for _ in range(30):
            app.update()
        if not OUT_USD.exists() or OUT_USD.stat().st_size <= 0:
            fail("CAD conversion did not produce a non-empty USD", {"convert_result": str(convert_result)})
        report = inspect_usd()
        report["source_files"] = source_sizes
        report["extension_status"] = ext_status
        report["converter_options"] = options
        report["convert_result"] = str(convert_result)
        if report["missing_references"]:
            missing_names = sorted({Path(item["resolved"]).name or Path(item["assetPath"]).name for item in report["missing_references"]})
            fail("CAD Converter output has missing references", {"missing_reference_files": missing_names, "report": report})
        report["render_output_dirs"] = render_views(app, report)
        LOG_JSON.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(json.dumps(report, indent=2))
        if not report["ok"]:
            raise SystemExit(2)
    except SystemExit:
        raise
    except Exception as exc:
        fail("script exception", {"exception": f"{type(exc).__name__}: {exc}", "traceback": traceback.format_exc()})
    finally:
        app.close()


if __name__ == "__main__":
    main()
