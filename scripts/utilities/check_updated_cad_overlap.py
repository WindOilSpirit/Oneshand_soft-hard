#!/usr/bin/env python3
import argparse
import asyncio
import json
import math
import os
import traceback
from pathlib import Path

import numpy as np

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")

from isaacsim import SimulationApp


PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
SRC_DIR = PROJECT / "assets/hybrid_finger/cad_source/soft_hard_package"
SRC_ASM = SRC_DIR / "soft_hard.SLDASM"
RESULT_DIR = PROJECT / "results/cad_overlap_check_updated"
OUT_USD = RESULT_DIR / "soft_hard_geometry_overlap_check.usd"
REPORT_JSON = RESULT_DIR / "overlap_report.json"
REPORT_MD = RESULT_DIR / "overlap_report.md"

EXPECTED = [
    "soft_hard.SLDASM",
    "base.SLDPRT",
    "part1.SLDPRT",
    "part2.SLDPRT",
    "part3.SLDPRT",
    "part4.SLDPRT",
    "silicone_sheath.SLDPRT",
]
HARD_PARTS = ["base", "part1", "part2", "part3", "part4"]


def check_sources():
    files = {}
    missing = []
    empty = []
    for name in EXPECTED:
        path = SRC_DIR / name
        if not path.exists():
            missing.append(name)
            continue
        stat = path.stat()
        files[name] = {"size_bytes": stat.st_size, "mtime": stat.st_mtime}
        if stat.st_size <= 0:
            empty.append(name)
    if missing or empty:
        raise RuntimeError(f"source validation failed: missing={missing}, empty={empty}")
    return files


def enable_cad_extensions(app):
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
            status[ext] = f"{type(exc).__name__}: {exc}"
    for _ in range(10):
        app.update()
    if not status.get("omni.kit.converter.cad"):
        raise RuntimeError(f"CAD Converter extension is unavailable: {status}")
    return status


async def convert_cad():
    from omni.kit.converter.common import dict_to_args
    from omni.kit.converter.hoops_core import get_instance, is_format_supported

    RESULT_DIR.mkdir(parents=True, exist_ok=True)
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
        raise RuntimeError(f"unsupported CAD input: {SRC_ASM}")
    converter = get_instance()
    if converter is None:
        raise RuntimeError("HOOPS CAD converter instance is unavailable")
    result = converter.create_converter_task(str(SRC_ASM), str(OUT_USD), dict_to_args(options))
    if hasattr(result, "__await__"):
        result = await result
    output_path, status = result
    if status.error_code != 0:
        raise RuntimeError(f"CAD conversion failed: error_code={status.error_code}, error_msg={status.error_msg}")
    if not OUT_USD.exists() or OUT_USD.stat().st_size <= 0:
        raise RuntimeError("CAD conversion did not produce a non-empty USD")
    return {"options": options, "output_path": str(output_path), "status": str(status)}


def classify_part(path):
    lower = path.lower()
    leaf = lower.rsplit("/", 1)[-1]
    if "silicone" in lower:
        return "silicone_sheath"
    if "base" in lower or "part5" in leaf or "part51" in lower:
        return "base"
    for name in ["part1", "part2", "part3", "part4"]:
        if name in lower:
            return name
    return None


def triangulate(counts, indices):
    triangles = []
    cursor = 0
    for count in counts:
        face = list(indices[cursor : cursor + count])
        cursor += count
        if count < 3:
            continue
        for i in range(1, count - 1):
            triangles.append([face[0], face[i], face[i + 1]])
    return np.asarray(triangles, dtype=np.int64)


def mesh_from_usd(stage, prim_path, meters_per_unit):
    import trimesh
    from pxr import Gf, Usd, UsdGeom

    prim = stage.GetPrimAtPath(prim_path)
    mesh = UsdGeom.Mesh(prim)
    points = mesh.GetPointsAttr().Get() or []
    counts = mesh.GetFaceVertexCountsAttr().Get() or []
    indices = mesh.GetFaceVertexIndicesAttr().Get() or []
    xf = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

    vertices = []
    for point in points:
        p = xf.Transform(Gf.Vec3d(float(point[0]), float(point[1]), float(point[2])))
        vertices.append([float(p[0]) * meters_per_unit, float(p[1]) * meters_per_unit, float(p[2]) * meters_per_unit])
    vertices = np.asarray(vertices, dtype=np.float64)
    faces = triangulate(counts, indices)
    tm = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
    return tm


def aabb_overlap(bounds_a, bounds_b):
    lo = np.maximum(bounds_a[0], bounds_b[0])
    hi = np.minimum(bounds_a[1], bounds_b[1])
    dims = np.maximum(hi - lo, 0.0)
    return dims, float(np.prod(dims))


def finite_list(values):
    return [float(v) if math.isfinite(float(v)) else None for v in values]


def sample_points(mesh, count):
    import trimesh

    if len(mesh.faces) == 0:
        return np.zeros((0, 3), dtype=np.float64)
    n = min(count, max(100, len(mesh.faces) * 4))
    points, _ = trimesh.sample.sample_surface(mesh, n)
    return points


def safe_contains(mesh, points):
    if len(points) == 0 or not mesh.is_watertight:
        return np.zeros((len(points),), dtype=bool), "not_watertight_or_no_points"
    try:
        return mesh.contains(points), None
    except Exception as exc:
        return np.zeros((len(points),), dtype=bool), f"{type(exc).__name__}: {exc}"


def safe_surface_distance(mesh_a, mesh_b):
    try:
        import trimesh

        points = sample_points(mesh_a, 1000)
        if len(points) == 0:
            return None, "no_sample_points"
        _, distance, _ = trimesh.proximity.closest_point(mesh_b, points)
        if len(distance) == 0:
            return None, "no_distance_values"
        return {
            "min_m": float(np.min(distance)),
            "p05_m": float(np.percentile(distance, 5)),
            "mean_m": float(np.mean(distance)),
        }, None
    except Exception as exc:
        return None, f"{type(exc).__name__}: {exc}"


def load_and_check_usd():
    import trimesh
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(str(OUT_USD))
    if stage is None:
        raise RuntimeError(f"could not open {OUT_USD}")
    meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(stage))

    part_meshes = {name: [] for name in HARD_PARTS + ["silicone_sheath"]}
    all_mesh_prims = []
    invalid_meshes = []
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        path = prim.GetPath().pathString
        all_mesh_prims.append(path)
        part = classify_part(path)
        mesh = UsdGeom.Mesh(prim)
        pts = mesh.GetPointsAttr().Get() or []
        counts = mesh.GetFaceVertexCountsAttr().Get() or []
        if len(pts) == 0 or len(counts) == 0:
            invalid_meshes.append({"path": path, "reason": "empty mesh"})
            continue
        if part:
            part_meshes[part].append(path)

    missing = [name for name in part_meshes if not part_meshes[name]]
    if missing:
        raise RuntimeError(f"could not identify required mesh prims: {missing}; all_mesh_prims={all_mesh_prims}")

    merged = {}
    stats = {}
    for part, paths in part_meshes.items():
        meshes = [mesh_from_usd(stage, path, meters_per_unit) for path in paths]
        combined = trimesh.util.concatenate(meshes) if len(meshes) > 1 else meshes[0]
        combined.remove_unreferenced_vertices()
        merged[part] = combined
        stats[part] = {
            "prim_paths": paths,
            "vertex_count": int(len(combined.vertices)),
            "triangle_count": int(len(combined.faces)),
            "watertight": bool(combined.is_watertight),
            "volume_m3": float(combined.volume) if combined.is_watertight else None,
            "bounds_min_m": finite_list(combined.bounds[0]),
            "bounds_max_m": finite_list(combined.bounds[1]),
            "bounds_size_m": finite_list(combined.extents),
            "body_count": int(len(combined.split(only_watertight=False))),
        }

    silicone = merged["silicone_sheath"]
    pair_results = {}
    likely_overlap_parts = []
    for part in HARD_PARTS:
        hard = merged[part]
        dims, volume = aabb_overlap(silicone.bounds, hard.bounds)
        hard_vertices_inside, hard_contains_error = safe_contains(silicone, hard.vertices)
        silicone_vertices_inside, silicone_contains_error = safe_contains(hard, silicone.vertices)
        hard_samples = sample_points(hard, 2000)
        silicone_samples = sample_points(silicone, 2000)
        hard_samples_inside, hard_sample_error = safe_contains(silicone, hard_samples)
        silicone_samples_inside, silicone_sample_error = safe_contains(hard, silicone_samples)
        d_hard_to_silicone, d_hard_err = safe_surface_distance(hard, silicone)
        d_silicone_to_hard, d_silicone_err = safe_surface_distance(silicone, hard)

        inside_counts = {
            "hard_vertices_inside_silicone": int(np.count_nonzero(hard_vertices_inside)),
            "silicone_vertices_inside_hard": int(np.count_nonzero(silicone_vertices_inside)),
            "hard_surface_samples_inside_silicone": int(np.count_nonzero(hard_samples_inside)),
            "silicone_surface_samples_inside_hard": int(np.count_nonzero(silicone_samples_inside)),
        }
        # A nonzero silicone-surface-inside-hard count is the strongest mesh-only
        # signal that a hard solid cuts through silicone material. Hard-inside-
        # silicone alone can also occur when a hollow sheath encloses hardware.
        likely_overlap = (
            volume > 0.0
            and (
                inside_counts["silicone_vertices_inside_hard"] > 0
                or inside_counts["silicone_surface_samples_inside_hard"] > 0
            )
        )
        if likely_overlap:
            likely_overlap_parts.append(part)
        pair_results[part] = {
            "aabb_overlap_dims_m": finite_list(dims),
            "aabb_overlap_volume_m3": float(volume),
            "inside_counts": inside_counts,
            "contains_errors": {
                "hard_vertices_inside_silicone": hard_contains_error,
                "silicone_vertices_inside_hard": silicone_contains_error,
                "hard_samples_inside_silicone": hard_sample_error,
                "silicone_samples_inside_hard": silicone_sample_error,
            },
            "sample_surface_distance_hard_to_silicone": d_hard_to_silicone,
            "sample_surface_distance_silicone_to_hard": d_silicone_to_hard,
            "distance_errors": {
                "hard_to_silicone": d_hard_err,
                "silicone_to_hard": d_silicone_err,
            },
            "likely_solid_overlap": bool(likely_overlap),
        }

    return {
        "usd": str(OUT_USD),
        "meters_per_unit": meters_per_unit,
        "all_mesh_prims": all_mesh_prims,
        "invalid_meshes": invalid_meshes,
        "mesh_stats": stats,
        "pair_results": pair_results,
        "likely_overlap_parts": likely_overlap_parts,
        "overlap_detected": bool(likely_overlap_parts),
        "method_notes": [
            "AABB overlap alone is not treated as solid overlap because the silicone sheath can surround hardware.",
            "The strongest mesh-only overlap signal is silicone surface samples or vertices inside a hard solid.",
            "Watertight USD meshes are required for exact inside/outside tests; otherwise the report records the limitation.",
        ],
    }


def write_markdown(report):
    lines = [
        "# Updated CAD Overlap Check",
        "",
        f"- Converted check USD: `{report['usd']}`",
        f"- Stage metersPerUnit: `{report['meters_per_unit']}`",
        f"- Overlap detected: `{report['overlap_detected']}`",
        f"- Likely overlapping hard parts: `{', '.join(report['likely_overlap_parts']) if report['likely_overlap_parts'] else 'none'}`",
        "",
        "## Meshes",
    ]
    for part, stats in report["mesh_stats"].items():
        lines += [
            f"### {part}",
            f"- prims: `{', '.join(stats['prim_paths'])}`",
            f"- vertices / triangles: `{stats['vertex_count']} / {stats['triangle_count']}`",
            f"- watertight: `{stats['watertight']}`",
            f"- bounds size m: `{stats['bounds_size_m']}`",
            f"- bodies: `{stats['body_count']}`",
            "",
        ]
    lines.append("## Pair Results")
    for part, res in report["pair_results"].items():
        c = res["inside_counts"]
        lines += [
            f"### silicone_sheath vs {part}",
            f"- likely_solid_overlap: `{res['likely_solid_overlap']}`",
            f"- AABB overlap dims m: `{res['aabb_overlap_dims_m']}`",
            f"- silicone vertices/samples inside hard: `{c['silicone_vertices_inside_hard']} / {c['silicone_surface_samples_inside_hard']}`",
            f"- hard vertices/samples inside silicone: `{c['hard_vertices_inside_silicone']} / {c['hard_surface_samples_inside_silicone']}`",
            f"- hard→silicone sample distance: `{res['sample_surface_distance_hard_to_silicone']}`",
            f"- silicone→hard sample distance: `{res['sample_surface_distance_silicone_to_hard']}`",
            "",
        ]
    lines += ["## Notes"] + [f"- {note}" for note in report["method_notes"]]
    REPORT_MD.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--skip-convert", action="store_true", help="reuse existing overlap-check USD")
    args = parser.parse_args()

    RESULT_DIR.mkdir(parents=True, exist_ok=True)
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        source_files = check_sources()
        extension_status = enable_cad_extensions(app)
        conversion = None
        if not args.skip_convert:
            conversion = asyncio.get_event_loop().run_until_complete(convert_cad())
        for _ in range(20):
            app.update()
        report = load_and_check_usd()
        report["source_files"] = source_files
        report["extension_status"] = extension_status
        report["conversion"] = conversion
        REPORT_JSON.write_text(json.dumps(report, indent=2), encoding="utf-8")
        write_markdown(report)
        print(json.dumps(report, indent=2))
    except Exception as exc:
        failure = {
            "ok": False,
            "error": f"{type(exc).__name__}: {exc}",
            "traceback": traceback.format_exc(),
        }
        REPORT_JSON.write_text(json.dumps(failure, indent=2), encoding="utf-8")
        print(json.dumps(failure, indent=2))
        raise SystemExit(1)
    finally:
        app.close()


if __name__ == "__main__":
    main()
