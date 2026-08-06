#!/usr/bin/env python3
"""Create a non-destructive USD layer binding Ecoflex 00-10 v1 material to silicone only."""

from __future__ import annotations

import json
from pathlib import Path
import os

import yaml
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
CONFIG = PROJECT / "configs/ecoflex0010_material_v1.yaml"
REPORT_DIR = PROJECT / "results/diagnostic/silicone_material_v1"
REPORT_JSON = REPORT_DIR / "material_readback.json"
REPORT_MD = REPORT_DIR / "material_v1_report.md"


USD_ATTRS = {
    "density": "omniphysics:density",
    "youngsModulus": "omniphysics:youngsModulus",
    "poissonsRatio": "omniphysics:poissonsRatio",
    "staticFriction": "omniphysics:staticFriction",
    "dynamicFriction": "omniphysics:dynamicFriction",
    "elasticityDamping": "physxDeformableMaterial:elasticityDamping",
}


def _create_attr(prim, name: str, value: float):
    attr = prim.CreateAttribute(name, Sdf.ValueTypeNames.Float, custom=True)
    attr.Set(float(value))
    return attr


def apply_material() -> dict:
    cfg = yaml.safe_load(CONFIG.read_text())
    out_usd = PROJECT / cfg["material"]["output_usd"]
    source_usd = PROJECT / cfg["material"]["source_geometry_usd"]
    target = cfg["material"]["target_prim"]
    target_mesh = cfg["material"]["target_mesh"]
    out_usd.parent.mkdir(parents=True, exist_ok=True)
    REPORT_DIR.mkdir(parents=True, exist_ok=True)

    stage = Usd.Stage.CreateNew(str(out_usd))
    UsdGeom.SetStageMetersPerUnit(stage, 0.001)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    model = UsdGeom.Xform.Define(stage, "/World/soft_hard_geometry")
    model.GetPrim().GetReferences().AddReference(str(source_usd), "/soft_hard_geometry")

    silicone = stage.GetPrimAtPath(target)
    silicone_mesh = stage.GetPrimAtPath(target_mesh)
    if not silicone or not silicone_mesh:
        raise RuntimeError(f"Missing silicone prim or mesh: {target}, {target_mesh}")

    looks = UsdGeom.Scope.Define(stage, "/World/Materials")
    material = UsdShade.Material.Define(stage, "/World/Materials/Ecoflex_00_10_material_v1")
    mat_prim = material.GetPrim()
    schema_apply_status = {}
    for schema_name in ("OmniPhysicsDeformableMaterialAPI", "PhysxDeformableMaterialAPI"):
        try:
            mat_prim.ApplyAPI(schema_name)
            schema_apply_status[schema_name] = "applied"
        except Exception as exc:
            schema_apply_status[schema_name] = f"not_available_in_offline_pxr: {type(exc).__name__}"
    for key, attr_name in USD_ATTRS.items():
        _create_attr(mat_prim, attr_name, cfg["parameters"][key]["value"])

    shader = UsdShade.Shader.Define(stage, "/World/Materials/Ecoflex_00_10_material_v1/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.65, 0.95, 1.0))
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(0.22)
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.55)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")

    for prim in (silicone, silicone_mesh):
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
    stage.GetRootLayer().Save()

    readback = read_material(out_usd)
    readback["schema_apply_status"] = schema_apply_status
    REPORT_JSON.write_text(json.dumps(readback, indent=2))
    REPORT_MD.write_text(
        "\n".join(
            [
                "# Ecoflex 00-10 material v1",
                "",
                "This is a first simulation material parameter set, not an experimentally completed calibration.",
                "",
                f"USD: `{out_usd}`",
                f"Bound only to silicone prim: `{target}`",
                "",
                "## Parameters",
                f"- density: {readback['parameters']['density']} kg/m^3, source=lab_approximate_material_table",
                f"- youngsModulus: {readback['parameters']['youngsModulus']} Pa, source=lab_approximate_material_table",
                f"- poissonsRatio: {readback['parameters']['poissonsRatio']}, source=lab_approximate_material_table",
                f"- staticFriction: {readback['parameters']['staticFriction']}, source=estimated_initial_value",
                f"- dynamicFriction: {readback['parameters']['dynamicFriction']}, source=estimated_initial_value",
                f"- elasticityDamping: {readback['parameters']['elasticityDamping']} 1/s, source=estimated_initial_value",
                "",
                "Full grasp experiments are intentionally not run at this stage.",
            ]
        )
        + "\n"
    )
    return readback


def read_material(usd_path: Path | None = None) -> dict:
    cfg = yaml.safe_load(CONFIG.read_text())
    usd_path = usd_path or (PROJECT / cfg["material"]["output_usd"])
    if not usd_path.exists():
        return apply_material()
    stage = Usd.Stage.Open(str(usd_path))
    material_path = "/World/Materials/Ecoflex_00_10_material_v1"
    prim = stage.GetPrimAtPath(material_path)
    if not prim:
        raise RuntimeError(f"Missing material prim {material_path}")
    params = {}
    for key, attr_name in USD_ATTRS.items():
        attr = prim.GetAttribute(attr_name)
        params[key] = None if not attr else attr.Get()
    target = cfg["material"]["target_prim"]
    bound_paths = []
    existing_other_bound_paths = []
    for prim_i in stage.Traverse():
        rel = UsdShade.MaterialBindingAPI(prim_i).GetDirectBindingRel()
        if rel and rel.GetTargets():
            targets = [t.pathString for t in rel.GetTargets()]
            if material_path in targets:
                bound_paths.append(prim_i.GetPath().pathString)
            else:
                existing_other_bound_paths.append(prim_i.GetPath().pathString)
    return {
        "usd_path": str(usd_path),
        "material_path": material_path,
        "target_prim": target,
        "bound_paths_to_v1_material": bound_paths,
        "existing_other_material_bindings_from_referenced_cad": existing_other_bound_paths,
        "parameters": params,
        "estimated_initial_values": ["staticFriction", "dynamicFriction", "elasticityDamping"],
        "not_final_calibrated_material": True,
    }


def main() -> None:
    readback = apply_material()
    print(json.dumps(readback, indent=2))


if __name__ == "__main__":
    main()
