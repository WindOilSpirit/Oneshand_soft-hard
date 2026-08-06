#!/usr/bin/env python3
from pathlib import Path
import os

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade

GEOM_USD = Path(str(PROJECT / "assets/hybrid_finger/usd/soft_hard_geometry.usd"))
VIS_USD = Path(str(PROJECT / "assets/hybrid_finger/usd/soft_hard_visual.usd"))

ROOT = "/World/soft_hard_geometry"
HARD_XFORMS = [
    f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part51_f9",  # base
    f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part41_f9",  # part4
    f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part31_f9",  # part3
    f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part21_f9",  # part2
    f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__part1_A1_eC",  # part1
]
SILICONE_XFORM = f"{ROOT}/soft_hard_geometry/tn__aaa0ab9/tn__silicone_sheath1_aO"


def make_preview_material(stage, path, color, opacity):
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opacity))
    shader.CreateInput("useSpecularWorkflow", Sdf.ValueTypeNames.Int).Set(0)
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.55)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def iter_meshes(prim):
    if prim.GetTypeName() == "Mesh":
        yield prim
    for child in prim.GetChildren():
        yield from iter_meshes(child)


def bind_material(stage, prim_path, material, color, opacity):
    prim = stage.GetPrimAtPath(prim_path)
    if not prim:
        raise RuntimeError(f"Missing prim for material binding: {prim_path}")
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
    for mesh_prim in iter_meshes(prim):
        # CAD import authored white material bindings on the Mesh prims. Bind
        # directly here so the visual check colors override those references.
        UsdShade.MaterialBindingAPI.Apply(mesh_prim).Bind(material)
        gprim = UsdGeom.Gprim(mesh_prim)
        gprim.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        gprim.CreateDisplayOpacityAttr([float(opacity)])


def main():
    if not GEOM_USD.exists():
        raise FileNotFoundError(GEOM_USD)

    VIS_USD.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(VIS_USD))
    UsdGeom.SetStageMetersPerUnit(stage, 0.001)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)

    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    model = UsdGeom.Xform.Define(stage, ROOT)
    model.AddRotateXOp().Set(90.0)
    model.AddRotateYOp().Set(180.0)
    model.GetPrim().GetReferences().AddReference(str(GEOM_USD), "/soft_hard_geometry")

    looks = UsdGeom.Scope.Define(stage, "/World/Looks")
    hard_color = (0.02, 0.16, 0.85)
    silicone_color = (0.65, 0.95, 1.00)
    silicone_opacity = 0.035
    hard_mat = make_preview_material(stage, "/World/Looks/hard_parts_blue", hard_color, 1.0)
    silicone_mat = make_preview_material(stage, "/World/Looks/silicone_translucent_cyan", silicone_color, silicone_opacity)

    for path in HARD_XFORMS:
        bind_material(stage, path, hard_mat, hard_color, 1.0)
    bind_material(stage, SILICONE_XFORM, silicone_mat, silicone_color, silicone_opacity)

    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(420)
    dome.CreateExposureAttr(0.2)
    dome.CreateColorAttr(Gf.Vec3f(1.0, 1.0, 1.0))

    key = UsdLux.DistantLight.Define(stage, "/World/KeyLight")
    key.CreateIntensityAttr(4600)
    key.CreateAngleAttr(0.45)
    key.AddRotateXYZOp().Set(Gf.Vec3f(-40, 35, 0))

    fill = UsdLux.DistantLight.Define(stage, "/World/FillLight")
    fill.CreateIntensityAttr(1700)
    fill.CreateAngleAttr(0.7)
    fill.AddRotateXYZOp().Set(Gf.Vec3f(-20, -55, 0))

    rim = UsdLux.DistantLight.Define(stage, "/World/RimLight")
    rim.CreateIntensityAttr(2600)
    rim.CreateAngleAttr(0.35)
    rim.AddRotateXYZOp().Set(Gf.Vec3f(55, 160, 0))

    stage.GetRootLayer().Save()
    print(str(VIS_USD))


if __name__ == "__main__":
    main()
