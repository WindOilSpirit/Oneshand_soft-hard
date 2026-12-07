"""Export the dual-hemisphere SolidWorks assembly as tessellation and unit-density integrals."""
import argparse
import json
from math import atan2, degrees
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("assembly", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--progid", default="SldWorks.Application.33")
    args = parser.parse_args()
    path = args.assembly.resolve(strict=True)
    from pythoncom import VT_BYREF, VT_I4
    from win32com.client import VARIANT, dynamic

    def value(member):
        return member() if callable(member) and not isinstance(member, dynamic.CDispatch) else member

    app = dynamic.Dispatch(args.progid)
    doc = app.GetOpenDocumentByName(str(path))
    opened_here = doc is None
    if opened_here:
        error = VARIANT(VT_BYREF | VT_I4, 0)
        warning = VARIANT(VT_BYREF | VT_I4, 0)
        doc = app.OpenDoc6(str(path), 2, 1, "", error, warning)
        if doc is None:
            raise RuntimeError(f"SolidWorks could not open {path}: error {error.value}")
    try:
        if value(doc.GetSaveFlag):
            raise RuntimeError("Save the assembly before exporting")
        parts, instances = {}, {}
        for component in doc.GetComponents(True):
            part_path = Path(value(component.GetPathName)).resolve(strict=True)
            if part_path.parent != path.parent:
                raise RuntimeError(f"Component {component.Name2} is outside the assembly directory")
            part = part_path.stem
            if part not in parts:
                component_doc = value(component.GetModelDoc2)
                if component_doc is None or value(component_doc.GetSaveFlag):
                    raise RuntimeError(f"Resolve and save the component before exporting: {part}")
                component_doc._FlagAsMethod("GetTessTriangles", "GetTessNorms")
                points = component_doc.GetTessTriangles(True)
                normals = component_doc.GetTessNorms()
                if not points or len(points) % 9 or len(points) != len(normals):
                    raise RuntimeError(f"Missing tessellation for {part}")
                body, = component_doc.GetBodies2(0, True)
                body._FlagAsMethod("GetMassProperties")
                properties = body.GetMassProperties(1.0)
                if len(properties) != 12 or properties[3] <= 0:
                    raise RuntimeError(f"Missing solid mass properties for {part}")
                parts[part] = {"points": points, "normals": normals,
                               "mass_properties_at_unit_density": properties}
            instances[component.Name2] = {
                "part": part, "transform": value(value(component.Transform2).ArrayData),
            }
        if len(parts) != 9 or len(instances) != 12:
            raise RuntimeError("Unexpected part or instance count in the dual-hemisphere assembly")
        link, = (item["transform"] for item in instances.values()
                 if item["part"] == "Flat_Finger_With_Tip_Socket")
        angle = degrees(atan2(-link[2], link[0]))
        data = {"parts": parts, "instances": instances, "link_pose_deg": angle}
        with args.output.open("x", encoding="utf-8") as stream:
            json.dump(data, stream)
            stream.write("\n")
        print(args.output)
    finally:
        if opened_here:
            app.CloseDoc(value(doc.GetTitle))


if __name__ == "__main__":
    main()
