#!/usr/bin/env python3
"""Audit Isaac Sim, Kit, PhysX, and deformable API versions for contact exploration."""

from __future__ import annotations

import json
import os
import platform
import traceback
import sys
from pathlib import Path

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ACCEPT_EULA", "Y")
os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")

from isaacsim import SimulationApp

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
OUT = PROJECT / "results/contact_exploration/version_audit.json"


def dict_like_get(obj, key, default=None):
    if obj is None:
        return default
    if isinstance(obj, dict):
        return obj.get(key, default)
    try:
        return obj.get(key, default)
    except TypeError:
        try:
            return obj.get(key)
        except Exception:
            return default
    except Exception:
        return default


def ext_record(ext_mgr, ext_id: str) -> dict:
    try:
        info = ext_mgr.get_extension_dict(ext_id) or {}
    except Exception as exc:
        return {"id": ext_id, "enabled": True, "query_error": str(exc)}
    pkg = dict_like_get(info, "package", {})
    return {
        "id": ext_id,
        "name": dict_like_get(pkg, "name") or dict_like_get(info, "name") or str(ext_id).split("-")[0],
        "version": dict_like_get(pkg, "version") or dict_like_get(info, "version"),
        "path": dict_like_get(info, "path"),
        "enabled": True,
    }


def main() -> None:
    app = SimulationApp({"headless": True})
    try:
        import carb
        import omni.kit.app
        import omni.physx
        from isaacsim.core.simulation_manager import SimulationManager

        kit_app = omni.kit.app.get_app()
        ext_mgr = kit_app.get_extension_manager()
        enabled = []
        if hasattr(ext_mgr, "get_enabled_extension_id_list"):
            enabled = list(ext_mgr.get_enabled_extension_id_list())
        elif hasattr(ext_mgr, "get_extensions"):
            for ext in ext_mgr.get_extensions():
                ext_id = ext.get("id") if isinstance(ext, dict) else None
                if not ext_id:
                    continue
                try:
                    is_enabled = ext_mgr.is_extension_enabled(ext_id)
                except Exception:
                    is_enabled = bool(ext.get("enabled")) if isinstance(ext, dict) else False
                if is_enabled:
                    enabled.append(ext_id)
        elif hasattr(ext_mgr, "get_enabled_extension_id"):
            idx = 0
            while True:
                try:
                    ext_id = ext_mgr.get_enabled_extension_id(idx)
                except Exception:
                    break
                if not ext_id:
                    break
                enabled.append(ext_id)
                idx += 1
        interesting_names = (
            "omni.physx",
            "omni.physics",
            "omni.usdphysics",
            "omni.physx.gpu",
            "omni.physx.tensors",
            "isaacsim.core.experimental",
            "isaacsim.core.experimental.prims",
            "isaacsim.core.api",
            "isaacsim.core.prims",
        )
        interesting = [
            ext_record(ext_mgr, ext_id)
            for ext_id in enabled
            if any(name in ext_id for name in interesting_names) or "deform" in ext_id.lower()
        ]
        isaac_app_extensions = [
            ext_record(ext_mgr, ext_id)
            for ext_id in enabled
            if ext_id.startswith("isaacsim.exp.base") or ext_id.startswith("isaacsim.app")
        ]

        settings = carb.settings.get_settings()
        physics_backend = {
            "SimulationManager_backend": None,
            "SimulationManager_device": None,
            "physics_cuda_device_setting": settings.get("/physics/cudaDevice"),
            "physx_gpu_enabled_setting": settings.get("/physics/physxDispatcher"),
        }
        for name, getter in (
            ("SimulationManager_backend", getattr(SimulationManager, "get_backend", None)),
            ("SimulationManager_device", getattr(SimulationManager, "get_device", None)),
        ):
            if getter:
                try:
                    physics_backend[name] = getter()
                except Exception as exc:
                    physics_backend[name] = f"unavailable: {exc}"

        api_check = {
            "uses_new_experimental_DeformablePrim_API": True,
            "new_api_import": "from isaacsim.core.experimental.prims import DeformablePrim",
            "legacy_core_deformable_api_used_by_current_script": False,
            "legacy_core_deformable_api_note": "Current run script imports DeformablePrim from isaacsim.core.experimental.prims, not an old isaacsim.core deformable wrapper.",
        }
        try:
            from isaacsim.core.experimental.prims import DeformablePrim  # noqa: F401

            api_check["new_api_import_available"] = True
        except Exception as exc:
            api_check["new_api_import_available"] = False
            api_check["new_api_import_error"] = str(exc)

        try:
            import isaacsim

            isaac_version = getattr(isaacsim, "__version__", None)
        except Exception as exc:
            isaac_version = f"unavailable: {exc}"
        if not isaac_version:
            for rec in isaac_app_extensions:
                version = rec.get("version")
                if version:
                    isaac_version = version
                    break

        audit = {
            "isaac_sim_version": isaac_version,
            "kit_version": {
                "build_version": getattr(kit_app, "get_build_version", lambda: None)(),
                "kit_version": getattr(kit_app, "get_kit_version", lambda: None)(),
            },
            "omni_physx_module": {
                "module_file": getattr(omni.physx, "__file__", None),
                "module_version": getattr(omni.physx, "__version__", None),
            },
            "enabled_isaac_app_extensions": isaac_app_extensions,
            "enabled_physics_and_deformable_extensions": interesting,
            "physics_backend": physics_backend,
            "gpu_dynamics": {
                "required_by_project_config": True,
                "current_stage_attribute_checked_in_topology_audit": True,
            },
            "deformable_api_usage": api_check,
            "system": {
                "python": platform.python_version(),
                "platform": platform.platform(),
            },
        }
        OUT.parent.mkdir(parents=True, exist_ok=True)
        OUT.write_text(json.dumps(audit, indent=2, default=str))
        print(OUT)
    except Exception as exc:
        OUT.parent.mkdir(parents=True, exist_ok=True)
        OUT.write_text(json.dumps({"status": "failed", "error": str(exc), "traceback": traceback.format_exc()}, indent=2))
        print(OUT)
    finally:
        app.close()


if __name__ == "__main__":
    main()
