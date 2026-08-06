#!/usr/bin/env python3
"""Lightweight Isaac Sim migration environment check."""

from __future__ import annotations

import importlib
import platform
import subprocess
import sys


def try_import(name: str):
    try:
        module = importlib.import_module(name)
        return True, module, None
    except Exception as exc:
        return False, None, f"{type(exc).__name__}: {exc}"


def command_output(cmd: list[str]) -> str:
    try:
        return subprocess.check_output(cmd, stderr=subprocess.STDOUT, text=True, timeout=10).strip()
    except Exception as exc:
        return f"unavailable ({type(exc).__name__}: {exc})"


def first_gpu_line() -> str:
    out = command_output(["nvidia-smi", "--query-gpu=name,driver_version,cuda_version", "--format=csv,noheader"])
    return out.splitlines()[0] if out else "unavailable"


def module_version(module) -> str:
    return str(getattr(module, "__version__", "<not set>"))


def main() -> int:
    print("========================")
    print("Environment Check")
    print("========================")
    print()
    print(f"Python: {sys.version.split()[0]} ({platform.python_implementation()})")
    print(f"Platform: {platform.platform()}")

    isaac_ok, isaac_mod, isaac_err = try_import("isaacsim")
    print(f"Isaac Sim: {module_version(isaac_mod) if isaac_ok else 'FAIL - ' + isaac_err}")

    kit_ok, kit_mod, kit_err = try_import("omni.kit.app")
    kit_version = "unknown"
    if kit_ok:
        try:
            app = kit_mod.get_app()
            kit_version = str(app.get_build_version()) if app else "module import PASS, app not initialized"
        except Exception as exc:
            kit_version = f"module import PASS, version unavailable ({type(exc).__name__}: {exc})"
    else:
        kit_version = f"FAIL - {kit_err}"
    print(f"Kit: {kit_version}")

    omni_ok, _, omni_err = try_import("omni")
    print(f"Omniverse/omni: {'PASS' if omni_ok else 'FAIL - ' + omni_err}")
    print(f"CUDA/GPU: {first_gpu_line()}")
    print()

    pxr_ok, _, pxr_err = try_import("pxr")
    omni_isaac_ok, _, omni_isaac_err = try_import("omni.isaac")
    print(f"pxr: {'PASS' if pxr_ok else 'FAIL - ' + pxr_err}")
    print(f"omni.isaac: {'PASS' if omni_isaac_ok else 'FAIL - ' + omni_isaac_err}")
    print()

    if not pxr_ok:
        print("Next step: run this script with the Python bundled with Isaac Sim, or activate the Isaac Sim conda/pip environment.")
    if not isaac_ok:
        print("Next step: verify Isaac Sim is installed and its Python packages are visible to this interpreter.")
    if not omni_isaac_ok:
        print("Note: newer Isaac Sim distributions may expose APIs under the isaacsim namespace instead of omni.isaac.")

    return 0 if pxr_ok and (isaac_ok or omni_ok) else 1


if __name__ == "__main__":
    raise SystemExit(main())
