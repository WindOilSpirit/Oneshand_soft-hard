#!/usr/bin/env python3
"""Check whether a USD file opens and whether external dependencies resolve."""

from __future__ import annotations

import argparse
import os
from pathlib import Path


def existing_path(asset: str, base: Path) -> bool:
    if not asset:
        return True
    if asset.startswith("anon:"):
        return True
    p = Path(asset)
    if p.is_absolute():
        return p.exists()
    return (base / p).exists() or p.exists()


def main() -> int:
    parser = argparse.ArgumentParser(description="Check USD open status and dependencies without modifying the file.")
    parser.add_argument("usd", help="USD file to check")
    args = parser.parse_args()

    usd_path = Path(args.usd).expanduser().resolve()
    project_root = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", Path.cwd())).resolve()

    try:
        from pxr import Sdf, Usd, UsdShade, UsdUtils
    except Exception as exc:
        print("FAIL: pxr is not importable.")
        print(f"Reason: {type(exc).__name__}: {exc}")
        print("Run this tool with Isaac Sim Python or an environment that includes USD Python bindings.")
        return 1

    if not usd_path.exists():
        print(f"FAIL: USD file does not exist: {usd_path}")
        return 1

    stage = Usd.Stage.Open(str(usd_path))
    if not stage:
        print(f"FAIL: USD cannot be opened: {usd_path}")
        return 1

    missing: list[str] = []
    references: list[str] = []
    payloads: list[str] = []
    materials: list[str] = []
    textures: list[str] = []

    try:
        layers, assets, unresolved = UsdUtils.ComputeAllDependencies(str(usd_path))
        for layer in layers:
            ident = getattr(layer, "identifier", "")
            if ident:
                references.append(str(ident))
        for asset in assets:
            asset_s = str(asset)
            if asset_s and not existing_path(asset_s, usd_path.parent) and not existing_path(asset_s, project_root):
                missing.append(asset_s)
        for item in unresolved:
            missing.append(str(item))
    except Exception as exc:
        missing.append(f"dependency scan failed: {type(exc).__name__}: {exc}")

    for prim in stage.Traverse():
        refs = prim.GetMetadata("references")
        if refs:
            for ref in refs.GetAddedOrExplicitItems():
                asset = getattr(ref, "assetPath", "")
                if asset:
                    references.append(asset)
                    if not existing_path(asset, usd_path.parent) and not existing_path(asset, project_root):
                        missing.append(asset)
        pls = prim.GetMetadata("payload")
        if pls:
            for payload in pls.GetAddedOrExplicitItems():
                asset = getattr(payload, "assetPath", "")
                if asset:
                    payloads.append(asset)
                    if not existing_path(asset, usd_path.parent) and not existing_path(asset, project_root):
                        missing.append(asset)
        if prim.IsA(UsdShade.Material):
            materials.append(str(prim.GetPath()))
        for attr in prim.GetAttributes():
            try:
                if attr.GetTypeName() == Sdf.ValueTypeNames.Asset:
                    value = attr.Get()
                    if value:
                        asset = str(value.resolvedPath or value.path)
                        textures.append(asset)
                        if not existing_path(asset, usd_path.parent) and not existing_path(asset, project_root):
                            missing.append(asset)
            except Exception:
                continue

    print(f"USD: {usd_path}")
    print("Open: PASS")
    print(f"References/layers: {len(set(references))}")
    print(f"Payloads: {len(set(payloads))}")
    print(f"Materials: {len(set(materials))}")
    print(f"Textures/assets: {len(set(textures))}")

    unique_missing = sorted(set(missing))
    if unique_missing:
        print("Missing dependency:")
        for item in unique_missing:
            print(f"- {item}")
        return 1

    print("PASS: no missing dependency found.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
