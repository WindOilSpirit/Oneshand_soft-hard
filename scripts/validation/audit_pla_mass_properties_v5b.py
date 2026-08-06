#!/usr/bin/env python3
"""Summarize v5b PLA rigid and coupon validation results."""

from __future__ import annotations

import json
from pathlib import Path
import os

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
ROOT = PROJECT / "results/runtime_validation_v5b"
PLA = ROOT / "pla_mass_properties"
COUPON = ROOT / "coupon_impact"


def read(path: Path, default=None):
    if not path.exists():
        return default
    return path.read_text()


def main():
    ROOT.mkdir(parents=True, exist_ok=True)
    gravity = json.loads(read(ROOT / "gravity_readback.json", "{}"))
    lines = [
        "# v5b Audit",
        "",
        f"- gravityMagnitude: `{gravity.get('gravityMagnitude', 'unavailable')}`",
        f"- PLA density stage: `{gravity.get('pla_density', {}).get('density_stage', 'unavailable')}`",
        f"- PLA mass report: `{PLA / 'final_report.md'}`",
        f"- Coupon report: `{COUPON / 'final_report.md'}`",
        "- Full finger silicone contact, attachment, ping-pong, theta2 formal bending, and rendering were not run.",
    ]
    (ROOT / "final_report.md").write_text("\n".join(lines) + "\n")
    print(json.dumps({"status": "completed", "final_report": str(ROOT / "final_report.md")}, indent=2))


if __name__ == "__main__":
    main()
