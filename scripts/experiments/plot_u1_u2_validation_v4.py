#!/usr/bin/env python3
"""Plot v4 U1/U2 validation summaries."""

from __future__ import annotations

import json
from pathlib import Path
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

PROJECT = Path(os.environ.get("HYBRID_FINGER_SIM_ROOT", next((p for p in Path(__file__).resolve().parents if (p / "README.md").exists() or (p / "README_zh.md").exists()), Path(__file__).resolve().parents[1]))).resolve()
ROOT = PROJECT / "results/validated/unit_timing_v4"
PLOTS = ROOT / "plots"


def main():
    PLOTS.mkdir(parents=True, exist_ok=True)
    data = json.loads((ROOT / "u1_u2_validation.json").read_text())
    labels = ["volume", "mass"]
    errs = [data["T0_geometry_volume"]["relative_error"], data["T1_mass"]["relative_error"]]
    plt.figure(figsize=(5, 3.2), dpi=160)
    plt.bar(labels, errs, color=["#2f6f6d", "#94683f"])
    plt.axhline(0.01, color="black", linewidth=1.0, linestyle="--", label="1% gate")
    plt.ylabel("relative error")
    plt.grid(True, axis="y", alpha=0.3)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(PLOTS / "u1_u2_volume_mass_error.png")
    plt.close()
    print(PLOTS)


if __name__ == "__main__":
    main()
