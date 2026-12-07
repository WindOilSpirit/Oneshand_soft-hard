"""Plot target and measured normal force against time for each group."""
import argparse
from math import ceil
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.ticker import MultipleLocator

from oneshand.recording import read_episode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    groups = ("R", "S0")
    episodes = {group: read_episode(args.directory / group / "episode.jsonl") for group in groups}
    task = episodes["R"][0]["task"]
    assert task == episodes["S0"][0]["task"]
    duration = task["control_steps"] / task["control_hz"]
    is_sine = "sinusoid" in task
    profile = "sine" if is_sine else "piecewise"
    y_step = .2 if is_sine else .5
    peak = max(
        max(row["truth"]["normal_force_n"], row["signals"]["target_force_n"])
        for episode in episodes.values() for row in episode if row["kind"] == "physics"
    )
    y_limit = y_step * ceil((peak + .04) / y_step) + .01
    font_path = Path("C:/Windows/Fonts/msyh.ttc")
    use_chinese = font_path.is_file()
    if use_chinese:
        font_manager.fontManager.addfont(font_path)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=font_path).get_name()

    def caption(chinese, english):
        return chinese if use_chinese else english

    fig, axes = plt.subplots(2, 1, figsize=(11, 6.1), sharex=True, sharey=True,
                             layout="constrained")
    heading = caption("正弦法向力跟踪", "Sinusoidal normal-force tracking") if is_sine else caption(
        "分段目标法向力跟踪", "Piecewise normal-force tracking"
    )
    titles = (caption("R  刚性", "R · rigid"), caption("S0  线弹性柔性", "S0 · linear elastic"))
    fig.suptitle(heading, fontsize=19, fontweight="bold")
    fig.supxlabel(caption("仿真时间 (s)", "Simulation time (s)"), fontsize=12)
    fig.supylabel(caption("法向力 (N)", "Normal force (N)"), fontsize=12)
    for ax, group, title, color in zip(
        axes, groups, titles, ("#1666a8", "#c64b19")
    ):
        rows = episodes[group]
        assert rows[-1]["kind"] == "end" and rows[-1]["time_s"] == duration
        trace = [row for row in rows if row["kind"] in {"reset", "physics"}]
        assert len(trace) == round(task["physics_hz"] * duration) + 1
        times = [row["time_s"] for row in trace]
        target = [row["signals"]["target_force_n"] for row in trace]
        actual = [row["truth"]["normal_force_n"] for row in trace]
        ramp = task["evaluation_start_s"]
        ax.axvspan(0, ramp, color="#cbd5e1", alpha=.30, lw=0)
        ax.axvline(ramp, color="#94a3b8", lw=.8)
        ax.plot(times, actual, color=color, lw=2, label=caption("实际力", "Actual"))
        ax.plot(times, target, color="#1f2937", lw=1.35, linestyle=(0, (5, 3)),
                label=caption("目标力", "Target"))
        ax.set_title(title, loc="left", fontsize=13, fontweight="bold")
        phase = caption("建立接触", "Contact ramp") if is_sine else caption("评估前", "Before evaluation")
        ax.text(ramp / 2, .84, phase, transform=ax.get_xaxis_transform(),
                ha="center", va="top", color="#475569", fontsize=9)
        ax.set(xlim=(0, duration), ylim=(0, y_limit))
        ax.xaxis.set_major_locator(MultipleLocator(1 if is_sine else .5))
        ax.yaxis.set_major_locator(MultipleLocator(y_step))
        ax.grid(axis="y", alpha=.24)
        ax.spines[["top", "right"]].set_visible(False)
        handles, labels = ax.get_legend_handles_labels()
        ax.legend(handles[::-1], labels[::-1], ncol=2, loc="lower right",
                  frameon=False, fontsize=9)
    fig.savefig(args.directory / f"{profile}-force-vs-time-by-group.png",
                dpi=190, facecolor="white")


if __name__ == "__main__":
    main()
