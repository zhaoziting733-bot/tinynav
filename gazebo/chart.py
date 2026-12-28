"""Plot only measured positions and the matching analytical references."""
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

ROOT = Path(__file__).resolve().parent
with (ROOT / "trials.csv").open() as stream:
    trials = list(csv.DictReader(stream))
with (ROOT / "positions.csv").open() as stream:
    positions = list(csv.DictReader(stream))

ink = "#102C40"
teal = "#007965"
orange = "#B55220"
gray = "#506477"
fig = plt.figure(figsize=(13.5, 6.8), facecolor="white")
fig.text(0.045, 0.925, "Path tracking in Gazebo", fontsize=25, color=ink, weight="bold")
fig.text(0.045, 0.866, "Five reference paths   /   Three paired runs per path   /   Four seconds per run",
         fontsize=13, color=gray)
left = fig.add_axes([0.170, 0.19, 0.345, 0.505])
right = fig.add_axes([0.615, 0.19, 0.342, 0.505])
fig.text(0.045, 0.768, "Mean position RMSE by scenario", fontsize=14, color=ink, weight="bold")
fig.text(0.592, 0.768, "Left turn with a 12 cm offset", fontsize=14, color=ink, weight="bold")
modes = ("Default", "Preview")
colors = (orange, teal)
groups = list(dict.fromkeys(t["scenario"] for t in trials))
for index, name in enumerate(groups):
    for shift, mode, color in zip((-0.17, 0.17), modes, colors, strict=True):
        values = [100 * float(t["rmse_m"]) for t in trials if t["scenario"] == name and t["mode"] == mode]
        assert len(values) == 3
        value = np.mean(values)
        y = index + shift
        left.barh(y, value, color=color, height=0.265)
        left.text(value + 0.38, y, f"{value:.1f}", fontsize=10.5, color=ink, va="center")
left.set(yticks=range(len(groups)), yticklabels=[name.replace("+ offset", "+ 12 cm") for name in groups],
         xlabel="Position RMSE (cm)", ylim=(4.55, -0.55), xlim=(0, 28), xticks=np.arange(0, 26, 5))
curve = [p for p in positions if p["scenario"] == "Left + offset"]
for mode, color in zip(modes, colors, strict=True):
    for run in ("1", "2", "3"):
        r = [p for p in curve if p["mode"] == mode and p["repeat"] == run]
        assert len(r) == 81
        x, y = np.array([[float(p["actual_x_m"]), float(p["actual_y_m"])] for p in r]).T
        right.plot(x, y, color=color, lw=2.35, alpha=0.77)
        right.scatter(x[-1], y[-1], s=32, color=color, zorder=4)
ref = [p for p in curve if p["mode"] == modes[0] and p["repeat"] == "1"]
right.plot([float(p["target_x_m"]) for p in ref], [float(p["target_y_m"]) for p in ref],
           color=ink, lw=1.7, ls=(0, (3, 3)))
right.set(xlabel="World x (m)", ylabel="World y (m)", xlim=(-0.1, 2.44), ylim=(-0.12, 1.77))
right.set_aspect("equal", adjustable="box")
for ax in (left, right):
    ax.set_axisbelow(True)
    ax.grid(axis="x" if ax == left else "both", color="#DCE4E9", lw=0.8)
    ax.tick_params(length=0, pad=6, labelsize=10.5, colors=ink)
    ax.spines[:].set_visible(False)
    ax.xaxis.labelpad = 7
    ax.yaxis.labelpad = 5
    ax.xaxis.label.set(color=gray, size=11)
    ax.yaxis.label.set(color=gray, size=11)
legend = [Line2D([], [], color=c, lw=4, label=m) for m, c in zip(modes, colors, strict=True)]
legend.append(Line2D([], [], color=ink, lw=1.7, ls="--", label="Reference"))
fig.legend(handles=legend, frameon=False, ncol=3, loc="upper right", bbox_to_anchor=(0.966, 0.974),
           labelcolor=ink, fontsize=11, columnspacing=1.5)
fig.text(0.045, 0.042, "TinyNav vehicle on a flat plane. Feedback uses simulator poses. No camera or visual SLAM.",
         fontsize=10.5, color=gray)
fig.savefig(ROOT / "comparison.png", dpi=136)
