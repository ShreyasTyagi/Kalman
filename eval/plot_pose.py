#!/usr/bin/env python3
"""Line plots of Frontnet pose log (x, y, z, phi) vs sample index."""

import pandas as pd
import matplotlib.pyplot as plt

CSV = "/home/shreyastyagi/Desktop/(2,0.5).csv"          # path to your log
OUT = "pose_axes.png"

df = pd.read_csv(CSV)
n = range(len(df))

cols = [
    ("track.inf_x", "x  [m]",          "#2563eb"),
    ("track.inf_y", "y  [m]",          "#059669"),
    ("track.inf_z", "z  [m]",          "#d97706"),
    ("track.phi",   r"$\phi$  [rad]",  "#dc2626"),
]

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 11,
    "axes.edgecolor": "#444444",
    "axes.linewidth": 0.8,
})

# ---- stacked panels -------------------------------------------------------
fig, axes = plt.subplots(len(cols), 1, figsize=(10, 8.5), sharex=True)
for ax, (c, lab, color) in zip(axes, cols):
    ax.plot(n, df[c], color=color, lw=1.3)
    ax.set_ylabel(lab)
    ax.grid(True, ls="--", lw=0.5, alpha=0.45)
    ax.margins(x=0.005)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

axes[-1].set_xlabel("Sample")
fig.align_ylabels(axes)
fig.tight_layout(h_pad=0.9)
fig.savefig(OUT, dpi=200, bbox_inches="tight", facecolor="white")

# ---- single overlay -------------------------------------------------------
fig2, ax = plt.subplots(figsize=(10, 4.5))
for c, lab, color in cols:
    ax.plot(n, df[c], color=color, lw=1.2, label=lab.split()[0])
ax.set_xlabel("Sample")
ax.set_ylabel("Value")
ax.grid(True, ls="--", lw=0.5, alpha=0.45)
ax.margins(x=0.005)
ax.spines["top"].set_visible(False)
ax.spines["right"].set_visible(False)
ax.legend(frameon=False, ncol=len(cols), loc="upper right")
fig2.tight_layout()
fig2.savefig("pose_combined.png", dpi=200, bbox_inches="tight", facecolor="white")

plt.show()
