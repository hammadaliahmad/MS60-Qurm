"""Plot the simulated patrol: python3 sim/plot_track.py track.csv out.png"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

rows = list(csv.DictReader(open(sys.argv[1])))
out = sys.argv[2] if len(sys.argv) > 2 else "track.png"

MODE_COLOURS = {
    "PATROL": "#2a6fdb", "AVOID": "#e8590c", "VERIFY": "#c2255c", "GOTO": "#7048e8",
    "RETURNING": "#2b8a3e", "STUCK": "#000000", "CAPSIZED": "#f08c00", "LEAK_SOS": "#e03131",
    "PARKED": "#868e96", "HOLD": "#868e96",
}

fig, ax = plt.subplots(figsize=(13, 5.2), dpi=130)
for boat, marker in (("1", "-"), ("2", "-")):
    pts = [r for r in rows if r["boat"] == boat]
    for a, b in zip(pts, pts[1:]):
        ax.plot([float(a["x"]), float(b["x"])], [float(a["y"]), float(b["y"])], marker,
                color=MODE_COLOURS.get(a["mode"], "#adb5bd"), lw=1.4)
    ax.annotate(f"boat {boat} start", (float(pts[0]["x"]), float(pts[0]["y"])), fontsize=8,
                xytext=(0, -12), textcoords="offset points")

ax.add_patch(Circle((80, 50), 4, color="#343a40", alpha=0.25))
ax.annotate("oil slick (from 8 min)", (80, 54.5), fontsize=8, ha="center")
ax.add_patch(Circle((225, 0), 3, color="#37b24d", alpha=0.25))
ax.annotate("algae", (225, -5), fontsize=8, ha="center")
ax.add_patch(Circle((250, 41), 5, color="#a07040", alpha=0.25))
ax.annotate("8 cm mud bank", (250, 47.5), fontsize=8, ha="center")
ax.plot([40], [10.3], "kx")
ax.annotate("submerged root", (40, 7), fontsize=8, ha="center")
ax.plot([100], [50], "k^")
ax.annotate("low branch", (100, 52.5), fontsize=8, ha="center")
ax.plot([0], [0], "ks")
ax.annotate("gateway", (0, -4), fontsize=8, ha="center")

for m, c in MODE_COLOURS.items():
    if any(r["mode"] == m for r in rows):
        ax.plot([], [], color=c, lw=3, label=m)
ax.legend(loc="upper right", fontsize=7, ncol=2)
ax.set_aspect("equal")
ax.set_xlabel("east (m)")
ax.set_ylabel("north (m)")
ax.set_title("MS-60 firmware in simulation: two boats, 75 min, coloured by mode")
ax.grid(alpha=0.2)
fig.tight_layout()
fig.savefig(out)
print("wrote", out)
