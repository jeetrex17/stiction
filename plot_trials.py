"""Draw the random trials:  python plot_trials.py   reads runs/trials_*.json, writes docs/trials.png and results/trials.json"""
import json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import design as d

PANELS = [("trapezoid", 1.0), ("trapezoid", 1.2), ("trapezoid", 1.4), ("scurve", 1.2), ("scurve", 1.4), ("quintic", 1.4)]
NAMES = {"trapezoid": "Trapezoid", "scurve": "S-curve", "quintic": "Quintic"}
INK, SOFT, GRID = "#191919", "#666666", "#e4e4e4"
plt.rcParams.update({"font.size": 11, "text.color": INK, "axes.labelcolor": SOFT, "xtick.color": SOFT, "ytick.color": SOFT})

fig, axes = plt.subplots(2, 3, figsize=(12, 7.6), sharex=True, sharey=True, facecolor="white")
summary = {}
for ax, (profile, time) in zip(axes.flat, PANELS):
    run = json.load(open(f"runs/trials_{profile}_T{time:g}_dt0.0005.json"))
    cases = run.pop("cases")
    summary[f"{profile} {time:g} s"] = run
    for good, colour, mark, size, label in ((True, "#257de0", "o", 26, "Placed"), (False, "#dc3c3d", "X", 60, "Failed")):
        some = [c for c in cases if (c["outcome"] == "placed") == good]
        ax.scatter([c["friction"] for c in some], [max(c["place_error_mm"], .1) for c in some],
                   s=size, c=colour, marker=mark, edgecolors="white", linewidths=.7, label=label, zorder=3)
    ax.axhline(d.PLACE_TOLERANCE * 1000, color=SOFT, lw=1)
    slips = run["planned_peak"] / d.G
    ax.axvline(slips, color=SOFT, lw=1, ls=(0, (4, 3)))
    ax.set_title(f"{NAMES[profile]}, {time:.1f} s: {run['failed']} of {run['transfers']} failed", loc="left", fontsize=12, color=INK)
    ax.set_yscale("log")
    ax.set_ylim(.085, 150)
    ax.set_xlim(.14, .41)
    ax.set_yticks([.1, 1, 10, 100], ["0.1", "1", "10", "100"])
    ax.minorticks_off()
    ax.grid(axis="y", color=GRID, lw=.8)
    ax.tick_params(length=0)
    ax.spines[:].set_visible(False)
axes[0, 0].text(.405, 6, "5 mm limit", ha="right", color=SOFT, fontsize=10)
axes[0, 0].text(axes[0, 0].lines[1].get_xdata()[0] + .004, 60, "left of this line, the plan\nalone makes it slide", color=SOFT, fontsize=10, va="center")
for ax in axes[1]:
    ax.set_xlabel("Friction coefficient")
for ax in axes[:, 0]:
    ax.set_ylabel("Landing error, mm")
handles, labels = max((ax.get_legend_handles_labels() for ax in axes.flat), key=lambda pair: len(pair[0]))
fig.legend(handles, labels, loc="upper right", ncols=2, frameon=False, bbox_to_anchor=(.99, .995))
fig.text(.012, .972, "300 random transfers for each motion, with the same draws every time", fontsize=14, color=INK, va="center")
fig.tight_layout(rect=(0, 0, 1, .945))
fig.savefig("docs/trials.png", dpi=130)
json.dump(summary, open("results/trials.json", "w"), indent=1)
