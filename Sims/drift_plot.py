#!/usr/bin/env python3
"""Position drift of a still receiver against the number of satellites in the fix.

Each run's own median position is taken as the truth (the antenna is assumed to have
stayed put during a run, though it may have moved a little between runs). Reads the
fixes.csv that log_board.py writes.

    python3 drift_plot.py RUN_DIR [RUN_DIR ...] [--out PATH] [--no-show]

Top: horizontal error over time, one panel per run, each fix coloured by satellites used.
Bottom: horizontal and vertical error by satellites used, all runs pooled.
"""
import argparse, csv, math, os, statistics as st

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import BoundaryNorm, ListedColormap

TEXT, TEXT2, GRID = "#191919", "#666666", "#e7e7e7"
BLUE = "#257de0"
# sequential blue, light -> dark (fewer -> more satellites)
SEQ = ["#84b9f3", "#6aabf1", "#519ced", "#338ced", "#257de0", "#2370cd", "#1b64be", "#1757ac", "#0f4a96", "#0e3d7e"]
R_EARTH = 6371000.0


def load(run):
    rows = [r for r in csv.DictReader(open(os.path.join(run, "fixes.csv")))
            if r["quality"] not in ("", "0") and r["lat"] and r["alt_m"]]
    t = np.array([float(r["t_s"]) for r in rows])
    lat = np.array([float(r["lat"]) for r in rows])
    lon = np.array([float(r["lon"]) for r in rows])
    alt = np.array([float(r["alt_m"]) for r in rows])
    sats = np.array([int(r["sats"]) for r in rows])
    lat0, lon0, alt0 = st.median(lat), st.median(lon), st.median(alt)
    dn = np.radians(lat - lat0) * R_EARTH
    de = np.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
    return dict(name=os.path.basename(os.path.normpath(run)), t=(t - t[0]) / 60.0,
                horiz=np.hypot(dn, de), vert=alt - alt0, sats=sats)


def style(ax):
    ax.set_facecolor("white")
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=TEXT2, labelsize=8, length=0)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)


def by_sats(ax, runs, key, label):
    pooled = {}
    for r in runs:
        for s, v in zip(r["sats"], r[key]):
            pooled.setdefault(int(s), []).append(abs(v) if key == "vert" else v)
    ks = sorted(pooled)
    data = [pooled[k] for k in ks]
    bp = ax.boxplot(data, positions=ks, widths=0.6, whis=(5, 95), showfliers=False, patch_artist=True,
                    medianprops=dict(color=TEXT, linewidth=1.5), whiskerprops=dict(color=TEXT2),
                    capprops=dict(color=TEXT2), boxprops=dict(edgecolor=BLUE, linewidth=1))
    for b in bp["boxes"]:
        b.set_facecolor("#cce3fd")
    top = max(np.percentile(d, 95) for d in data)
    for k, d in zip(ks, data):
        ax.text(k, top * 1.06, f"n={len(d)}", ha="center", va="bottom", fontsize=7, color=TEXT2)
        ax.text(k + 0.34, np.median(d), f"{np.median(d):.0f}", ha="left", va="center", fontsize=7, color=TEXT)
    ax.set_ylim(0, top * 1.18)
    ax.set_xticks(ks)
    ax.set_xlabel("satellites used in the fix", color=TEXT2, fontsize=9)
    ax.set_ylabel(label, color=TEXT2, fontsize=9)
    style(ax)
    ax.grid(False, axis="x")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--out")
    ap.add_argument("--no-show", action="store_true")
    a = ap.parse_args()
    runs = [load(r) for r in a.runs]
    if a.no_show:
        plt.switch_backend("Agg")

    smin = min(r["sats"].min() for r in runs)
    smax = max(r["sats"].max() for r in runs)
    levels = list(range(smin, smax + 1))
    cmap = ListedColormap([SEQ[round(i * (len(SEQ) - 1) / max(1, len(levels) - 1))] for i in range(len(levels))])
    norm = BoundaryNorm([l - 0.5 for l in levels] + [levels[-1] + 0.5], cmap.N)

    n = len(runs)
    cols = 3
    rows_top = math.ceil(n / cols)
    fig = plt.figure(figsize=(12, 3.0 * rows_top + 4.2), facecolor="white")
    gs = fig.add_gridspec(rows_top + 1, cols * 2, height_ratios=[1] * rows_top + [1.35], hspace=0.55, wspace=0.9)
    ymax = max(np.percentile(r["horiz"], 99) for r in runs) * 1.1
    top_axes = []
    for i, r in enumerate(runs):
        ax = fig.add_subplot(gs[i // cols, 2 * (i % cols):2 * (i % cols) + 2])
        top_axes.append(ax)
        ax.plot(r["t"], r["horiz"], color=GRID, linewidth=1, zorder=1)
        sc = ax.scatter(r["t"], r["horiz"], c=r["sats"], cmap=cmap, norm=norm, s=9, linewidths=0, zorder=2)
        ax.set_ylim(0, ymax)
        style(ax)
        hh = r["name"][9:11] + ":" + r["name"][11:13]
        ax.set_title(f"{hh}   median {np.median(r['horiz']):.0f} m, 95% {np.percentile(r['horiz'], 95):.0f} m",
                     fontsize=9, color=TEXT, loc="left")
        if i % cols == 0:
            ax.set_ylabel("horizontal error (m)", color=TEXT2, fontsize=9)
        if i // cols == rows_top - 1:
            ax.set_xlabel("minutes since first fix", color=TEXT2, fontsize=9)
    cb = fig.colorbar(sc, ax=top_axes, ticks=levels, fraction=0.02, pad=0.015, location="right")
    cb.set_label("satellites used", color=TEXT2, fontsize=9)
    cb.ax.tick_params(colors=TEXT2, labelsize=8, length=0)
    cb.outline.set_visible(False)

    by_sats(fig.add_subplot(gs[rows_top, 0:3]), runs, "horiz", "horizontal error (m)")
    by_sats(fig.add_subplot(gs[rows_top, 3:6]), runs, "vert", "vertical error, absolute (m)")
    fig.suptitle("Position drift of a still receiver vs satellites in the fix "
                 "(error from each run's median position; boxes: middle 50%, whiskers 5-95%)",
                 x=0.02, ha="left", fontsize=11, color=TEXT)

    out = a.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs", "drift_vs_sats.png")
    fig.savefig(out, dpi=130, bbox_inches="tight")
    print(f"plot: {out}")
    if not a.no_show:
        plt.show()


if __name__ == "__main__":
    main()
