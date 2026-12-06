#!/usr/bin/env python3
"""IF-filter test for Galileo: log the board's NMEA through three filter phases and plot
how many GPS / Galileo satellites were tracked and used, and their C/N0.

Phases (edit PHASES below): 5 min default 2.5 MHz -> 2 min 4.2 MHz -> 2 min 2.5 MHz again
(the repeat shows whether a change came from the filter or from the sky moving on).
The MAX2769 has no usable wider setting for this 4.092 MHz IF (see Docs/max2769.md).

    python3 galileo_test.py [port] [--no-show] [--quick 0.05]
    python3 galileo_test.py --plot RUN_DIR     (re-draw a run's plot from its CSVs)

Writes Sims/runs/<date_time>_galtest/: log.txt, status.csv, cn0.csv, summary.txt, plot.png
"""
import argparse, csv, datetime, os, sys, time
from collections import defaultdict
import serial  # pip install pyserial

PHASES = [  # (label, command, seconds)
    ("2.5 MHz (default)", "lna 2", 300),
    ("4.2 MHz", "rf 0 A293D73", 120),
    ("2.5 MHz again", "lna 2", 120),
]
GPS_C, GAL_C = "#257de0", "#f47230"          # categorical slots 1, 2
TEXT, TEXT2, GRID = "#191919", "#666666", "#e7e7e7"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="/dev/ttyACM0")
    ap.add_argument("--no-show", action="store_true")
    ap.add_argument("--quick", type=float, default=1.0,
                    help="scale the phase lengths (e.g. 0.05 for a bench check)")
    ap.add_argument("--plot", metavar="RUN_DIR", help="only re-draw the plot of a finished run")
    a = ap.parse_args()
    if a.plot:
        status, cn0s, ends = load_run(a.plot)
        plot(a.plot, status, cn0s, ends, not a.no_show)
        return
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, "runs", datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + "_galtest")
    os.makedirs(out)
    log = open(os.path.join(out, "log.txt"), "w", buffering=1)
    st_f = open(os.path.join(out, "status.csv"), "w", newline="", buffering=1)
    cn_f = open(os.path.join(out, "cn0.csv"), "w", newline="", buffering=1)
    st, cn = csv.writer(st_f), csv.writer(cn_f)
    st.writerow(["t_s", "phase", "gps_tracked", "gps_eph", "gps_used", "gal_tracked", "gal_eph", "gal_used", "fix"])
    cn.writerow(["t_s", "phase", "system", "prn", "cn0"])
    s = serial.Serial(a.port, timeout=0.3)
    try:
        s.dtr = True                           # the board only talks once DTR is up
    except OSError:
        pass                                   # (not a real serial port: e.g. a test pty)
    time.sleep(0.5)
    t0 = time.time()
    status, cn0s = [], []                      # (t, phase, counts...), (t, phase, sys, prn, cn0)
    gsv = {"GP": [], "GA": []}
    fix = 0
    ends = []
    t_end = 0
    for i, (_, _, secs) in enumerate(PHASES):
        t_end += secs * a.quick
        ends.append(t_end)
    print(f"logging to {out}\n{ends[-1] / 60:.1f} min total; Ctrl-C to stop early")
    phase, buf, last_print = -1, b"", 0
    try:
        while True:
            t = time.time() - t0
            want = next((i for i, e in enumerate(ends) if t < e), None)
            if want is None:
                break
            if want != phase:
                phase = want
                s.write((PHASES[phase][1] + "\r").encode())
                log.write(f"{t:8.2f}  # >>> {PHASES[phase][1]}\n")
                print(f"\n== {t:5.0f} s  phase {phase + 1}: {PHASES[phase][0]}  ({PHASES[phase][1]})")
            buf += s.read(4096)
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                line = raw.decode(errors="ignore").strip()
                if not line:
                    continue
                log.write(f"{t:8.2f}  {line}\n")
                if line.startswith("rf:"):
                    print("   " + line)
                f = line.split("*")[0].split(",")
                if f[0] in ("$GPGGA", "$GNGGA") and len(f) > 6:
                    fix = 1 if f[6] == "1" else 0
                elif f[0] in ("$GPGSV", "$GAGSV") and len(f) >= 4:
                    sysid = f[0][1:3]
                    if f[2] == "1":
                        gsv[sysid] = []
                    for j in range(4, len(f) - 3, 4):
                        if f[j] and f[j + 3]:
                            gsv[sysid].append((int(f[j]), float(f[j + 3])))
                    if f[1] == f[2]:
                        for prn, c in gsv[sysid]:
                            cn0s.append((t, phase, sysid, prn, c))
                            cn.writerow([f"{t:.1f}", phase + 1, sysid, prn, c])
                elif f[0] == "$PGNSS" and len(f) >= 9 and f[1] == "STAT":
                    v = [int(x) for x in f[3:9]]
                    status.append((t, phase, *v, fix))
                    st.writerow([f"{t:.1f}", phase + 1, *v, fix])
                    if t - last_print >= 10:
                        last_print = t
                        g = [c for (tt, p, sy, _, c) in cn0s if sy == "GP" and t - tt < 2]
                        e = [c for (tt, p, sy, _, c) in cn0s if sy == "GA" and t - tt < 2]
                        mean = lambda x: f"{sum(x) / len(x):4.1f}" if x else "  - "
                        print(f"{t:5.0f} s  GPS {'#' * v[0]:8s} {v[0]} trk {v[2]} used  C/N0 {mean(g)} | "
                              f"GAL {'#' * v[3]:8s} {v[3]} trk {v[5]} used  C/N0 {mean(e)} | fix {'yes' if fix else 'no'}")
    except KeyboardInterrupt:
        print("\nstopped early")
    s.write(b"lna 2\r")                         # always leave the normal filter on
    log.write("# >>> lna 2 (restore)\n")
    s.close()
    summarise(out, status, cn0s)
    plot(out, status, cn0s, ends, not a.no_show)


def summarise(out, status, cn0s):
    lines = ["phase                 GPS trk  used  C/N0 | GAL trk  used  C/N0 | fix %"]
    for i, (label, _, _) in enumerate(PHASES):
        st = [r for r in status if r[1] == i]
        if not st:
            continue
        m = lambda k: sum(r[k] for r in st) / len(st)
        c = lambda sy: [x[4] for x in cn0s if x[1] == i and x[2] == sy]
        a = lambda x: f"{sum(x) / len(x):5.1f}" if x else "   - "
        lines.append(f"{label:20s} {m(2):6.1f} {m(4):5.1f} {a(c('GP'))} | {m(5):6.1f} {m(7):5.1f} {a(c('GA'))} | {100 * m(8):4.0f}")
    # same satellites across phases: the fairest comparison of the filters
    per = defaultdict(lambda: defaultdict(list))
    for (_, p, sy, prn, c) in cn0s:
        per[(sy, prn)][p].append(c)
    lines.append("\nmean C/N0 per satellite and phase (dB-Hz):")
    for (sy, prn), ph in sorted(per.items()):
        vals = [f"{sum(ph[i]) / len(ph[i]):5.1f}" if ph.get(i) else "    -" for i in range(len(PHASES))]
        lines.append(f"  {'G' if sy == 'GP' else 'E'}{prn:02d}  " + "  ".join(vals))
    text = "\n".join(lines)
    print("\n" + text)
    open(os.path.join(out, "summary.txt"), "w").write(text + "\n")


def load_run(out):
    """status / cn0 lists and phase end times back from a run's CSVs."""
    status, cn0s = [], []
    for r in csv.DictReader(open(os.path.join(out, "status.csv"))):
        status.append((float(r["t_s"]), int(r["phase"]) - 1, int(r["gps_tracked"]), int(r["gps_eph"]),
                       int(r["gps_used"]), int(r["gal_tracked"]), int(r["gal_eph"]), int(r["gal_used"]), int(r["fix"])))
    for r in csv.DictReader(open(os.path.join(out, "cn0.csv"))):
        cn0s.append((float(r["t_s"]), int(r["phase"]) - 1, r["system"], int(r["prn"]), float(r["cn0"])))
    ends = []
    for i in range(len(PHASES)):
        ts = [x[0] for x in status if x[1] == i]
        ends.append(max(ts) if ts else (ends[-1] if ends else 0.0))
    return status, cn0s, ends


def plot(out, status, cn0s, ends, show):
    try:
        import matplotlib
    except ImportError:
        print("(no plot: matplotlib isn't installed - pip install matplotlib, then\n"
              f" python3 {os.path.basename(__file__)} --plot {out})")
        return
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import matplotlib.ticker
    if not status:
        return
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    starts = [0] + ends[:-1]
    for ax in (ax1, ax2):
        for i, (s0, e0) in enumerate(zip(starts, ends)):
            if i % 2 == 1:
                ax.axvspan(s0, e0, color="#f3f3f3", lw=0)
        ax.grid(True, color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            ax.spines[sp].set_color(GRID)
        ax.tick_params(colors=TEXT2)
    for (s0, e0), (label, _, _) in zip(zip(starts, ends), PHASES):
        ax1.text((s0 + e0) / 2, 1.02, label, transform=ax1.get_xaxis_transform(), ha="center", color=TEXT, fontsize=9)
    t = [r[0] for r in status]
    for k, col, name in ((2, GPS_C, "GPS"), (5, GAL_C, "Galileo")):
        ax1.step(t, [r[k] for r in status], where="post", color=col, lw=2, label=f"{name} tracked")
        ax1.step(t, [r[k + 2] for r in status], where="post", color=col, lw=2, ls="--", label=f"{name} used in fix")
    ax1.set_ylabel("satellites", color=TEXT)
    top = max(max(r[2], r[5]) for r in status)
    ax1.set_ylim(-0.3, top + 2.5)                       # headroom for the legend
    ax1.yaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
    ax1.legend(loc="upper left", frameon=False, ncol=4, fontsize=9)
    for sy, col, name in (("GP", GPS_C, "GPS"), ("GA", GAL_C, "Galileo")):
        by = defaultdict(list)
        for (tt, _, s2, prn, c) in cn0s:
            if s2 == sy:
                by[prn].append((tt, c))
        for i, (prn, pts) in enumerate(sorted(by.items())):
            xs, ys = [], []
            for j, (tt, c) in enumerate(pts):
                if j and tt - pts[j - 1][0] > 3.0:     # lost and found again: break the line
                    xs.append(float("nan")); ys.append(float("nan"))
                xs.append(tt); ys.append(c)
            ax2.plot(xs, ys, color=col, lw=1.2, alpha=0.6, label=name if i == 0 else None)
            ax2.text(pts[-1][0], pts[-1][1], f" {'G' if sy == 'GP' else 'E'}{prn}", color=TEXT2, fontsize=7, va="center")
    ax2.set_ylabel("C/N0 (dB-Hz)", color=TEXT)
    ax2.set_xlabel("time (s)", color=TEXT)
    ax2.legend(loc="lower left", frameon=False, fontsize=9)
    fig.suptitle("Satellites and signal strength through the IF-filter phases", color=TEXT)
    fig.tight_layout()
    path = os.path.join(out, "plot.png")
    fig.savefig(path, dpi=130)
    print(f"plot: {path}")
    if show:
        plt.show()


if __name__ == "__main__":
    main()
