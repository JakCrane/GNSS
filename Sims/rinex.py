#!/usr/bin/env python3
"""Board log -> RINEX 3.04 observation file, for RTK post-processing (RTKLIB).

The firmware sends, once per GPS second (at the latch tick nearest it):
    $PGNSS,RAW,<GPS week>,<second of week>,<n>
    $PGNSS,RAWS,<G|E><prn>,<pseudorange m>,<carrier cycles>,<Doppler Hz>,<C/N0>,<lock 0.1 s>   (n of these)
Any log from log_board.py / galileo_test.py / a plain serial capture works (lines may
carry a leading time stamp).

    python3 rinex.py RUN_DIR/log.txt [-o out.obs] [--marker NAME]

Writes <log>.obs next to the log unless -o is given. Observation types: C1C L1C D1C S1C
for GPS (L1 C/A) and Galileo (E1, pilot); C1P L1P D1P S1P for BeiDou (B1C, pilot).

What it does beyond copying numbers:
  - carrier phase: each continuous stretch (lock time keeps growing) gets one whole number
    of cycles added so the phase starts near pseudorange / wavelength (RINEX allows any
    integer offset; this keeps code - carrier small, which some tools like). A new stretch
    is flagged as a cycle slip (LLI bit 0).
  - checks code - carrier per satellite and prints its drift: it should be about the same
    small number (the oscillator's drift, m/s) for every satellite. If it is close to
    twice the range rate instead, the carrier's sign is wrong (see --flip-carrier).
"""
import argparse, datetime, math, os, re, sys
from collections import defaultdict

C = 299_792_458.0
LAM = C / 1575.42e6                     # GPS L1 = Galileo E1
GPS_EPOCH = datetime.datetime(1980, 1, 6)
# RINEX signal codes: GPS L1 C/A, Galileo E1 pilot (C), BeiDou B1C pilot (P) - all 1575.42 MHz
SIG = {"G": "1C", "E": "1C", "C": "1P"}


def parse(path):
    """-> list of (week, tow, [(sat, pr, L, D, cn0, lock)]), approx position (lat, lon, h) or None"""
    epochs, cur, want = [], None, 0
    lats, lons, hs = [], [], []
    for raw in open(path, errors="ignore"):
        i = raw.find("$")
        if i < 0:
            continue
        line = raw[i:].strip()
        body = line.split("*")[0]
        f = body.split(",")
        if f[0] == "$PGNSS" and len(f) >= 5 and f[1] == "RAW":
            if cur and cur[2]:
                epochs.append(cur)
            cur, want = (int(f[2]), float(f[3]), []), int(f[4])
        elif f[0] == "$PGNSS" and len(f) >= 8 and f[1] == "RAWS" and cur is not None and want > 0:
            try:
                cur[2].append((f[2], float(f[3]), float(f[4]), float(f[5]), float(f[6]), int(f[7])))
            except ValueError:
                pass
            want -= 1
        elif f[0] in ("$GPGGA", "$GNGGA") and len(f) > 9 and f[6] in ("1", "2", "4", "5") and f[2] and f[4]:
            lat = int(f[2][:2]) + float(f[2][2:]) / 60
            lon = int(f[4][:3]) + float(f[4][3:]) / 60
            lats.append(-lat if f[3] == "S" else lat)
            lons.append(-lon if f[5] == "W" else lon)
            hs.append(float(f[9]) + (float(f[11]) if len(f) > 11 and f[11] else 0.0))
    if cur and cur[2]:
        epochs.append(cur)
    med = lambda v: sorted(v)[len(v) // 2]
    approx = (med(lats), med(lons), med(hs)) if lats else None
    return epochs, approx


def ecef(lat, lon, h):
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)
    la, lo = math.radians(lat), math.radians(lon)
    n = a / math.sqrt(1 - e2 * math.sin(la) ** 2)
    return ((n + h) * math.cos(la) * math.cos(lo), (n + h) * math.cos(la) * math.sin(lo),
            (n * (1 - e2) + h) * math.sin(la))


def gps_time(week, tow):
    return GPS_EPOCH + datetime.timedelta(weeks=week, seconds=tow)


def hdr(text, label):
    return f"{text:<60.60s}{label:<20s}\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("-o", "--out")
    ap.add_argument("--marker", default="GNSSBOARD")
    ap.add_argument("--flip-carrier", action="store_true", help="negate the carrier phase (if the drift check says so)")
    a = ap.parse_args()

    epochs, approx = parse(a.log)
    if not epochs:
        sys.exit("no $PGNSS,RAW epochs in the log (firmware too old, or no fix yet?)")
    out = a.out or os.path.splitext(a.log)[0] + ".obs"

    # carrier stretches: integer offset per (sat, stretch), slip flags
    sign = -1.0 if a.flip_carrier else 1.0
    last = {}                                   # sat -> (lock, epoch index)
    offset = {}
    rows = []                                   # (time, [(sat, pr, L, D, cn0, lli)])
    stats = defaultdict(list)                   # sat -> [(t, pr, L)]
    for k, (week, tow, obs) in enumerate(epochs):
        t = gps_time(week, tow)
        line = []
        for sat, pr, L, D, cn0, lock in obs:
            L *= sign
            prev = last.get(sat)
            new = prev is None or lock < prev[0] or k - prev[1] > 1 or lock == 0
            if new:
                offset[sat] = round(pr / LAM - L)
            last[sat] = (lock, k)
            Lr = L + offset[sat]
            line.append((sat, pr, Lr, D, cn0, 1 if new else 0))
            stats[sat].append((week * 604800 + tow, pr, Lr, new))
        rows.append((t, sorted(line)))

    # code - carrier check
    print(f"{len(rows)} epochs, {rows[0][0]} .. {rows[-1][0]} GPS time")
    print("code - carrier drift per satellite (should be about equal for all, small):")
    for sat, v in sorted(stats.items()):
        segs, cur = [], []
        for p in v:
            if p[3] and cur:
                segs.append(cur); cur = []
            cur.append(p)
        segs.append(cur)
        best = max(segs, key=len)
        if len(best) < 10:
            print(f"  {sat}: {len(v)} epochs, no stretch long enough"); continue
        (t0, p0, l0, _), (t1, p1, l1, _) = best[0], best[-1]
        drift = ((p1 - LAM * l1) - (p0 - LAM * l0)) / (t1 - t0)
        rr = (p1 - p0) / (t1 - t0)
        flag = "   <-- carrier sign looks WRONG (try --flip-carrier)" if abs(drift) > 0.5 * max(abs(rr), 20) else ""
        print(f"  {sat}: {len(v):5d} epochs, {len(segs)} stretch(es), longest {len(best)} s, "
              f"range rate {rr:8.1f} m/s, drift {drift:7.2f} m/s{flag}")

    systems = sorted({sat[0] for _, l in rows for (sat, *_) in l})
    first = rows[0][0]
    with open(out, "w") as f:
        f.write(hdr(f"{'3.04':>9s}{'':11s}{'OBSERVATION DATA':<20s}{'M (MIXED)' if len(systems) > 1 else systems[0]:<20s}",
                    "RINEX VERSION / TYPE"))
        now = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%d %H%M%S UTC")
        f.write(hdr(f"{'rinex.py':<20s}{'':20s}{now:<20s}", "PGM / RUN BY / DATE"))
        f.write(hdr(a.marker, "MARKER NAME"))
        f.write(hdr("GEODETIC", "MARKER TYPE"))
        f.write(hdr(f"{'':20s}{'':40s}", "OBSERVER / AGENCY"))
        f.write(hdr(f"{'1':<20s}{'MAX2769B+ECP5+STM32':<20s}{'':20s}", "REC # / TYPE / VERS"))
        f.write(hdr(f"{'1':<20s}{'UNKNOWN         NONE':<20s}", "ANT # / TYPE"))
        x = ecef(*approx) if approx else (0.0, 0.0, 0.0)
        f.write(hdr(f"{x[0]:14.4f}{x[1]:14.4f}{x[2]:14.4f}", "APPROX POSITION XYZ"))
        f.write(hdr(f"{0:14.4f}{0:14.4f}{0:14.4f}", "ANTENNA: DELTA H/E/N"))
        for s in systems:
            f.write(hdr(f"{s}  {4:3d} " + " ".join(f"{t}{SIG[s]}" for t in "CLDS"), "SYS / # / OBS TYPES"))
        f.write(hdr("DBHZ", "SIGNAL STRENGTH UNIT"))
        f.write(hdr(f"{1.0:10.3f}", "INTERVAL"))
        f.write(hdr(f"{first.year:6d}{first.month:6d}{first.day:6d}{first.hour:6d}{first.minute:6d}"
                    f"{first.second + first.microsecond / 1e6:13.7f}     GPS", "TIME OF FIRST OBS"))
        f.write(hdr(f"{1:6d}", "RCV CLOCK OFFS APPL"))
        for s in systems:
            f.write(hdr(f"{s} L{SIG[s]}", "SYS / PHASE SHIFT"))
        f.write(hdr("", "END OF HEADER"))
        for t, line in rows:
            sec = t.second + t.microsecond / 1e6
            f.write(f"> {t.year:4d} {t.month:02d} {t.day:02d} {t.hour:02d} {t.minute:02d}{sec:11.7f}  0{len(line):3d}\n")
            for sat, pr, L, D, cn0, lli in line:
                ssi = max(1, min(9, int(cn0 / 6)))
                f.write(f"{sat}{pr:14.3f} {ssi}{L:14.3f}{lli}{ssi}{D:14.3f}  {cn0:14.3f}  \n".rstrip() + "\n")
    print(f"wrote {out}")
    if approx:
        print(f"approx position (median of the log's fixes): {approx[0]:.6f} {approx[1]:.6f} {approx[2]:.1f} m")


if __name__ == "__main__":
    main()
