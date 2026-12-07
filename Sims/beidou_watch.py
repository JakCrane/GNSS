#!/usr/bin/env python3
"""Follow a board log (log_board.py's log.txt) and print only the BeiDou events, in words:
searches, satellites lined up, navigation frames decoded, ephemerides, and - the goal -
BeiDou satellites used in the position fix. Used by beidou.sh; also works on a finished log:

    python3 beidou_watch.py RUN_DIR/log.txt [--once]     (--once: read to the end and stop)
"""
import os, sys, time

GREEN, BOLD, DIM, END = "\033[32m", "\033[1m", "\033[2m", "\033[0m"


def follow(path, once):
    while not os.path.exists(path):
        if once:
            sys.exit(f"no such file: {path}")
        time.sleep(0.5)
    with open(path, errors="ignore") as f:
        while True:
            line = f.readline()
            if line:
                yield line
            elif once:
                return
            else:
                time.sleep(0.3)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    once = "--once" in sys.argv
    path = args[0]
    t_first_fix = None
    used_now, used_prev = set(), set()     # BeiDou PRNs in the fix (this / last epoch)
    ever_used = set()
    bds_state = {}                         # prn -> (frames ok, eph)
    bds_cn0_by_prn = {}                    # prn -> C/N0 from the last $PGNSS,BDS
    btrk_last = {}                         # prn -> time of the last BTRK line shown
    warned = set()                         # (prn, failed count) already reported
    fix = False
    stat = None                            # latest $PGNSS,STAT: GPS trk/eph/used, GAL trk/eph/used
    cn0 = {"GP": [], "GA": [], "GB": []}   # latest C/N0s per system (from GSV)
    gsv = {"GP": [], "GA": [], "GB": []}
    last_status = -1e9
    print(f"{BOLD}Watching for BeiDou{END} (full log: {path}). Ctrl-C to stop.\n"
          f"{DIM}A full BeiDou search takes a few minutes; what it sees is then rechecked in a fresh capture and lined up.{END}")
    for raw in follow(path, once):
        parts = raw.split(None, 2)
        if len(parts) < 3 or not parts[2].startswith("$"):
            continue
        stamp, t, line = parts[0][:8], float(parts[1]), parts[2].strip()
        f = line.split("*")[0].split(",")
        tag = f[0]
        if tag in ("$GPGGA", "$GNGGA") and len(f) > 7:
            # an epoch ended: compare the BeiDou satellites used in it with the last one
            fix = f[6] not in ("", "0")
            if fix and t_first_fix is None:
                t_first_fix = t
                print(f"[{stamp}] first fix ({f[7]} satellites)")
            new = used_now - used_prev
            gone = used_prev - used_now
            if new:
                first = new - ever_used
                ever_used |= new
                sats = ", ".join(f"C{p:02d}" for p in sorted(used_now))
                msg = f"BeiDou IN THE FIX: {sats}  ({len(used_now)} BeiDou + {f[7]} total satellites)"
                print(f"{GREEN}{BOLD}[{stamp}] *** {msg} ***{END}" if first else f"[{stamp}] {msg}")
            if gone and not used_now:
                print(f"[{stamp}] BeiDou dropped out of the fix (was {', '.join(f'C{p:02d}' for p in sorted(gone))})")
            used_prev, used_now = used_now, set()
            if t - last_status >= 10 and stat:
                # every 10 s, as galileo_test.py: satellites per system and mean C/N0
                last_status = t
                mean = lambda x: f"{sum(x) / len(x):4.1f}" if x else "  - "
                n_bds = len(bds_state)
                n_bds_eph = sum(1 for _, e in bds_state.values() if e)
                bds_cn0 = cn0["GB"] or list(bds_cn0_by_prn.values())      # (GSV lists only placed sats)
                cols = [("GPS", stat[0], stat[1], stat[2], cn0["GP"]),
                        ("GAL", stat[3], stat[4], stat[5], cn0["GA"]),
                        ("BDS", n_bds, n_bds_eph, len(used_prev), bds_cn0)]
                print(f"[{stamp}] " + " | ".join(
                    f"{name} {'#' * trk:6s} {trk} trk {eph} eph {used} used C/N0 {mean(c)}"
                    for name, trk, eph, used, c in cols) + f" | fix {'yes' if fix else 'no'}")
        elif tag in ("$GPGSV", "$GAGSV", "$GBGSV") and len(f) >= 4:
            sy = tag[1:3]
            if f[2] == "1":
                gsv[sy] = []
            for j in range(4, len(f) - 3, 4):
                if f[j] and f[j + 3]:
                    gsv[sy].append(float(f[j + 3]))
            if f[1] == f[2]:
                cn0[sy] = gsv[sy]
        elif tag == "$PGNSS" and len(f) >= 9 and f[1] == "STAT":
            try:
                stat = [int(x) for x in f[3:9]]
            except ValueError:
                pass
        elif tag == "$GBGSA":
            used_now |= {int(x) for x in f[3:15] if x.strip().isdigit()}
        elif tag == "$PGNSS" and len(f) > 1:
            kind = f[1]
            if kind == "BACQ" and len(f) >= 4:
                n = int(f[3])
                print(f"[{stamp}] BeiDou search done ({f[2]} s): {n} satellite{'s' if n != 1 else ''} seen - rechecking in a fresh capture")
            elif kind == "BCHK" and len(f) >= 6:
                # $PGNSS,BCHK,<prn>,<ratio>,<Doppler>,<OK|MISS>: a hinted satellite in a fresh capture
                ok = f[5] == "OK"
                print(f"[{stamp}] C{int(f[2]):02d}: recheck in a fresh capture, ratio {f[3]} at "
                      f"{int(float(f[4])):+d} Hz -> {'CONFIRMED, lining up' if ok else 'not seen this time'}")
            elif kind == "BCHKD" and len(f) >= 5:
                # $PGNSS,BCHKD,<seconds>,<rechecked>,<confirmed>
                print(f"[{stamp}] BeiDou recheck done ({f[2]} s): {f[4]} of {f[3]} confirmed")
            elif kind == "BFL" and len(f) >= 6:
                # $PGNSS,BFL,<prn>,<try>,<Hz>,<C/N0>: weak after locking - maybe 50 Hz off
                what = {"1": "trying the carrier 25 Hz up", "2": "trying 25 Hz down",
                        "3": "trying 50 Hz up", "4": "trying 50 Hz down",
                        "5": "no better: giving up for now"}.get(f[3], f"try {f[3]}")
                print(f"[{stamp}] C{int(f[2]):02d}: weak after locking ({f[5]} dB-Hz) - {what}")
            elif kind == "BTRK" and len(f) >= 11:
                # $PGNSS,BTRK,<prn>,<F|P>,<|P|>,<|E|>,<|L|>,<lock>,<Doppler>,<E-L>,<C/N0>
                prn = int(f[2])
                if t - btrk_last.get(prn, -1e9) >= 5:
                    btrk_last[prn] = t
                    print(f"{DIM}[{stamp}] C{prn:02d} loop: {'pull-in' if f[3] == 'F' else 'PLL'}  "
                          f"P {f[4]} E {f[5]} L {f[6]}  lock {f[7]}  Doppler {f[8]}  E-L {f[9]}  C/N0 {f[10]}{END}")
            elif kind == "BSRCH" and len(f) >= 5:
                ok = f[4] == "TRK"
                print(f"[{stamp}] C{int(f[2]):02d}: code window search ratio {f[3]} -> "
                      f"{'TRACKING' if ok else 'not found, will retry later'}")
            elif kind == "BDS":
                seen = set()
                for item in f[2:]:
                    if item.startswith("OFF"):
                        continue
                    try:
                        prn, sat_cn0, frames, eph = item.split(":")
                        ok, bad = (int(x) for x in frames.split("/"))
                        prn, eph = int(prn), eph == "1"
                    except ValueError:
                        continue
                    seen.add(prn)
                    try:
                        bds_cn0_by_prn[prn] = float(sat_cn0)
                    except ValueError:
                        pass
                    old_ok, old_eph = bds_state.get(prn, (0, False))
                    if prn not in bds_state:
                        print(f"[{stamp}] C{prn:02d}: tracking at {sat_cn0} dB-Hz")
                    if ok > old_ok and old_ok == 0:
                        print(f"[{stamp}] C{prn:02d}: first navigation frame decoded ({bad} failed before it)")
                    if eph and not old_eph:
                        print(f"[{stamp}] C{prn:02d}: ephemeris decoded - can join the fix")
                    if bad > 0 and ok == 0 and bad % 5 == 0 and (prn, bad) not in warned:
                        print(f"[{stamp}] C{prn:02d}: {bad} frames failed to decode so far (C/N0 {sat_cn0})")
                        warned.add((prn, bad))
                    bds_state[prn] = (ok, eph)
                for prn in [p for p in bds_state if p not in seen]:
                    print(f"[{stamp}] C{prn:02d}: lost")
                    del bds_state[prn]
                    bds_cn0_by_prn.pop(prn, None)
    if once:
        print(f"\nBeiDou satellites ever used in the fix: {', '.join(f'C{p:02d}' for p in sorted(ever_used)) or 'none'}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
