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
    warned = set()                         # (prn, failed count) already reported
    last_summary = -1e9
    n_gps = n_gal = 0
    fix = False
    print(f"{BOLD}Watching for BeiDou{END} (full log: {path}). Ctrl-C to stop.\n"
          f"{DIM}BeiDou starts after the first GPS fix; searches take a minute or two each.{END}")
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
                print(f"[{stamp}] GPS fix ({f[7]} satellites) - BeiDou can be placed from now on")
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
            if t - last_summary >= 60:
                last_summary = t
                tracking = sorted(bds_state)
                print(f"{DIM}[{stamp}] {int(t // 60)} min: fix {'yes' if fix else 'no'}, "
                      f"BeiDou tracked {', '.join(f'C{p:02d}' for p in tracking) or 'none'}, "
                      f"in fix {', '.join(f'C{p:02d}' for p in sorted(used_prev)) or 'none'}{END}")
        elif tag == "$GBGSA":
            used_now |= {int(x) for x in f[3:15] if x.strip().isdigit()}
        elif tag == "$PGNSS" and len(f) > 1:
            kind = f[1]
            if kind == "BACQ" and len(f) >= 4:
                n = int(f[3])
                print(f"[{stamp}] BeiDou search done ({f[2]} s): {n} satellite{'s' if n != 1 else ''} found")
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
                        prn, cn0, frames, eph = item.split(":")
                        ok, bad = (int(x) for x in frames.split("/"))
                        prn, eph = int(prn), eph == "1"
                    except ValueError:
                        continue
                    seen.add(prn)
                    old_ok, old_eph = bds_state.get(prn, (0, False))
                    if prn not in bds_state:
                        print(f"[{stamp}] C{prn:02d}: tracking at {cn0} dB-Hz")
                    if ok > old_ok and old_ok == 0:
                        print(f"[{stamp}] C{prn:02d}: first navigation frame decoded ({bad} failed before it)")
                    if eph and not old_eph:
                        print(f"[{stamp}] C{prn:02d}: ephemeris decoded - can join the fix")
                    if bad > 0 and ok == 0 and bad % 5 == 0 and (prn, bad) not in warned:
                        print(f"[{stamp}] C{prn:02d}: {bad} frames failed to decode so far (C/N0 {cn0})")
                        warned.add((prn, bad))
                    bds_state[prn] = (ok, eph)
                for prn in [p for p in bds_state if p not in seen]:
                    print(f"[{stamp}] C{prn:02d}: lost")
                    del bds_state[prn]
    if once:
        print(f"\nBeiDou satellites ever used in the fix: {', '.join(f'C{p:02d}' for p in sorted(ever_used)) or 'none'}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
