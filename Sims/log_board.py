#!/usr/bin/env python3
"""Log everything the board prints in auto mode, for later analysis. Sends nothing unless --at.

    python3 log_board.py [port] [--out DIR] [--secs S] [--at "T:command" ...]

    --secs S          stop after S seconds (default: until Ctrl-C)
    --at "T:command"  send a command to the board T seconds after start, e.g.
                      --at "300:rf 0 A2939B3"  (marked "# >>> command" in log.txt)

Writes into Sims/runs/<date_time>_log/ (or DIR):
    log.txt     every text line: local time, seconds since start, the line
    fixes.csv   one row per $GPGGA / $GNGGA: time, fix quality, sats, hdop, lat, lon, alt
    status.csv  one row per $PGNSS,STAT: state, GPS tracked / with eph / used,
                Galileo tracked / with eph / used, and the last command sent ("phase")
Survives USB unplug/replug (reopens the port). Stop with Ctrl-C.
"""
import argparse, csv, datetime, os, sys, time
import serial  # pip install pyserial


def nmea_deg(v: str, hemi: str):
    if not v:
        return ""
    d = 2 if hemi in "NS" else 3
    x = int(v[:d]) + float(v[d:]) / 60
    return f"{-x if hemi in 'SW' else x:.7f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="/dev/ttyACM0")
    ap.add_argument("--out")
    ap.add_argument("--secs", type=float)
    ap.add_argument("--at", action="append", default=[])
    a = ap.parse_args()
    here = os.path.dirname(os.path.abspath(__file__))
    out = a.out or os.path.join(here, "runs", datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + "_log")
    os.makedirs(out, exist_ok=True)
    log = open(os.path.join(out, "log.txt"), "a", buffering=1)
    fx_f = open(os.path.join(out, "fixes.csv"), "a", newline="", buffering=1)
    st_f = open(os.path.join(out, "status.csv"), "a", newline="", buffering=1)
    fx, st = csv.writer(fx_f), csv.writer(st_f)
    fx.writerow(["local_time", "t_s", "utc", "quality", "sats", "hdop", "lat", "lon", "alt_m"])
    st.writerow(["local_time", "t_s", "state", "tracked", "with_eph", "used",
                 "gal_tracked", "gal_with_eph", "gal_used", "phase"])
    sched = sorted((float(t), c) for t, c in (x.split(":", 1) for x in a.at))
    phase = "start"
    print(f"logging to {out}", flush=True)
    t0 = time.time()

    def note(text):
        now = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        log.write(f"{now} {time.time() - t0:8.2f}  {text}\n")
        return now

    while True:
        try:
            s = serial.Serial(a.port, timeout=0.5)
            s.dtr = True
            note("# port opened")
            buf = b""
            while True:
                if a.secs and time.time() - t0 >= a.secs:
                    note("# stopped (--secs)")
                    return
                while sched and time.time() - t0 >= sched[0][0]:
                    cmd = sched.pop(0)[1]
                    s.write(cmd.encode() + b"\r\n")
                    note(f"# >>> {cmd}")
                    print(f"{time.time() - t0:7.1f} s  sent: {cmd}", flush=True)
                    phase = cmd
                buf += s.read(4096)
                *lines, buf = buf.split(b"\n")
                for raw in lines:
                    try:
                        line = raw.decode().strip()
                    except UnicodeDecodeError:
                        continue
                    if not line or not line.isprintable():
                        continue
                    now = note(line)
                    t = f"{time.time() - t0:.2f}"
                    f = line.split("*")[0].split(",")
                    if f[0] in ("$GPGGA", "$GNGGA") and len(f) >= 10:
                        fx.writerow([now, t, f[1], f[6], f[7], f[8],
                                     nmea_deg(f[2], f[3]), nmea_deg(f[4], f[5]), f[9]])
                    elif f[0] == "$PGNSS" and len(f) >= 6 and f[1] == "STAT":
                        st.writerow([now, t] + (f[2:9] + [""] * 7)[:7] + [phase])
        except (serial.SerialException, OSError) as e:
            note(f"# port lost: {e}")
            time.sleep(1)
        except KeyboardInterrupt:
            note("# stopped")
            sys.exit(0)


if __name__ == "__main__":
    main()
