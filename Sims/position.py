#!/usr/bin/env python3
"""Position fix from a track.py run that has meas.csv (the FPGA measurement latch).

Every 100 ms the FPGA copies each channel's code position (chip index + code NCO
phase + dump count) on one clock edge. For each tracked channel that gives the
GPS transmit time of the signal arriving at that instant; with the ephemeris
that gives pseudoranges, and a least-squares fix for x, y, z + receiver clock.

Transmit time of the signal arriving at a tick, per channel:

    t_tx = t0 + k * 1 ms + (chip + phase/65536 - 0.5) / 1.023 MHz

    k     1 ms grid index of the code period the tick fell in: the record whose
          dump count is the latched count + 1, found near records_so_far
    t0    GPS time of grid index 0 for this channel, from the decoded subframes:
          a subframe starting at grid index k_sf has t_sf = TOW*6 - 6, so
          t0 = t_sf - k_sf * 1 ms (every code period is exactly 1 ms of GPS time)
    -0.5  the latch reads the early replica; prompt (the one on the signal) runs
          8 clocks = half a chip behind it

Then per satellite: satellite clock (af0/af1/af2, relativity, TGD) and Earth
rotation during the flight; a simple troposphere model once the fix is near
the ground. The ionosphere is not corrected (Klobuchar coefficients are in
subframe 4 page 18, not decoded yet), so expect a few metres to ~15 m of bias.

Needs in RUN_DIR: meas.csv, prompts_pll_ch<n>.bin (board PLL) and/or
pll_out_ch<n>.npz (offline PLL on prompts_ch<n>.bin, from pll.py), and
ephemeris.json (made by ephemeris.py if missing).
Writes position.csv: one fix per tick.

Usage:
  python3 position.py RUN_DIR [--truth LAT LON H] [--mask DEG] [--no-tropo] [-v]
  python3 position.py --selftest
"""
import argparse
import csv
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pll import bit_sync, extract_bits, find_subframes            # noqa: E402
from ephemeris import sat_position, sat_clock, OMEGA_E           # noqa: E402

C = 299_792_458.0              # m/s
CHIP_RATE = 1.023e6            # chips/s of satellite time
CODE_MS = 1e-3                 # one code period = 1 ms of satellite time
PROMPT_LAG_CHIPS = 0.5         # prompt = early delayed 8 clocks at 1/16 chip per clock
SETTLE_RECORDS = 1000          # ignore the first second of each mode (DLL settling)

WGS84_A = 6378137.0
WGS84_F = 1 / 298.257223563
WGS84_E2 = WGS84_F * (2 - WGS84_F)


# ---------------------------------------------------------------- geodesy
def geodetic_to_ecef(lat_deg, lon_deg, h):
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    n = WGS84_A / math.sqrt(1 - WGS84_E2 * math.sin(lat) ** 2)
    return np.array([(n + h) * math.cos(lat) * math.cos(lon),
                     (n + h) * math.cos(lat) * math.sin(lon),
                     (n * (1 - WGS84_E2) + h) * math.sin(lat)])


def ecef_to_geodetic(r):
    x, y, z = r
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1 - WGS84_E2))
    h = 0.0
    for _ in range(10):
        n = WGS84_A / math.sqrt(1 - WGS84_E2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1 - WGS84_E2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon), h


def enu_matrix(lat_deg, lon_deg):
    """Rows: east, north, up unit vectors in ECEF."""
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    return np.array([[-so, co, 0.0],
                     [-sl * co, -sl * so, cl],
                     [cl * co, cl * so, sl]])


def elevation(rx, sat):
    lat, lon, _ = ecef_to_geodetic(rx)
    enu = enu_matrix(lat, lon) @ (sat - rx)
    return math.asin(enu[2] / np.linalg.norm(enu))


def tropo_delay(el_rad):
    """Simple zenith delay 2.47 m mapped with 1/(sin el + 0.0121) (good above ~5 deg)."""
    return 2.47 / (math.sin(el_rad) + 0.0121)


def rotate_earth(r, tau):
    """Satellite position at transmit, expressed in the ECEF frame of the receive
    instant: the Earth turned by OMEGA_E * tau during the flight (Sagnac)."""
    a = OMEGA_E * tau
    ca, sa = math.cos(a), math.sin(a)
    return np.array([ca * r[0] + sa * r[1], -sa * r[0] + ca * r[1], r[2]])


# ---------------------------------------------------------------- satellites
def sat_state(eph, t_raw):
    """Satellite clock correction and position for a transmit time read off the
    satellite's own clock (t_raw). Returns (t_gps, position at t_gps)."""
    t = t_raw
    for _ in range(2):                                  # clock depends on t only weakly
        r, ek = sat_position(eph, t)
        dt_sv = sat_clock(eph, t, ek) - eph["tgd"]      # L1 C/A user: subtract TGD
        t = t_raw - dt_sv
    r, _ = sat_position(eph, t)
    return t, r


# ---------------------------------------------------------------- solver
def solve(t_raw, ephs, tropo=True, mask_deg=None, x0=None):
    """Least-squares fix from one tick. t_raw: {prn: transmit time on the sat clock}.
    Returns dict (pos, clock bias m, residuals, DOPs, used PRNs) or None."""
    prns = sorted(t_raw)
    t_gps, r_sat = {}, {}
    for p in prns:
        t_gps[p], r_sat[p] = sat_state(ephs[p], t_raw[p])
    # Receiver time is unknown up to the clock bias: pick a nominal one ~72 ms after
    # the latest transmit time; the solved bias soaks up the difference.
    t_rx_nom = max(t_gps.values()) + 0.072
    rho = {p: C * (t_rx_nom - t_gps[p]) for p in prns}

    x = np.zeros(3) if x0 is None else np.array(x0, float)
    b = 0.0
    used = list(prns)
    for it in range(20):
        near_ground = np.linalg.norm(x) > 6.0e6
        if near_ground and mask_deg is not None and len(used) > 4:
            keep = [p for p in prns if math.degrees(elevation(x, r_sat[p])) >= mask_deg]
            if len(keep) >= 4:
                used = keep
        if len(used) < 4:
            return None
        H, v = [], []
        for p in used:
            rs = r_sat[p]
            for _ in range(2):                          # flight time -> Earth rotation
                rs_rot = rotate_earth(r_sat[p], np.linalg.norm(rs - x) / C)
                rs = rs_rot
            d = rs_rot - x
            rng = np.linalg.norm(d)
            T = tropo_delay(elevation(x, rs_rot)) if (tropo and near_ground) else 0.0
            v.append(rho[p] - (rng + b + T))
            H.append(np.concatenate([-d / rng, [1.0]]))
        H, v = np.array(H), np.array(v)
        dx, *_ = np.linalg.lstsq(H, v, rcond=None)
        x, b = x + dx[:3], b + dx[3]
        if np.linalg.norm(dx) < 1e-4 and (not tropo or near_ground) and it > 0:
            break
    else:
        return None

    lat, lon, h = ecef_to_geodetic(x)
    # residuals and DOP at the solution
    Q = np.linalg.inv(H.T @ H)
    R = enu_matrix(lat, lon)
    Qenu = R @ Q[:3, :3] @ R.T
    return {"pos": x, "lat": lat, "lon": lon, "h": h, "bias_m": b,
            "t_rx": t_rx_nom - b / C, "resid": v, "used": used,
            "pdop": math.sqrt(np.trace(Q[:3, :3])),
            "hdop": math.sqrt(Qenu[0, 0] + Qenu[1, 1]), "vdop": math.sqrt(Qenu[2, 2]),
            "el": {p: math.degrees(elevation(x, r_sat[p])) for p in used}}


# ---------------------------------------------------------------- the 1 ms timeline
def grid_index(dumps: np.ndarray) -> np.ndarray:
    """Record number -> 1 ms grid index, from the 8-bit dump counter (gaps kept)."""
    step = np.diff(dumps.astype(np.int64)) % 256
    step[step == 0] = 256
    return np.concatenate([[0], np.cumsum(step)])


def tick_grid_index(dumps: np.ndarray, idx: np.ndarray, records_so_far: int, latched: int):
    """Grid index of the code period a tick fell in. The latch's dump count is the
    count before that period's own dump, so its record carries latched + 1. The
    newest record when the meas line arrived is within ~+-100 ms of it, and the
    8-bit count is unambiguous within +-128 ms of a known record."""
    if records_so_far <= 0 or len(dumps) == 0:
        return None
    r = min(records_so_far, len(dumps)) - 1
    target = (latched + 1) % 256
    delta = ((target - int(dumps[r]) + 128) % 256) - 128
    return int(idx[r]) + delta


class Timeline:
    """One channel, one mode: record numbering, and GPS time of each 1 ms period."""

    def __init__(self, dumps, soft, bit_ms, label):
        self.dumps = dumps
        self.idx = grid_index(dumps)
        self.label = label
        sfs = find_subframes(soft)
        # GPS time of grid index 0, one estimate per subframe; they agree unless the
        # grid slipped (a gap of >= 256 dumps), in which case the nearest one is used
        self.anchors = [(int(bit_ms[s["bit"]]), s["tow"] * 6 - 6) for s in sfs]
        t0s = [t - k * CODE_MS for k, t in self.anchors]
        self.t0_spread = (max(t0s) - min(t0s)) if t0s else float("nan")

    def ok(self):
        return len(self.anchors) > 0

    def gps_time(self, k: int) -> float:
        """GPS time at which code period k started (chip 0 of the prompt)."""
        ks, ts = min(self.anchors, key=lambda a: abs(a[0] - k))
        return ts + (k - ks) * CODE_MS


def load_timeline(run, ch, mode):
    from track import load_prompts
    if mode == "pll":
        path = os.path.join(run, f"prompts_pll_ch{ch}.bin")
        if not os.path.exists(path):
            return None
        p = load_prompts(path)
        idx = grid_index(p["dumps"])
        I = np.zeros(idx[-1] + 1)
        I[idx] = p["ip"]
        have = np.zeros(len(I), bool)
        have[idx] = True
        off, _ = bit_sync(I, have)
        soft, bit_ms = extract_bits(I, off)
        return Timeline(p["dumps"], soft, bit_ms, f"ch{ch} board PLL")
    # DLL-only recording: the carrier was never locked on the board, so the bits
    # come from pll.py's offline PLL (same 1 ms grid, built from the same dump counts)
    path = os.path.join(run, f"prompts_ch{ch}.bin")
    npz = os.path.join(run, f"pll_out_ch{ch}.npz")
    if not (os.path.exists(path) and os.path.exists(npz)):
        return None
    p = load_prompts(path)
    d = np.load(npz)
    return Timeline(p["dumps"], d["bits"], d["bit_ms"], f"ch{ch} offline PLL")


# ---------------------------------------------------------------- a run
def load_ephemeris(run):
    path = os.path.join(run, "ephemeris.json")
    if not os.path.exists(path):
        print("no ephemeris.json - decoding it now (ephemeris.py)...")
        from ephemeris import analyse
        analyse(run, "auto", False)
    if not os.path.exists(path):
        sys.exit("no ephemeris could be decoded from this run")
    with open(path) as f:
        return {int(p): e for p, e in json.load(f).items()}


def analyse(run, truth=None, mask_deg=None, tropo=True, verbose=False):
    mpath = os.path.join(run, "meas.csv")
    if not os.path.exists(mpath):
        sys.exit(f"{mpath} not found - record with the measurement-latch bitstream + firmware")
    with open(mpath) as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit("meas.csv is empty - was any channel tracking?")
    ephs = load_ephemeris(run)

    timelines = {}
    for ch, mode in sorted({(int(r["ch"]), r["mode"]) for r in rows}):
        tl = load_timeline(run, ch, mode)
        if tl is None or not tl.ok():
            print(f"ch{ch} {mode}: no decoded subframes in this recording - skipped")
            continue
        timelines[(ch, mode)] = tl
        print(f"{tl.label}: {len(tl.anchors)} subframes, GPS time of grid start agrees to "
              f"{tl.t0_spread * 1e9:.0f} ns")

    # group by tick: {tick_key: {prn: t_raw}}
    ticks = defaultdict(dict)
    skipped = defaultdict(int)
    for r in rows:
        ch, mode, prn = int(r["ch"]), r["mode"], int(r["prn"]) if r["prn"] else None
        tl = timelines.get((ch, mode))
        recs = int(r["records_so_far"])
        if tl is None or prn is None or prn not in ephs or recs < SETTLE_RECORDS:
            skipped[ch] += 1
            continue
        k = tick_grid_index(tl.dumps, tl.idx, recs, int(r["dumps"]))
        pos_chips = int(r["chip"]) + int(r["phase"]) / 65536.0 - PROMPT_LAG_CHIPS
        t_raw = tl.gps_time(k) + pos_chips / CHIP_RATE
        # the tick count wraps at 256: key on the host time too (ticks are 0.1 s apart)
        key = (round(float(r["t_s"]) / 10.0), int(r["tick"]))
        ticks[key][prn] = t_raw

    out_rows, fixes = [], []
    x0 = None
    for key in sorted(ticks):
        t_raw = ticks[key]
        if len(t_raw) < 4:
            continue
        spread_ms = (max(t_raw.values()) - min(t_raw.values())) * 1e3
        if spread_ms > 25:                   # all ranges are 67-86 ms: a 1 ms slip shows here
            if verbose:
                print(f"tick {key[1]}: transmit times spread {spread_ms:.1f} ms - skipped")
            continue
        sol = solve(t_raw, ephs, tropo=tropo, mask_deg=mask_deg, x0=x0)
        if sol is None:
            continue
        x0 = sol["pos"]                      # warm start the next tick
        fixes.append(sol)
        rms = float(np.sqrt(np.mean(sol["resid"] ** 2))) if len(sol["used"]) > 4 else float("nan")
        out_rows.append([key[1], f"{sol['t_rx']:.6f}", len(sol["used"]),
                         f"{sol['lat']:.7f}", f"{sol['lon']:.7f}", f"{sol['h']:.1f}",
                         f"{sol['bias_m']:.1f}", f"{sol['pdop']:.2f}", f"{rms:.2f}"])
        if verbose:
            print(f"tick {key[1]:3d}  {sol['lat']:+.6f} {sol['lon']:+.6f}  h {sol['h']:7.1f} m  "
                  f"PDOP {sol['pdop']:.1f}  sats {sol['used']}")

    for ch, n in sorted(skipped.items()):
        print(f"ch{ch}: {n} latch rows not used (settling, no ephemeris or no subframes)")
    if not fixes:
        print("no fixes: need >= 4 channels with ephemeris and decoded subframes at the same ticks")
        return

    with open(os.path.join(run, "position.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["tick", "gps_tow_s", "n_sats", "lat", "lon", "h_m", "clock_bias_m",
                    "pdop", "resid_rms_m"])
        w.writerows(out_rows)

    P = np.array([s["pos"] for s in fixes])
    med = np.median(P, axis=0)
    lat, lon, h = ecef_to_geodetic(med)
    R = enu_matrix(lat, lon)
    enu = (P - med) @ R.T
    last = fixes[-1]
    print(f"\n{len(fixes)} fixes from {len(ticks)} ticks, {len(last['used'])} satellites "
          f"(PRN {', '.join(map(str, last['used']))})")
    print("elevations: " + ", ".join(f"PRN {p} {e:.0f} deg" for p, e in last["el"].items()))
    print(f"DOP: PDOP {last['pdop']:.1f}  HDOP {last['hdop']:.1f}  VDOP {last['vdop']:.1f}")
    if len(last["used"]) == 4:
        print("only 4 satellites: the fix is exactly determined - no residuals, no outlier check")
    print(f"median position: {lat:+.6f}, {lon:+.6f}, h {h:.1f} m (ellipsoid)")
    print(f"scatter (1 sigma) of single fixes: east {enu[:, 0].std():.1f} m, "
          f"north {enu[:, 1].std():.1f} m, up {enu[:, 2].std():.1f} m")
    if truth is not None:
        t = geodetic_to_ecef(*truth)
        e = R @ (med - t)
        print(f"vs truth: east {e[0]:+.1f} m, north {e[1]:+.1f} m, up {e[2]:+.1f} m  "
              f"(horizontal {math.hypot(e[0], e[1]):.1f} m)")
    print(f"wrote {os.path.join(run, 'position.csv')}")


# ---------------------------------------------------------------- selftest
TEMPLATE_EPH = {      # a real broadcast orbit (PRN 8, Nov 2026); copies are rotated to make a sky
    "wn": 398, "ura": 0, "health": 0, "iodc": 75, "tgd": 4.66e-09, "toc": 352800,
    "af2": 0.0, "af1": -1.2278e-11, "af0": 2.752826e-04, "iode2": 75, "crs": 141.0,
    "dn": 4.5527e-09, "m0": -2.83158, "cuc": 6.9756e-06, "e": 0.0123417, "cus": 1.17514e-05,
    "sqrt_a": 5153.5959, "toe": 352800, "fit": 0, "cic": -7.823e-08, "omega0": -2.80190,
    "cis": -2.8126e-07, "i0": 0.94058, "crc": 144.03, "omega": 0.570549,
    "omegadot": -7.73997e-09, "iode3": 75, "idot": -2.2822e-10,
}


def selftest():
    rng = np.random.default_rng(1)
    ok = True

    # 1. grid mapping survives missed dumps and the 8-bit wrap
    dumps_full = np.arange(5000) % 256
    keep = np.ones(5000, bool)
    keep[[700, 701, 2500, 2501, 2502, 4000]] = False          # missed dumps
    dumps = dumps_full[keep].astype(np.uint8)
    idx = grid_index(dumps)
    bad = 0
    for true_k in range(1200, 4900, 37):                      # true grid index of the period
        latched = (dumps_full[true_k] - 1) % 256               # count before its own dump
        # records received when the line arrived: anywhere from 60 before to 10 after
        r_true = int(np.searchsorted(idx, true_k))
        for lag in (-60, -1, 0, 10):
            recs = int(np.clip(r_true + 1 + lag, 1, len(dumps)))
            if tick_grid_index(dumps, idx, recs, latched) != true_k:
                bad += 1
    print(f"grid mapping: {bad} errors")
    ok &= bad == 0

    # 2. code position -> transmit time round trip (phase is 16 bits: 4.5 mm steps)
    t0 = 345_000.0
    worst = 0.0
    for _ in range(1000):
        t_true = t0 + rng.uniform(0, 300)
        k = math.floor((t_true - t0) / CODE_MS)
        pos = (t_true - t0 - k * CODE_MS) * CHIP_RATE + PROMPT_LAG_CHIPS   # early-replica chips
        if pos >= 1023:                                    # early already in the next period
            k, pos = k + 1, pos - 1023
        chip, phase = int(pos), int(round((pos - int(pos)) * 65536))
        if phase == 65536:
            chip, phase = chip + 1, 0
        t_back = t0 + k * CODE_MS + (chip + phase / 65536 - PROMPT_LAG_CHIPS) / CHIP_RATE
        worst = max(worst, abs(t_back - t_true) * C)
    # float64 on a ~345000 s time of week resolves ~6e-11 s = ~2 cm: far below the real errors
    print(f"code position round trip: worst {worst * 1e3:.1f} mm")
    ok &= worst < 0.03

    # 3. solver: synthetic sky over a site, clock bias, troposphere, Earth rotation
    truth = (47.3, 8.5, 410.0)
    x_true = geodetic_to_ecef(*truth)
    t_rx_true = 352_900.0
    ephs = {}
    for k in range(24):
        e = dict(TEMPLATE_EPH)
        e["omega0"] = TEMPLATE_EPH["omega0"] + (k % 6) * math.pi / 3
        e["m0"] = TEMPLATE_EPH["m0"] + (k // 6) * math.pi / 2 + (k % 6) * 0.26
        r, _ = sat_position(e, t_rx_true)
        if math.degrees(elevation(x_true, r)) > 10:
            ephs[k + 1] = e
    for n_sats in (4, len(ephs)):
        use = dict(list(ephs.items())[:n_sats])
        t_raw = {}
        for p, e in use.items():
            t_tx = t_rx_true - 0.075
            for _ in range(10):                             # light-time iteration
                r, _ = sat_position(e, t_tx)
                rs = rotate_earth(r, t_rx_true - t_tx)
                travel = (np.linalg.norm(rs - x_true) + tropo_delay(elevation(x_true, rs))) / C
                t_tx = t_rx_true - travel
            r, ek = sat_position(e, t_tx)
            t_raw[p] = t_tx + sat_clock(e, t_tx, ek) - e["tgd"]   # what the sat clock read
        # The receiver's clock never enters t_raw (that comes from the code): the solver
        # has to find the receive instant itself, starting from the centre of the Earth.
        sol = solve(t_raw, use)
        err = np.linalg.norm(sol["pos"] - x_true) if sol else float("inf")
        dt = (sol["t_rx"] - t_rx_true) * 1e9 if sol else float("inf")
        print(f"solver, {n_sats} satellites (PDOP {sol['pdop']:.1f}): position error "
              f"{err * 1e3:.1f} mm, receive time error {dt:+.2f} ns")
        ok &= err < 0.05 and abs(dt) < 1

    print("\nSELFTEST PASSED" if ok else "\nSELFTEST FAILED")
    sys.exit(0 if ok else 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", nargs="?")
    ap.add_argument("--truth", nargs=3, type=float, metavar=("LAT", "LON", "H"),
                    help="known antenna position (deg, deg, m above ellipsoid) to report the error")
    ap.add_argument("--mask", type=float, default=None,
                    help="elevation mask, deg (only applied while > 4 satellites remain)")
    ap.add_argument("--no-tropo", action="store_true", help="skip the troposphere model")
    ap.add_argument("-v", "--verbose", action="store_true", help="print every fix")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        selftest()
    if not args.run:
        ap.error("give a run folder (or --selftest)")
    analyse(args.run, args.truth, args.mask, not args.no_tropo, args.verbose)


if __name__ == "__main__":
    main()
