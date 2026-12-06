#!/usr/bin/env python3
"""Turn a track.py run folder into replay data for the nav crate's host tests.

For each mode (dll / pll) and channel, writes what the firmware's tracking loop
would have seen per dump, as little-endian records:
    i32 dumps, i32 I_P, i32 Q_P, f32 carrier Doppler (Hz)
  dll: I/Q are the offline PLL's (pll_out_ch<n>.npz) - i.e. as if the board's
       PLL had been locked - and the Doppler is NCO Doppler - prompt frequency
  pll: the board's own prompts (prompts_pll_ch<n>.bin), Doppler = NaN
plus meas.csv rows of that mode and channels.csv, copied as-is.

Usage: export_replay.py RUN_DIR OUT_DIR
"""
import csv, os, shutil, struct, sys
import numpy as np

SIMS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../Sims")
sys.path.insert(0, os.path.abspath(SIMS))
from track import load_prompts            # noqa: E402
from position import grid_index           # noqa: E402

run, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
shutil.copy(os.path.join(run, "channels.csv"), out)
chans = {int(r["ch"]): r for r in csv.DictReader(open(os.path.join(run, "channels.csv")))}
for mode in ("dll", "pll"):
    rows = [r for r in csv.DictReader(open(os.path.join(run, "meas.csv"))) if r["mode"] == mode]
    if not rows:
        continue
    with open(os.path.join(out, f"meas_{mode}.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    for ch, c in chans.items():
        if mode == "dll":
            p_path, npz = os.path.join(run, f"prompts_ch{ch}.bin"), os.path.join(run, f"pll_out_ch{ch}.npz")
            if not (os.path.exists(p_path) and os.path.exists(npz)):
                continue
            p = load_prompts(p_path)
            d = np.load(npz)
            idx = grid_index(p["dumps"])
            I = np.round(d["I"][idx]).astype(np.int64)
            Q = np.round(d["Q"][idx]).astype(np.int64)
            fd = float(c["doppler_hz"]) - d["freq_hz"][idx]
        else:
            p_path = os.path.join(run, f"prompts_pll_ch{ch}.bin")
            if not os.path.exists(p_path):
                continue
            p = load_prompts(p_path)
            I, Q = p["ip"].astype(np.int64), p["qp"].astype(np.int64)
            fd = np.full(len(I), np.nan)
        I = np.clip(I, -2**31, 2**31 - 1); Q = np.clip(Q, -2**31, 2**31 - 1)
        rec = np.zeros(len(I), dtype=[("d", "<i4"), ("i", "<i4"), ("q", "<i4"), ("f", "<f4")])
        rec["d"], rec["i"], rec["q"], rec["f"] = p["dumps"], I, Q, fd
        rec.tofile(os.path.join(out, f"{mode}_ch{ch}.bin"))
        print(f"{mode} ch{ch} PRN {c['prn']}: {len(rec)} records")
for name in ("capture.bin", "acquisition.txt", "ephemeris.json", "position.csv"):
    if os.path.exists(os.path.join(run, name)):
        shutil.copy(os.path.join(run, name), out)
