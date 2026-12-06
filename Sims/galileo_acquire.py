#!/usr/bin/env python3
"""Galileo E1 acquisition on a capture.bin from the board (offline, on the PC).

Galileo E1 OS is broadcast on the same 1575.42 MHz as GPS L1 C/A, so the board's
existing captures (16.368 MHz, 2-bit, IF 4.092 MHz) already contain it. Differences
from acquire.py (GPS):
  - codes are 4092 chips at 1.023 Mchip/s = 4 ms, stored tables (not LFSRs):
    data/galileo_e1_codes.npz, from the Galileo OS SIS ICD (via gnss-sdr)
  - BOC(1,1): each chip is multiplied by a 1.023 MHz square subcarrier (+ then -),
    which splits the signal into two lobes at +-1.023 MHz and gives the correlation
    side peaks at +-0.5 chip
  - two components: E1-B (data, 250 sym/s: a sign flip possible every 4 ms) and
    E1-C (pilot: no data, but a 25-chip secondary code also flipping every 4 ms).
    Both are searched and added non-coherently
  - 4 ms coherent blocks, so Doppler bins every 125 Hz (vs 500 Hz for GPS); a
    capture (8 ms) holds two blocks, summed non-coherently
Metric as acquire.py: peak / best other peak in the same Doppler row, here with
+-1.5 chips around the peak excluded (the BOC side peaks).

The board's MAX2769 IF filter is 2.5 MHz wide by default, which cuts the outer half
of each BOC lobe: expect Galileo to look a few dB weaker than its true C/N0.
(`rf 0 A2939B3` on the board sets 4.2 MHz, with LNA2 forced - see Firmware main.rs.)

Usage:  python3 galileo_acquire.py CAPTURE.bin [...]   [--noise]
  --noise  also run with codes that no satellite uses (scrambled), to show the
           ratio noise alone reaches with this search
"""
import os
import sys

import numpy as np

from acquire import FS, F_IF, load

CHIPS = 4092
SPB = 16                           # samples per chip (16.368 MHz / 1.023 MHz)
N = CHIPS * SPB                    # 65472 samples = 4 ms
DOPPLER_MAX = 6000                 # Hz: satellite motion + this board's clock offset
DOPPLER_STEP = 125                 # Hz: suits 4 ms coherent integration
EXCLUDE = int(1.5 * SPB)           # samples either side of the peak (BOC side peaks)
THRESHOLD = 2.5                    # same as acquire.py; check against --noise

HERE = os.path.dirname(os.path.abspath(__file__))
_codes = np.load(os.path.join(HERE, "data", "galileo_e1_codes.npz"))
CODE_B, CODE_C = _codes["b"], _codes["c"]          # (50, 4092) bits, 0 -> +1


def replica(bits: np.ndarray) -> np.ndarray:
    """4 ms BOC(1,1) replica at 16.368 MHz: chip value x (+1 first half, -1 second half)."""
    chips = 1 - 2 * bits.astype(np.float32)
    sub = np.where(np.arange(SPB) < SPB // 2, 1.0, -1.0).astype(np.float32)
    return (chips[:, None] * sub[None, :]).ravel()


def acquire(x: np.ndarray, rep_b: np.ndarray, rep_c: np.ndarray):
    """Search one satellite. Returns (ratio, Doppler Hz, code phase chips)."""
    n_blk = len(x) // N
    t = np.arange(N) / FS
    fb, fc = np.conj(np.fft.fft(rep_b)), np.conj(np.fft.fft(rep_c))
    dopplers = np.arange(-DOPPLER_MAX, DOPPLER_MAX + 1, DOPPLER_STEP)
    best = (-1.0, 0.0, 0, None)
    for fd in dopplers:
        carrier = np.exp(-2j * np.pi * (F_IF + fd) * t)
        row = np.zeros(N)
        for b in range(n_blk):
            X = np.fft.fft(x[b * N:(b + 1) * N] * carrier)
            row += np.abs(np.fft.ifft(X * fb)) ** 2 + np.abs(np.fft.ifft(X * fc)) ** 2
        k = int(np.argmax(row))
        if row[k] > best[0]:
            best = (row[k], fd, k, row)
    peak, fd, k, row = best
    idx = (np.arange(-EXCLUDE, EXCLUDE + 1) + k) % N
    row = row.copy()
    row[idx] = 0
    return peak / row.max(), fd, k / SPB


def main():
    paths = [a for a in sys.argv[1:] if not a.startswith("--")]
    noise = "--noise" in sys.argv
    if not paths:
        sys.exit(__doc__)
    rng = np.random.default_rng(1)
    for path in paths:
        x = load(path)
        x -= x.mean()
        print(f"\n{path}: {len(x) / FS * 1e3:.2f} ms, {len(x) // N} x 4 ms blocks, "
              f"Doppler +-{DOPPLER_MAX} Hz in {DOPPLER_STEP} Hz steps")
        print("  PRN  ratio  Doppler(Hz)  code phase(chips)")
        found = []
        for prn in range(1, 51):
            r, fd, ph = acquire(x, replica(CODE_B[prn - 1]), replica(CODE_C[prn - 1]))
            mark = "  <-- ACQUIRED" if r > THRESHOLD else ""
            if r > THRESHOLD:
                found.append(prn)
            print(f"  E{prn:02d}  {r:5.2f}  {fd:+8.0f}     {ph:8.1f}{mark}")
        print(f"  acquired: {['E%02d' % p for p in found] or 'none'}")
        if noise:
            rs = []
            for _ in range(10):
                fake_b = rng.integers(0, 2, CHIPS).astype(np.uint8)
                fake_c = rng.integers(0, 2, CHIPS).astype(np.uint8)
                rs.append(acquire(x, replica(fake_b), replica(fake_c))[0])
            print(f"  noise (10 codes no satellite uses): ratios {np.round(sorted(rs), 2)}")


if __name__ == "__main__":
    main()
