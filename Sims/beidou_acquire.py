#!/usr/bin/env python3
"""BeiDou B1C acquisition on a capture.bin from the board (offline, on the PC).

B1C is broadcast by the BeiDou-3 satellites (MEO / IGSO) on 1575.42 MHz, the same carrier
as GPS L1 C/A and Galileo E1, so the board's captures (16.368 MHz, 2-bit, IF 4.092 MHz)
already hold it. The signal (BDS-SIS-ICD-B1C-1.0):
  - data component (1/4 of the power): 10230-chip Weil code, BOC(1,1), one 100 sym/s
    B-CNAV1 symbol per 10 ms code period
  - pilot (3/4): another 10230-chip Weil code, QMBOC (mostly BOC(1,1)), with an 1800-chip
    secondary code (one chip per 10 ms period, 18 s long). Data and pilot are in phase
    quadrature.
  - codes: Weil codes from the 10243-long Legendre sequence, phase difference w and
    truncation point p per PRN (tables from the ICD, as in T. Takasu's PocketSDR,
    BSD-2-clause, (c) 2021-2026 T. Takasu)
A capture is 8 ms: shorter than one 10 ms period. Each 4 ms half is placed where it falls in
a 10 ms period, the rest zero, and correlated circularly against the code (exactly a
partial-period correlation);
the two halves and both components add non-coherently (a data or secondary-code sign
change can fall inside a half). Doppler bins every 125 Hz.
Metric as galileo_acquire.py: peak / best other peak in the same Doppler row, +-1.5 chips
around the peak excluded.

Usage:  python3 beidou_acquire.py CAPTURE.bin [...]   [--prn 19-46] [--noise]
  --noise  also search PRNs 1-5 (BeiDou-2 GEO satellites, which have no B1C): what noise
           alone reaches
"""
import sys

import numpy as np

from acquire import FS, F_IF, load

CHIPS = 10230
SPB = 16
N = CHIPS * SPB                    # 163680 samples = 10 ms
BLOCK = 65472                      # 4 ms
DOPPLER_MAX = 6000
DOPPLER_STEP = 125
EXCLUDE = int(1.5 * SPB)

# BDS-SIS-ICD-B1C-1.0 tables (PRN 1-63), via PocketSDR sdr_code.py
B1CD_PH = (2678, 4802, 958, 859, 3843, 2232, 124, 4352, 1816, 1126, 1860, 4800, 2267, 424, 4192, 4333, 2656,
           4148, 243, 1330, 1593, 1470, 882, 3202, 5095, 2546, 1733, 4795, 4577, 1627, 3638, 2553, 3646, 1087,
           1843, 216, 2245, 726, 1966, 670, 4130, 53, 4830, 182, 2181, 2006, 1080, 2288, 2027, 271, 915, 497,
           139, 3693, 2054, 4342, 3342, 2592, 1007, 310, 4203, 455, 4318)
B1CD_TR = (699, 694, 7318, 2127, 715, 6682, 7850, 5495, 1162, 7682, 6792, 9973, 6596, 2092, 19, 10151, 6297,
           5766, 2359, 7136, 1706, 2128, 6827, 693, 9729, 1620, 6805, 534, 712, 1929, 5355, 6139, 6339, 1470,
           6867, 7851, 1162, 7659, 1156, 2672, 6043, 2862, 180, 2663, 6940, 1645, 1582, 951, 6878, 7701, 1823,
           2391, 2606, 822, 6403, 239, 442, 6769, 2560, 2502, 5072, 7268, 341)
B1CP_PH = (796, 156, 4198, 3941, 1374, 1338, 1833, 2521, 3175, 168, 2715, 4408, 3160, 2796, 459, 3594, 4813,
           586, 1428, 2371, 2285, 3377, 4965, 3779, 4547, 1646, 1430, 607, 2118, 4709, 1149, 3283, 2473, 1006,
           3670, 1817, 771, 2173, 740, 1433, 2458, 3459, 2155, 1205, 413, 874, 2463, 1106, 1590, 3873, 4026,
           4272, 3556, 128, 1200, 130, 4494, 1871, 3073, 4386, 4098, 1923, 1176)
B1CP_TR = (7575, 2369, 5688, 539, 2270, 7306, 6457, 6254, 5644, 7119, 1402, 5557, 5764, 1073, 7001, 5910,
           10060, 2710, 1546, 6887, 1883, 5613, 5062, 1038, 10170, 6484, 1718, 2535, 1158, 526, 7331, 5844,
           6423, 6968, 1280, 1838, 1989, 6468, 2091, 1581, 1453, 6252, 7122, 7711, 7216, 2113, 1095, 1628, 1713,
           6102, 6123, 6070, 1115, 8047, 6795, 2575, 53, 1729, 6388, 682, 5565, 7160, 2277)


def legendre(n):
    L = np.ones(n, dtype=np.int8)                  # +1 = bit 0
    L[(np.arange(1, n) ** 2) % n] = -1             # quadratic residues: bit 1
    return L


LEG = legendre(10243)


def weil(ph, tr, prn):
    k = (np.arange(CHIPS) + tr[prn - 1] - 1) % 10243
    return LEG[k] * LEG[(k + ph[prn - 1]) % 10243]


def replica(code):
    """+-1 chips -> BOC(1,1) samples at 16.368 MHz (16 per chip: 8 +, 8 -)."""
    sub = np.repeat([1, -1], SPB // 2)
    return (code[:, None] * sub[None, :]).ravel().astype(np.float32)


def search(x, prn):
    spec = [np.conj(np.fft.fft(replica(weil(ph, tr, prn)))) for ph, tr in ((B1CP_PH, B1CP_TR), (B1CD_PH, B1CD_TR))]
    t = np.arange(BLOCK) / FS
    best = (0, 0, 0, 0)
    for fd in range(-DOPPLER_MAX, DOPPLER_MAX + 1, DOPPLER_STEP):
        acc = np.zeros(N)
        for b in range(2):
            seg = x[b * BLOCK:(b + 1) * BLOCK] * np.exp(-2j * np.pi * (F_IF + fd) * (t + b * BLOCK / FS))
            pad = np.zeros(N, complex)
            pad[b * BLOCK:(b + 1) * BLOCK] = seg      # where it falls in the 10 ms period
            S = np.fft.fft(pad)
            for c in spec:
                acc += np.abs(np.fft.ifft(S * c)) ** 2
        k = int(np.argmax(acc))
        d = np.abs((np.arange(N) - k + N // 2) % N - N // 2)
        other = acc[d > EXCLUDE].max()
        r = acc[k] / other
        if r > best[0]:
            best = (r, fd, k, acc[k])
    return best


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    prns = list(range(19, 47))
    if "--prn" in sys.argv:
        a, b = sys.argv[sys.argv.index("--prn") + 1].split("-")
        prns = list(range(int(a), int(b) + 1))
        args = [x for x in args if x != f"{a}-{b}"]
    noise = "--noise" in sys.argv
    for path in args:
        x = load(path).astype(np.float32)
        x = x - x.mean()
        print(f"{path}: {len(x)} samples")
        found = []
        for prn in (list(range(1, 6)) if noise else []) + prns:
            r, fd, k, _ = search(x, prn)
            tag = " (noise check: no B1C on this PRN)" if prn <= 5 else ""
            mark = "  <== " if r > 2.2 and prn > 5 else ""
            print(f"  C{prn:02d}: ratio {r:5.2f}  Doppler {fd:+6d} Hz  code phase {k / SPB:8.1f} chips{tag}{mark}",
                  flush=True)
            if r > 2.2 and prn > 5:
                found.append(prn)
        print(f"  likely present: {found}")


if __name__ == "__main__":
    main()
