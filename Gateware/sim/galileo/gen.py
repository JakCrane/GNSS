# Synthetic 2-bit IF samples for the channel testbench: a Galileo E1 signal (PRN E21) and
# a GPS L1 C/A signal (PRN 5), each with Doppler, data, noise, MAX2769-like quantisation.
import sys, json, numpy as np
sys.path.insert(0, "/home/jak/Documents/Projects/GNSS/Sims")
from acquire import ca_code
FS, F_IF, L1 = 16.368e6, 4.092e6, 1575.42e6
rng = np.random.default_rng(7)
codes = np.load("/home/jak/Documents/Projects/GNSS/Sims/data/galileo_e1_codes.npz")
CS25 = np.array([1 - 2 * int(c) for c in "0011100000001010110110010"])

def quantise(x):               # 2-bit sign/magnitude, threshold ~1 sigma -> +-1 / +-3
    return np.where(x >= 0, 1, -1) * np.where(np.abs(x) > 1.0, 3, 1)

def write(name, s):            # value -> 2-bit code {mag,sign}: -1:0 +1:1 -3:2 +3:3
    m = {-1: 0, 1: 1, -3: 2, 3: 3}
    with open(name, "w") as f:
        f.write("\n".join("%x" % m[int(v)] for v in s) + "\n")

info = {}
fd = 1000.0
rate = 1.023e6 * (1 + fd / L1)
A = 0.25                       # signal amplitude vs noise sigma 1: ~ 45 dB-Hz-ish after 4 ms
n = np.arange(420_000)
phi0 = 0.7
# ---- Galileo E1, PRN 21
prn = 21
cb = 1 - 2 * codes["b"][prn - 1].astype(int)
cc = 1 - 2 * codes["c"][prn - 1].astype(int)
n0 = 5000.0                    # sample where code period 0 starts
cp = (n - n0) * rate / FS
chip_all = np.floor(cp).astype(np.int64)
chip = chip_all % 4092
period = chip_all // 4092
sub = np.where(cp - np.floor(cp) < 0.5, 1, -1)
nper = int(period.max()) + 2
d = rng.choice([-1, 1], nper)
pidx = (period - period.min())
B = cb[chip] * sub * d[pidx]
C = cc[chip] * sub * CS25[pidx % 25]
e1 = (B - C) / np.sqrt(2)
x = A * e1 * np.cos(2 * np.pi * (F_IF + fd) * n / FS + phi0) + rng.standard_normal(len(n))
write("gal_samples.hex", quantise(x))
# code memory: word k = {C byte k, B byte k}, first chip in the MSB; bit 1 = -1
cbits, bbits = codes["c"][prn - 1], codes["b"][prn - 1]
words = []
for k in range(512):
    cbyte = bbyte = 0
    for j in range(8):
        i = 8 * k + j
        cbyte = (cbyte << 1) | (int(cbits[i]) if i < 4092 else 0)
        bbyte = (bbyte << 1) | (int(bbits[i]) if i < 4092 else 0)
    words.append((cbyte << 8) | bbyte)
open("gal_code21.hex", "w").write("\n".join("%04x" % w for w in words) + "\n")
# wrong satellite's codes, for the cross-correlation check
cbits, bbits = codes["c"][22 - 1], codes["b"][22 - 1]
words = []
for k in range(512):
    cbyte = bbyte = 0
    for j in range(8):
        i = 8 * k + j
        cbyte = (cbyte << 1) | (int(cbits[i]) if i < 4092 else 0)
        bbyte = (bbyte << 1) | (int(bbits[i]) if i < 4092 else 0)
    words.append((cbyte << 8) | bbyte)
open("gal_code22.hex", "w").write("\n".join("%04x" % w for w in words) + "\n")
# expected -d*s per period (relation between data and pilot prompts), from period 0
p0 = int(-period.min())
info["gal_expect"] = [int(-d[p0 + k] * CS25[(p0 + k) % 25]) for k in range(6)]
# ---- GPS C/A, PRN 5, 50 bps data
ca = ca_code(5)
cp = (n - n0) * rate / FS
chip_all = np.floor(cp).astype(np.int64)
chip = chip_all % 1023
ms = chip_all // 1023
bits = rng.choice([-1, 1], int(ms.max() - ms.min()) // 20 + 3)
g = ca[chip] * bits[(ms - ms.min()) // 20]
x = A * np.sqrt(0.5) * g * np.cos(2 * np.pi * (F_IF + fd) * n / FS + phi0) + rng.standard_normal(len(n))
write("gps_samples.hex", quantise(x))
info["code_fword"] = int(round(rate / FS * 2**32))
info["carr_fword"] = int(round((F_IF + fd) / FS * 2**32))
info["n0"] = n0
json.dump(info, open("info.json", "w"))
print(info)
