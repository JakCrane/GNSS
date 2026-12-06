//! Galileo E1 acquisition on a board capture, sized for the MCU.
//!
//! A full BOC(1,1) search (Sims/galileo_acquire.py) needs the whole +-2 MHz band, i.e.
//! 16384-point FFTs per 4 ms code period. Instead this uses the "sideband" method: mix the
//! lower BOC lobe (IF - 1.023 MHz = exactly 3/16 of the sample rate) down to baseband,
//! where it looks like a plain BPSK signal carrying the code, and correlate that with the
//! pilot (E1-C) code alone. That fits 2048 samples per ms, so 8192-point FFTs, at a cost
//! of ~3-4 dB against the full method - fine for the satellites the receiver can use.
//! The LOWER lobe because the MAX2769's IF filter (2.5 MHz wide by default, centred a
//! little below the 4.092 MHz IF) passes it fully but cuts into the upper one.
//!
//! As the GPS search: each 4 ms block is FFT'd once (and once more shifted by -125 Hz);
//! Doppler bins of 250 Hz are rotations of that spectrum, 125 Hz steps come from the
//! shifted copy; block spectra are kept as 16-bit values so everything fits the GPS
//! acquisition's buffer. Metric: peak / best other peak in the row (+-1 chip excluded).
//! The Doppler is then sharpened in the time domain (coarse power search, then the phase
//! step between the two 4 ms blocks, squared so data / secondary-code flips drop out).

use libm::{atan2, cos, sin};

use crate::consts::FS;
use crate::fft::{Fft8k, C32};
use crate::galileo;

pub const GN: usize = 8192;            // samples per 4 ms block (2048 / ms)
const BLOCK: usize = 65472;            // capture samples per 4 ms block
pub const NB: usize = 2;               // blocks in a capture (8.008 ms)
pub const DOP_STEP: f32 = 125.0;
pub const N_DOP: i32 = 40;             // bins -40..=40: +-5 kHz
/// Noise alone gives ~1.2-1.6 with this search; see tests/galacq.rs for real satellites.
pub const THRESHOLD: f32 = 2.5;
const CHIPS: f32 = galileo::CODE_CHIPS as f32;

#[derive(Clone, Copy, Default, Debug)]
#[repr(C)]
pub struct CI16 {
    pub re: i16,
    pub im: i16,
}

/// Scratch memory (~256 KB): two 4 ms blocks x (plain, -125 Hz) spectra as i16, the code
/// spectrum (i16 too), a work row and the accumulator.
pub struct GalBuffers {
    pub spec: [[CI16; GN]; 2 * NB],
    pub scale: [f32; 2 * NB],
    pub code: [CI16; GN],
    pub code_scale: f32,
    pub work: [C32; GN],
    pub acc: [f32; GN],
}

impl GalBuffers {
    pub const fn new() -> Self {
        const Z: C32 = C32 { re: 0.0, im: 0.0 };
        const ZI: CI16 = CI16 { re: 0, im: 0 };
        Self { spec: [[ZI; GN]; 2 * NB], scale: [0.0; 2 * NB], code: [ZI; GN], code_scale: 0.0,
               work: [Z; GN], acc: [0.0; GN] }
    }
}

#[inline(always)]
pub(crate) fn sample(cap: &[u8], n: usize) -> f32 {
    let p = (cap[n >> 2] >> (6 - 2 * (n & 3))) & 3;
    let v = if p & 2 != 0 { 3.0 } else { 1.0 };
    if p & 1 != 0 { v } else { -v }
}

/// Sideband centre: IF - 1.023 MHz = 3/16 of the sample rate.
const SB16: f64 = 3.0;

/// exp(-j 2 pi 3 k / 16): mixes IF - 1.023 MHz (= 3/16 fs) to 0.
pub(crate) fn rot16() -> [(f32, f32); 16] {
    let mut r = [(0.0, 0.0); 16];
    for (k, v) in r.iter_mut().enumerate() {
        let a = -2.0 * core::f64::consts::PI * SB16 * k as f64 / 16.0;
        *v = (cos(a) as f32, sin(a) as f32);
    }
    r
}

/// Spectra of block `b` (call for b = 0..NB).
pub fn prepare_block(buf: &mut GalBuffers, fft: &Fft8k, cap: &[u8], mean: f32, b: usize) {
    let rot = rot16();
    let w = 2.0 * core::f64::consts::PI * DOP_STEP as f64 / FS;    // -125 Hz, rad/sample
    let base = b * BLOCK;
    for m in 0..GN {
        let n0 = (m * BLOCK) >> 13;
        let n1 = ((m + 1) * BLOCK) >> 13;
        let (mut re, mut im) = (0f32, 0f32);
        for n in n0..n1 {
            let x = sample(cap, base + n) - mean;
            let (c, s) = rot[(base + n) & 15];
            re += x * c;
            im += x * s;
        }
        buf.work[m] = C32::new(re, im);
    }
    // the plain spectrum, then (from the same baseband samples, re-mixed) the -125 Hz one
    fft.forward(&mut buf.work);
    buf.scale[b] = quantise(&buf.work, &mut buf.spec[b]);
    for m in 0..GN {
        let n0 = (m * BLOCK) >> 13;
        let n1 = ((m + 1) * BLOCK) >> 13;
        let (mut re, mut im) = (0f32, 0f32);
        for n in n0..n1 {
            let x = sample(cap, base + n) - mean;
            let (c, s) = rot[(base + n) & 15];
            re += x * c;
            im += x * s;
        }
        let a = -w * (base + n0) as f64;
        buf.work[m] = C32::new(re, im).mul(C32::new(cos(a) as f32, sin(a) as f32));
    }
    fft.forward(&mut buf.work);
    buf.scale[NB + b] = quantise(&buf.work, &mut buf.spec[NB + b]);
}

/// 16-bit copy of a spectrum with one scale factor (returned).
fn quantise(row: &[C32; GN], out: &mut [CI16; GN]) -> f32 { quantise_n(row, out) }

pub(crate) fn quantise_n<const M: usize>(row: &[C32; M], out: &mut [CI16; M]) -> f32 {
    let mx = row.iter().fold(1e-9f32, |a, c| a.max(c.re.abs()).max(c.im.abs()));
    let sc = 32000.0 / mx;
    for (o, c) in out.iter_mut().zip(row.iter()) {
        *o = CI16 { re: (c.re * sc) as i16, im: (c.im * sc) as i16 };
    }
    1.0 / sc
}

#[derive(Clone, Copy, Debug, Default)]
pub struct GalAcq {
    pub prn: u8,
    pub ratio: f32,
    pub doppler: f32,        // Hz, coarse (bin centre)
    pub code_phase: f32,     // chips (delay of the code start from the capture start), 0..4092
}

/// One PRN's search, one Doppler bin per `step`.
pub struct GalSearch {
    prn: u8,
    d: i32,
    b: usize,                     // next block of the current bin (one per `step`)
    best: (f32, i32, usize),
    second: f32,
}

impl GalSearch {
    pub fn new(buf: &mut GalBuffers, fft: &Fft8k, prn: u8) -> Self {
        for m in 0..GN {
            let k = ((m as f32 + 0.5) * CHIPS / GN as f32) as usize;
            let c = galileo::chip(prn, false, k.min(galileo::CODE_CHIPS - 1));
            buf.work[m] = C32::new(if c == 0 { 1.0 } else { -1.0 }, 0.0);
        }
        fft.forward(&mut buf.work);
        buf.code_scale = quantise(&buf.work, &mut buf.code);
        Self { prn, d: -N_DOP, b: 0, best: (-1.0, 0, 0), second: 1.0 }
    }

    pub fn step(&mut self, buf: &mut GalBuffers, fft: &Fft8k) -> Option<GalAcq> {
        let d = self.d;
        let (k, half) = if d % 2 == 0 { (d / 2, 0) } else { ((d - 1) / 2, NB) };
        let k = k.rem_euclid(GN as i32) as usize;
        if self.b == 0 { buf.acc.iter_mut().for_each(|a| *a = 0.0); }
        {
            let b = self.b;
            let spec = &buf.spec[half + b];
            let sc = buf.scale[half + b];
            let cs = buf.code_scale;
            let (w0, w1) = buf.work.split_at_mut(GN - k);
            let (c0, c1) = buf.code.split_at(GN - k);
            for ((w, s), c) in w0.iter_mut().zip(spec[k..].iter()).zip(c0.iter()) {
                let y = C32::new(s.re as f32 * sc, s.im as f32 * sc).mul_conj(C32::new(c.re as f32 * cs, c.im as f32 * cs));
                *w = C32::new(y.re, -y.im);
            }
            for ((w, s), c) in w1.iter_mut().zip(spec[..k].iter()).zip(c1.iter()) {
                let y = C32::new(s.re as f32 * sc, s.im as f32 * sc).mul_conj(C32::new(c.re as f32 * cs, c.im as f32 * cs));
                *w = C32::new(y.re, -y.im);
            }
            fft.forward(&mut buf.work);
            for (a, v) in buf.acc.iter_mut().zip(buf.work.iter()) { *a += v.norm2(); }
        }
        self.b += 1;
        if self.b < NB { return None; }
        self.b = 0;
        let (mut peak, mut loc) = (-1.0f32, 0usize);
        for (s, &a) in buf.acc.iter().enumerate() {
            if a > peak { peak = a; loc = s; }
        }
        if peak > self.best.0 {
            let mut second = 0f32;
            for (s, &a) in buf.acc.iter().enumerate() {
                let dist = (s as i32 - loc as i32).rem_euclid(GN as i32);
                if dist.min(GN as i32 - dist) > 2 && a > second { second = a; }
            }
            self.best = (peak, d, loc);
            self.second = second.max(1e-12);
        }
        self.d += 1;
        if self.d <= N_DOP { return None; }
        Some(GalAcq {
            prn: self.prn,
            ratio: self.best.0 / self.second,
            doppler: self.best.1 as f32 * DOP_STEP,
            code_phase: self.best.2 as f32 * CHIPS / GN as f32,
        })
    }
}

/// Prompt (lower sideband, plain pilot code) of each 4 ms block at full rate, for a
/// Doppler `fd` and code phase.
fn prompts(cap: &[u8], mean: f32, prn: u8, fd: f64, code_phase: f32) -> [(f64, f64); NB] {
    let shift = libm::roundf(code_phase * 16.0) as i64;
    let w = -2.0 * core::f64::consts::PI * (FS * SB16 / 16.0 + fd) / FS;
    let mut z = [(0f64, 0f64); NB];
    for (b, zb) in z.iter_mut().enumerate() {
        let base = b * BLOCK;
        let (mut re, mut im) = (0f64, 0f64);
        let mut n = 0;
        while n < BLOCK {
            let a = w * (base + n) as f64;
            let (mut pr, mut pi) = (cos(a), sin(a));
            let (sr, si) = (cos(w), sin(w));
            let end = (n + 2048).min(BLOCK);
            while n < end {
                let k = ((n as i64 - shift).rem_euclid(BLOCK as i64) / 16) as usize;
                let c = if galileo::chip(prn, false, k) == 0 { 1.0 } else { -1.0 };
                let x = (sample(cap, base + n) - mean) as f64 * c;
                re += x * pr;
                im += x * pi;
                let t = pr * sr - pi * si;
                pi = pr * si + pi * sr;
                pr = t;
                n += 1;
            }
        }
        *zb = (re, im);
    }
    z
}

/// Sharpen a coarse Doppler (+-62.5 Hz of a bin centre) to a few Hz.
pub fn refine_doppler(cap: &[u8], mean: f32, r: &GalAcq) -> f32 {
    // 1. power over the two blocks, 10 Hz apart across the bin
    let mut best = (f64::MIN, r.doppler as f64);
    let mut f = r.doppler as f64 - 70.0;
    while f <= r.doppler as f64 + 70.0 {
        let z = prompts(cap, mean, r.prn, f, r.code_phase);
        let p: f64 = z.iter().map(|(a, b)| a * a + b * b).sum();
        if p > best.0 { best = (p, f); }
        f += 10.0;
    }
    // 2. phase step between the blocks, squared (sign flips drop out): +-62.5 Hz
    let z = prompts(cap, mean, r.prn, best.1, r.code_phase);
    let sq = |(a, b): (f64, f64)| (a * a - b * b, 2.0 * a * b);
    let (ar, ai) = sq(z[1]);
    let (br, bi) = sq(z[0]);
    let dphi = atan2(ai * br - ar * bi, ar * br + ai * bi) / 2.0;
    (best.1 + dphi / (2.0 * core::f64::consts::PI * 4e-3)) as f32
}
