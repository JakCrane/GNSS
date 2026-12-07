//! BeiDou B1C acquisition on a board capture, sized for the MCU.
//!
//! The same "sideband" method as Galileo (galacq.rs): the lower BOC(1,1) lobe (IF - 1.023
//! MHz = 3/16 of the sample rate) is mixed to baseband and correlated with the plain pilot
//! code. Differences: the code period is 10 ms (10230 chips), longer than a capture (8 ms).
//! So each 4 ms block is placed where it falls in a 10 ms period, the rest zero, and
//! correlated circularly against one code period: exactly a partial-period correlation.
//! 16384 points per 10 ms (1.6368 Msps). The two blocks add non-coherently (the pilot's
//! secondary code can flip the sign at a period boundary, which may fall anywhere).
//! FFT bins are 100 Hz apart (1 / 10 ms); 4 ms of signal gives a +-250 Hz wide response,
//! so the rotated-spectrum bins are the Doppler steps, no shifted copies needed.
//!
//! Memory (too much for the AXI RAM alone): `BdsBuffers` (block + code spectra, 16-bit,
//! 192 KB) and `BdsWork` (work row + accumulator, 192 KB) and the 16k FFT's twiddles
//! (64 KB) - the firmware puts the last two in the D2 SRAM.

use libm::{cos, sin};

use crate::bds;
use crate::consts::FS;
use crate::fft::{FftG, C32};
use crate::galacq::{quantise_n, rot16, sample, CI16};

pub type Fft16k = FftG<16384, 8192, 14>;
pub const BN: usize = 16384;            // points per 10 ms period
const PERIOD: usize = 163_680;          // samples per 10 ms
const BLOCK: usize = 65_472;            // capture samples per 4 ms block
pub const NB: usize = 2;
pub const DOP_STEP: f32 = 100.0;
pub const N_DOP: i32 = 50;              // bins -50..=50: +-5 kHz
/// Noise alone gives ~1.2-1.6 (tests/bdsacq.rs, PRNs without B1C).
pub const THRESHOLD: f32 = 2.3;
const CHIPS: f32 = bds::CODE_CHIPS as f32;

pub struct BdsBuffers {
    pub spec: [[CI16; BN]; NB],
    pub scale: [f32; NB],
    pub code: [CI16; BN],
    pub code_scale: f32,
}

impl BdsBuffers {
    pub const fn new() -> Self {
        const ZI: CI16 = CI16 { re: 0, im: 0 };
        Self { spec: [[ZI; BN]; NB], scale: [0.0; NB], code: [ZI; BN], code_scale: 0.0 }
    }
}

pub struct BdsWork {
    pub work: [C32; BN],
    pub acc: [f32; BN],
}

impl BdsWork {
    pub const fn new() -> Self {
        Self { work: [C32 { re: 0.0, im: 0.0 }; BN], acc: [0.0; BN] }
    }
}

/// Spectrum of block `b` (call for b = 0..NB): the block at its place in a 10 ms period.
pub fn prepare_block(buf: &mut BdsBuffers, wk: &mut BdsWork, fft: &Fft16k, cap: &[u8], mean: f32, b: usize) {
    let rot = rot16();
    let (lo, hi) = (b * BLOCK, (b + 1) * BLOCK);
    for m in 0..BN {
        let n0 = (m * PERIOD) / BN;
        let n1 = ((m + 1) * PERIOD) / BN;
        let (mut re, mut im) = (0f32, 0f32);
        for n in n0.max(lo)..n1.min(hi) {
            let x = sample(cap, n) - mean;
            let (c, s) = rot[n & 15];
            re += x * c;
            im += x * s;
        }
        wk.work[m] = C32::new(re, im);
    }
    fft.forward(&mut wk.work);
    buf.scale[b] = quantise_n(&wk.work, &mut buf.spec[b]);
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BdsAcq {
    pub prn: u8,
    pub ratio: f32,
    pub doppler: f32,        // Hz, coarse (bin centre)
    pub code_phase: f32,     // chips: the code period started this long after the capture start
}

/// One PRN's search, one block of one Doppler bin per `step`.
pub struct BdsSearch {
    prn: u8,
    d: i32,
    d_end: i32,
    b: usize,
    best: (f32, i32, usize),
    second: f32,
}

impl BdsSearch {
    pub fn new(buf: &mut BdsBuffers, wk: &mut BdsWork, fft: &Fft16k, prn: u8) -> Self {
        for m in 0..BN {
            let k = ((m as f32 + 0.5) * CHIPS / BN as f32) as usize;
            let c = bds::chip(prn, false, k.min(bds::CODE_CHIPS - 1));
            wk.work[m] = C32::new(if c == 0 { 1.0 } else { -1.0 }, 0.0);
        }
        fft.forward(&mut wk.work);
        buf.code_scale = quantise_n(&wk.work, &mut buf.code);
        Self { prn, d: -N_DOP, d_end: N_DOP, b: 0, best: (-1.0, 0, 0), second: 1.0 }
    }

    /// The same search over Doppler bins `center - half ..= center + half` only (bins of
    /// DOP_STEP): re-finding a satellite already found, whose Doppler can only have drifted
    /// a little since.
    pub fn around(buf: &mut BdsBuffers, wk: &mut BdsWork, fft: &Fft16k, prn: u8, center: i32, half: i32) -> Self {
        let mut s = Self::new(buf, wk, fft, prn);
        s.d = (center - half).max(-N_DOP);
        s.d_end = (center + half).min(N_DOP);
        s
    }

    pub fn step(&mut self, buf: &BdsBuffers, wk: &mut BdsWork, fft: &Fft16k) -> Option<BdsAcq> {
        let d = self.d;
        let k = d.rem_euclid(BN as i32) as usize;
        if self.b == 0 { wk.acc.iter_mut().for_each(|a| *a = 0.0); }
        {
            let spec = &buf.spec[self.b];
            let sc = buf.scale[self.b];
            let cs = buf.code_scale;
            let (w0, w1) = wk.work.split_at_mut(BN - k);
            let (c0, c1) = buf.code.split_at(BN - k);
            for ((w, s), c) in w0.iter_mut().zip(spec[k..].iter()).zip(c0.iter()) {
                let y = C32::new(s.re as f32 * sc, s.im as f32 * sc).mul_conj(C32::new(c.re as f32 * cs, c.im as f32 * cs));
                *w = C32::new(y.re, -y.im);
            }
            for ((w, s), c) in w1.iter_mut().zip(spec[..k].iter()).zip(c1.iter()) {
                let y = C32::new(s.re as f32 * sc, s.im as f32 * sc).mul_conj(C32::new(c.re as f32 * cs, c.im as f32 * cs));
                *w = C32::new(y.re, -y.im);
            }
            fft.forward(&mut wk.work);
            for (a, v) in wk.acc.iter_mut().zip(wk.work.iter()) { *a += v.norm2(); }
        }
        self.b += 1;
        if self.b < NB { return None; }
        self.b = 0;
        let (mut peak, mut loc) = (-1.0f32, 0usize);
        for (s, &a) in wk.acc.iter().enumerate() {
            if a > peak { peak = a; loc = s; }
        }
        if peak > self.best.0 {
            let mut second = 0f32;
            for (s, &a) in wk.acc.iter().enumerate() {
                let dist = (s as i32 - loc as i32).rem_euclid(BN as i32);
                if dist.min(BN as i32 - dist) > 2 && a > second { second = a; }
            }
            self.best = (peak, d, loc);
            self.second = second.max(1e-12);
        }
        self.d += 1;
        if self.d <= self.d_end { return None; }
        Some(BdsAcq {
            prn: self.prn,
            ratio: self.best.0 / self.second,
            doppler: self.best.1 as f32 * DOP_STEP,
            code_phase: self.best.2 as f32 * CHIPS / BN as f32,
        })
    }
}

/// Coherent pilot prompts (lower sideband) over the capture, split where a code period
/// starts (the secondary code may flip the sign there): up to two segments.
fn prompts(cap: &[u8], mean: f32, prn: u8, fd: f64, code_phase: f32) -> [(f64, f64); 2] {
    let shift = libm::roundf(code_phase * 16.0) as i64;       // a period starts at this sample
    let w = -2.0 * core::f64::consts::PI * (FS * 3.0 / 16.0 + fd) / FS;
    let len = (cap.len() * 4) as i64;
    let mut z = [(0f64, 0f64); 2];
    let (sr, si) = (cos(w), sin(w));
    let mut n = 0i64;
    while n < len {
        let a = w * n as f64;
        let (mut pr, mut pi) = (cos(a), sin(a));
        let end = (n + 2048).min(len);
        while n < end {
            let k = ((n - shift).rem_euclid(PERIOD as i64) / 16) as usize;
            let c = if bds::chip(prn, false, k) == 0 { 1.0 } else { -1.0 };
            let x = (sample(cap, n as usize) - mean) as f64 * c;
            let seg = (n >= shift) as usize;
            z[seg].0 += x * pr;
            z[seg].1 += x * pi;
            let t = pr * sr - pi * si;
            pi = pr * si + pi * sr;
            pr = t;
            n += 1;
        }
    }
    z
}

/// Sharpen a coarse Doppler (+-50 Hz of a bin centre) to a few Hz: power over the capture
/// (segments either side of a period start added non-coherently), 4 Hz steps across +-64
/// Hz, then a parabola through the best three. The tracker's FLL pulls in +-25 Hz.
pub fn refine_doppler(cap: &[u8], mean: f32, r: &BdsAcq) -> f32 {
    let f0 = r.doppler as f64;
    let n = 33;
    let mut p = [0f64; 33];
    for (i, pi) in p.iter_mut().enumerate() {
        let f = f0 - 64.0 + 4.0 * i as f64;
        let z = prompts(cap, mean, r.prn, f, r.code_phase);
        *pi = z.iter().map(|(a, b)| a * a + b * b).sum();
    }
    let mut k = 0;
    for i in 1..n { if p[i] > p[k] { k = i; } }
    let mut f = f0 - 64.0 + 4.0 * k as f64;
    if k > 0 && k < n - 1 {
        let (a, b, c) = (p[k - 1], p[k], p[k + 1]);
        let den = a - 2.0 * b + c;
        if den < 0.0 { f += 4.0 * 0.5 * (a - c) / den; }
    }
    f as f32
}
