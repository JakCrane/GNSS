//! Acquisition: which satellites are in a raw sample capture, at what Doppler.
//!
//! Same method as Sims/acquire.py, made to fit an MCU:
//!   - the capture (2-bit samples at 16.368 MHz, IF = fs/4) is mixed to baseband with
//!     the exact fs/4 sequence 1, -j, -1, +j and boxcar-resampled to 2048 samples per
//!     1 ms code period, so every FFT is a power of two (2048);
//!   - each 1 ms block is FFT'd once (and once more pre-shifted by 500 Hz); a Doppler
//!     of k kHz is then just a rotation of that spectrum by k bins;
//!   - per PRN and Doppler bin: block spectrum x conj(code spectrum), inverse FFT,
//!     |.|^2 summed over the blocks (non-coherent), best code phase;
//!   - metric: peak / best other peak in the same Doppler row (+-1 chip excluded),
//!     as acquire.py; then the Doppler is sharpened from the carrier phase change
//!     between consecutive 1 ms prompts (squared: data-bit flips drop out).
//! Work is cut into one Doppler bin per `PrnSearch::step` (about NB inverse FFTs), so
//! the caller can yield between steps.

use libm::{atan2, cos, sin};

use crate::ca::ca_code;
use crate::consts::{CODE_LEN, FS, SAMPLES_PER_MS};
use crate::fft::{Fft, C32, N};

/// 1 ms blocks used (a capture is 32768 bytes = 131072 samples = 8.008 ms).
pub const NB: usize = 8;
pub const CAPTURE_BYTES: usize = 32768;
pub const DOPPLER_STEP: f32 = 500.0;
pub const N_DOP: i32 = 20;                    // bins -20..=20: +-10 kHz
/// acquire.py uses 2.5; sampling 2 points per chip (not 16) loses up to ~2 dB at the peak,
/// which shows as ~10-20% lower ratios on the same captures. Noise gives ~1.2-1.7.
pub const THRESHOLD: f32 = 2.3;
/// Correlator samples per chip (2048 / 1023).
const SPC: f32 = N as f32 / CODE_LEN as f32;

/// Scratch memory (~168 KB): block spectra (16-bit, with a scale each), code spectrum,
/// work row, accumulator.
pub struct AcqBuffers {
    /// [b] = block b at baseband; [NB + b] = the same pre-shifted by -500 Hz
    pub spec: [[crate::galacq::CI16; N]; 2 * NB],
    pub scale: [f32; 2 * NB],
    pub code: [C32; N],
    pub work: [C32; N],
    pub acc: [f32; N],
}

impl AcqBuffers {
    pub const fn new() -> Self {
        const Z: C32 = C32 { re: 0.0, im: 0.0 };
        const ZI: crate::galacq::CI16 = crate::galacq::CI16 { re: 0, im: 0 };
        Self { spec: [[ZI; N]; 2 * NB], scale: [0.0; 2 * NB], code: [Z; N], work: [Z; N], acc: [0.0; N] }
    }
}

/// Keep a spectrum as 16-bit values with one scale factor (plenty: the noise-like
/// spectrum is flat, so 15 bits below its peak is far below the noise).
fn quantise(row: &[C32; N], out: &mut [crate::galacq::CI16; N]) -> f32 {
    let mx = row.iter().fold(1e-9f32, |a, c| a.max(c.re.abs()).max(c.im.abs()));
    let sc = 32000.0 / mx;
    for (o, c) in out.iter_mut().zip(row.iter()) {
        *o = crate::galacq::CI16 { re: (c.re * sc) as i16, im: (c.im * sc) as i16 };
    }
    1.0 / sc
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AcqResult {
    pub prn: u8,
    pub ratio: f32,
    pub doppler: f32,        // Hz, bin centre
    pub code_phase: f32,     // chips (delay of the signal's code start), 0..1023
}

#[inline(always)]
fn sample(cap: &[u8], n: usize) -> f32 {
    // 4 samples per byte, oldest in the top bits; each {mag, sign}
    let p = (cap[n >> 2] >> (6 - 2 * (n & 3))) & 3;
    let v = if p & 2 != 0 { 3.0 } else { 1.0 };
    if p & 1 != 0 { v } else { -v }
}

/// Mean of all capture samples (removed before mixing, as acquire.py does).
pub fn capture_mean(cap: &[u8]) -> f32 {
    let n = cap.len() * 4;
    let mut s = 0f64;
    for i in 0..n { s += sample(cap, i) as f64; }
    (s / n as f64) as f32
}

/// Fill `buf.spec` from a capture. Run once per capture.
pub fn prepare(buf: &mut AcqBuffers, fft: &Fft, cap: &[u8], mean: f32) {
    for b in 0..NB { prepare_block(buf, fft, cap, mean, b); }
}

/// `prepare` for one 1 ms block (so a caller can yield between blocks).
pub fn prepare_block(buf: &mut AcqBuffers, fft: &Fft, cap: &[u8], mean: f32, b: usize) {
    let w = 2.0 * core::f64::consts::PI * DOPPLER_STEP as f64 / FS;   // -500 Hz shift, rad/sample
    let base = b * SAMPLES_PER_MS;
    for m in 0..N {
        let n0 = (m * SAMPLES_PER_MS) >> 11;
        let n1 = ((m + 1) * SAMPLES_PER_MS) >> 11;
        let (mut re, mut im) = (0f32, 0f32);
        for n in n0..n1 {
            let x = sample(cap, base + n) - mean;
            match n & 3 {                       // x * exp(-j pi n / 2)
                0 => re += x,
                1 => im -= x,
                2 => re -= x,
                _ => im += x,
            }
        }
        buf.work[m] = C32::new(re, im);
        let a = -w * (base + n0) as f64;
        buf.code[m] = C32::new(re, im).mul(C32::new(cos(a) as f32, sin(a) as f32));
    }
    // (code[] borrowed as a second work row; each PRN's search fills it properly)
    fft.forward(&mut buf.work);
    buf.scale[b] = quantise(&buf.work, &mut buf.spec[b]);
    fft.forward(&mut buf.code);
    buf.scale[NB + b] = quantise(&buf.code, &mut buf.spec[NB + b]);
}

/// One PRN's search, one Doppler bin per `step`.
pub struct PrnSearch {
    prn: u8,
    d: i32,                       // next Doppler bin, -N_DOP..=N_DOP
    b: usize,                     // next block of that bin (one block per `step`)
    best: (f32, i32, usize),      // (peak, bin, code sample)
    best_second: f32,             // best other peak in the best peak's row
}

impl PrnSearch {
    pub fn new(buf: &mut AcqBuffers, fft: &Fft, prn: u8) -> Self {
        let code = ca_code(prn);
        for m in 0..N {
            let chip = (((m as f32 + 0.5) / SPC) as usize).min(CODE_LEN - 1);
            buf.code[m] = C32::new(code[chip] as f32, 0.0);
        }
        fft.forward(&mut buf.code);
        Self { prn, d: -N_DOP, b: 0, best: (-1.0, 0, 0), best_second: 1.0 }
    }

    /// One 1 ms block of the current Doppler bin (short, so a caller that yields between
    /// steps stays responsive). Returns the result after the last block of the last bin.
    pub fn step(&mut self, buf: &mut AcqBuffers, fft: &Fft) -> Option<AcqResult> {
        let d = self.d;
        let (k, half) = if d % 2 == 0 { (d / 2, 0) } else { ((d - 1) / 2, NB) };
        // Y[m] = X[(m + k) mod N] * conj(C[m]): the spectrum rotated by k bins, done as two
        // straight runs (no per-sample modulo). The inverse FFT is a conjugated forward
        // one, so build conj(Y) directly and skip conjugating the output (|.|^2 only).
        let k = k.rem_euclid(N as i32) as usize;
        if self.b == 0 { buf.acc.iter_mut().for_each(|a| *a = 0.0); }
        {
            let b = self.b;
            let spec = &buf.spec[half + b];
            let sc = buf.scale[half + b];
            let (w0, w1) = buf.work.split_at_mut(N - k);
            let (c0, c1) = buf.code.split_at(N - k);
            for ((w, s), c) in w0.iter_mut().zip(spec[k..].iter()).zip(c0.iter()) {
                let y = C32::new(s.re as f32 * sc, s.im as f32 * sc).mul_conj(*c);
                *w = C32::new(y.re, -y.im);
            }
            for ((w, s), c) in w1.iter_mut().zip(spec[..k].iter()).zip(c1.iter()) {
                let y = C32::new(s.re as f32 * sc, s.im as f32 * sc).mul_conj(*c);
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
                let dist = (s as i32 - loc as i32).rem_euclid(N as i32);
                let dist = dist.min(N as i32 - dist);
                if dist > 2 && a > second { second = a; }
            }
            self.best = (peak, d, loc);
            self.best_second = second.max(1e-12);
        }
        self.d += 1;
        if self.d <= N_DOP {
            return None;
        }
        Some(AcqResult {
            prn: self.prn,
            ratio: self.best.0 / self.best_second,
            doppler: self.best.1 as f32 * DOPPLER_STEP,
            code_phase: self.best.2 as f32 / SPC,
        })
    }
}

/// Sharpen a coarse Doppler (acquire.py's refine_doppler): prompt per 1 ms block at full
/// rate with the found code phase, then the phase step between blocks of prompt^2
/// (unambiguous within +-250 Hz).
pub fn refine_doppler(cap: &[u8], mean: f32, prn: u8, fd: f32, code_phase: f32) -> f32 {
    let code = ca_code(prn);
    let shift = libm::roundf(code_phase * 16.0) as i64;
    let w = -2.0 * core::f64::consts::PI * fd as f64 / FS;        // rad/sample, Doppler part
    let mut z = [(0f64, 0f64); NB];
    for (b, zb) in z.iter_mut().enumerate() {
        let base = b * SAMPLES_PER_MS;
        let (mut re, mut im) = (0f64, 0f64);
        let mut n = 0;
        while n < SAMPLES_PER_MS {
            // exact phasor every 1024 samples, recurrence in between
            let a = w * (base + n) as f64;
            let (mut pr, mut pi) = (cos(a), sin(a));
            let (sr, si) = (cos(w), sin(w));
            let end = (n + 1024).min(SAMPLES_PER_MS);
            while n < end {
                let x = (sample(cap, base + n) - mean) as f64;
                let chip = ((n as i64 - shift).rem_euclid(SAMPLES_PER_MS as i64) / 16) as usize;
                let xc = x * code[chip] as f64;
                // x * exp(-j pi n/2) (fs/4) * exp(j a) (Doppler phasor)
                let (br, bi) = match n & 3 { 0 => (xc, 0.0), 1 => (0.0, -xc), 2 => (-xc, 0.0), _ => (0.0, xc) };
                re += br * pr - bi * pi;
                im += br * pi + bi * pr;
                let t = pr * sr - pi * si;
                pi = pr * si + pi * sr;
                pr = t;
                n += 1;
            }
        }
        *zb = (re, im);
    }
    // sum of z2[b+1] * conj(z2[b]), z2 = z^2
    let sq = |(r, i): (f64, f64)| (r * r - i * i, 2.0 * r * i);
    let (mut sr, mut si) = (0f64, 0f64);
    for b in 0..NB - 1 {
        let (ar, ai) = sq(z[b + 1]);
        let (br, bi) = sq(z[b]);
        sr += ar * br + ai * bi;
        si += ai * br - ar * bi;
    }
    let dphi = atan2(si, sr) / 2.0;
    fd + (dphi / (2.0 * core::f64::consts::PI * 1e-3)) as f32
}
