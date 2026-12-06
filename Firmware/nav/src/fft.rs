//! In-place radix-2 complex FFT, f32, fixed size N = 2048 (acquisition's 1 ms block).

use libm::{cos, sin};

pub const N: usize = 2048;

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct C32 {
    pub re: f32,
    pub im: f32,
}

impl C32 {
    #[inline(always)]
    pub fn new(re: f32, im: f32) -> Self { Self { re, im } }
    #[inline(always)]
    pub fn mul(self, o: C32) -> C32 {
        C32::new(self.re * o.re - self.im * o.im, self.re * o.im + self.im * o.re)
    }
    #[inline(always)]
    pub fn mul_conj(self, o: C32) -> C32 {   // self * conj(o)
        C32::new(self.re * o.re + self.im * o.im, self.im * o.re - self.re * o.im)
    }
    #[inline(always)]
    pub fn norm2(self) -> f32 { self.re * self.re + self.im * self.im }
}

/// Radix-2 FFT of size `N` (= 2^`LOG`), twiddle table of `H` = N/2 entries
/// (tw[k] = exp(-2 pi i k / N)).
pub struct FftG<const N: usize, const H: usize, const LOG: u32> {
    tw: [C32; H],
}

/// 2048 points: GPS acquisition (one 1 ms block).
pub type Fft = FftG<2048, 1024, 11>;
/// 8192 points: Galileo acquisition (one 4 ms block).
pub type Fft8k = FftG<8192, 4096, 13>;

impl<const N: usize, const H: usize, const LOG: u32> FftG<N, H, LOG> {
    pub fn new() -> Self {
        let mut f = Self::empty();
        f.init();
        f
    }

    /// All-zero table, for a `static`; call `init` before use.
    pub const fn empty() -> Self { Self { tw: [C32 { re: 0.0, im: 0.0 }; H] } }

    pub fn init(&mut self) {
        assert!(H * 2 == N && (1usize << LOG) == N);
        for (k, t) in self.tw.iter_mut().enumerate() {
            let a = -2.0 * core::f64::consts::PI * k as f64 / N as f64;
            *t = C32::new(cos(a) as f32, sin(a) as f32);
        }
    }

    /// Forward DFT: X[m] = sum_n x[n] exp(-2 pi i m n / N).
    pub fn forward(&self, x: &mut [C32; N]) {
        for i in 0..N {
            let j = ((i as u32).reverse_bits() >> (32 - LOG)) as usize;
            if j > i { x.swap(i, j); }
        }
        // first stage: twiddle 1
        for p in x.chunks_exact_mut(2) {
            let (a, b) = (p[0], p[1]);
            p[0] = C32::new(a.re + b.re, a.im + b.im);
            p[1] = C32::new(a.re - b.re, a.im - b.im);
        }
        // second stage: twiddles 1, -j
        for p in x.chunks_exact_mut(4) {
            let (a0, a1, b0, b1) = (p[0], p[1], p[2], p[3]);
            let b1 = C32::new(b1.im, -b1.re);
            p[0] = C32::new(a0.re + b0.re, a0.im + b0.im);
            p[2] = C32::new(a0.re - b0.re, a0.im - b0.im);
            p[1] = C32::new(a1.re + b1.re, a1.im + b1.im);
            p[3] = C32::new(a1.re - b1.re, a1.im - b1.im);
        }
        // the rest, iterators only (no index bounds checks in the inner loop)
        let mut len = 8;
        while len <= N {
            let half = len / 2;
            let step = N / len;
            for chunk in x.chunks_exact_mut(len) {
                let (lo, hi) = chunk.split_at_mut(half);
                for ((a, b), w) in lo.iter_mut().zip(hi.iter_mut()).zip(self.tw.iter().step_by(step)) {
                    let t = b.mul(*w);
                    let u = *a;
                    *a = C32::new(u.re + t.re, u.im + t.im);
                    *b = C32::new(u.re - t.re, u.im - t.im);
                }
            }
            len <<= 1;
        }
    }

    /// Inverse DFT without the 1/N (only peak positions and ratios matter here).
    pub fn inverse(&self, x: &mut [C32; N]) {
        for v in x.iter_mut() { v.im = -v.im; }
        self.forward(x);
        for v in x.iter_mut() { v.im = -v.im; }
    }
}

impl<const N: usize, const H: usize, const LOG: u32> Default for FftG<N, H, LOG> {
    fn default() -> Self { Self::new() }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn matches_naive_dft() {
        let f = Fft::new();
        let mut x = [C32::default(); N];
        for (n, v) in x.iter_mut().enumerate() {
            *v = C32::new(((n * 7919) % 13) as f32 - 6.0, ((n * 104729) % 11) as f32 - 5.0);
        }
        let orig = x;
        f.forward(&mut x);
        for &m in &[0usize, 1, 17, 1023, 2047] {
            let (mut re, mut im) = (0f64, 0f64);
            for (n, v) in orig.iter().enumerate() {
                let a = -2.0 * core::f64::consts::PI * (m * n % N) as f64 / N as f64;
                re += v.re as f64 * a.cos() - v.im as f64 * a.sin();
                im += v.re as f64 * a.sin() + v.im as f64 * a.cos();
            }
            assert!((x[m].re as f64 - re).abs() < 0.05 && (x[m].im as f64 - im).abs() < 0.05, "bin {m}");
        }
        f.inverse(&mut x);
        for n in 0..N {
            assert!((x[n].re / N as f32 - orig[n].re).abs() < 1e-3);
        }
    }
}
