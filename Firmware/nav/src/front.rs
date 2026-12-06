//! Per-channel front end, fed every 1 ms dump while the board's carrier loop is on:
//!   - a 1 ms grid index k from the FPGA's 8-bit dump counter (gaps kept), the time
//!     base for bits, subframes and the measurement latch;
//!   - bit sync: data can only change sign on a 20 ms bit edge, so sign changes of I_P
//!     between consecutive dumps pile up at one offset mod 20 (pll.py's bit_sync);
//!   - 20 ms bits: I_P summed over each bit (pll.py's extract_bits);
//!   - false lock: a PLL that settled 500 Hz off turns the phase 180 deg every dump, so
//!     I_P flips sign nearly every dump - no real data does that (at most 1 in 20);
//!   - C/N0 from 1 s of locked prompts: mean|I|^2 / (2 var(Q) T) (pll.py's estimate).
//!     Pure noise reads ~25 dB-Hz on this scale (mean|I|^2 = 2/pi var), not -inf.

use libm::log10;

const MS_PER_BIT: u64 = crate::consts::MS_PER_BIT;
const SYNC_MIN_FLIPS: u32 = 40;          // ~2-3 s of data
const SYNC_GIVE_UP: u32 = 600;           // no clear edge by then: start the histogram over
const FL_WINDOW: u16 = 200;              // dump pairs per false-lock check
const CN0_WINDOW: u32 = 1000;            // dumps per C/N0 estimate

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bit {
    pub k: u64,          // grid index of the bit's first ms
    pub soft: i32,       // sum of I_P over the bit (sign = bit, size = confidence)
}

#[derive(Default, Clone, Copy, Debug)]
pub struct FrontOut {
    pub bit: Option<Bit>,
    pub false_lock: bool,
}

pub struct Front {
    k: u64,
    last_dumps: Option<u8>,
    prev: Option<(u64, bool)>,     // (k, I_P >= 0) of the previous dump
    hist: [u16; MS_PER_BIT as usize],
    flips: u32,
    edge: Option<u64>,             // bit edge offset, k mod 20
    acc: i64,
    acc_k: Option<u64>,
    acc_n: u32,
    fl_pairs: u16,
    fl_flips: u16,
    cn_n: u32,
    cn_abs_i: f64,
    cn_q: f64,
    cn_q2: f64,
    pub cn0: f32,                  // dB-Hz, NaN until the first second is in
    t_dump: f64,                   // s per dump (1 ms GPS, 4 ms Galileo)
    cn0_window: u32,               // dumps per C/N0 estimate (1 s)
}

impl Front {
    pub fn new() -> Self {
        Self {
            k: 0, last_dumps: None, prev: None, hist: [0; MS_PER_BIT as usize], flips: 0,
            edge: None, acc: 0, acc_k: None, acc_n: 0, fl_pairs: 0, fl_flips: 0,
            cn_n: 0, cn_abs_i: 0.0, cn_q: 0.0, cn_q2: 0.0, cn0: f32::NAN,
            t_dump: 1e-3, cn0_window: CN0_WINDOW,
        }
    }

    /// For a Galileo channel: 4 ms dumps. (Only the time base and C/N0 are used: its
    /// symbols are the dumps themselves, and the pilot's secondary code flips I_P's sign
    /// half the time, so bit sync and the false-lock check mean nothing there.)
    pub fn new_gal() -> Self {
        Self { t_dump: 4e-3, cn0_window: 250, ..Self::new() }
    }

    /// BeiDou B1C: 10 ms dumps, C/N0 over 1 s.
    pub fn new_bds() -> Self {
        Self { t_dump: 10e-3, cn0_window: 100, ..Self::new() }
    }

    /// Grid index of the latest dump.
    pub fn k(&self) -> u64 { self.k }
    pub fn bit_synced(&self) -> bool { self.edge.is_some() }

    /// Forget bit sync (after the carrier loop was moved), keep the time base.
    pub fn reset_sync(&mut self) {
        self.prev = None;
        self.hist = [0; MS_PER_BIT as usize];
        self.flips = 0;
        self.edge = None;
        self.acc_k = None;
        self.fl_pairs = 0;
        self.fl_flips = 0;
    }

    /// One dump: the FPGA's dump count and the prompt correlator.
    pub fn push(&mut self, dumps: u8, ip: i32, qp: i32) -> FrontOut {
        let mut out = FrontOut::default();
        if let Some(d) = self.last_dumps {
            let step = dumps.wrapping_sub(d);
            self.k += if step == 0 { 256 } else { step as u64 };
        }
        self.last_dumps = Some(dumps);
        let k = self.k;
        let pos = ip >= 0;

        // sign changes between consecutive dumps: bit sync + false-lock check
        if let Some((pk, ppos)) = self.prev {
            if pk + 1 == k {
                let flip = pos != ppos;
                if self.edge.is_none() && flip {
                    self.hist[(k % MS_PER_BIT) as usize] += 1;
                    self.flips += 1;
                }
                self.fl_pairs += 1;
                self.fl_flips += flip as u16;
                if self.fl_pairs == FL_WINDOW {
                    out.false_lock = self.fl_flips > FL_WINDOW / 2;
                    self.fl_pairs = 0;
                    self.fl_flips = 0;
                }
            }
        }
        self.prev = Some((k, pos));
        if self.edge.is_none() && self.flips >= SYNC_MIN_FLIPS {
            let (best, &n) = self.hist.iter().enumerate().max_by_key(|x| *x.1).unwrap();
            if n as u32 * 10 >= self.flips * 7 {
                self.edge = Some(best as u64);
            } else if self.flips > SYNC_GIVE_UP {
                self.hist = [0; MS_PER_BIT as usize];
                self.flips = 0;
            }
        }

        // 20 ms bits
        if let Some(e) = self.edge {
            let start = k - ((k + MS_PER_BIT - e) % MS_PER_BIT);
            if self.acc_k != Some(start) {
                if let Some(s) = self.acc_k {
                    if self.acc_n >= MS_PER_BIT as u32 / 2 {
                        let soft = self.acc.clamp(i32::MIN as i64, i32::MAX as i64) as i32;
                        out.bit = Some(Bit { k: s, soft });
                    }
                }
                self.acc_k = Some(start);
                self.acc = 0;
                self.acc_n = 0;
            }
            self.acc += ip as i64;
            self.acc_n += 1;
        }

        // C/N0
        let (i, q) = (ip as f64, qp as f64);
        self.cn_abs_i += libm::fabs(i);
        self.cn_q += q;
        self.cn_q2 += q * q;
        self.cn_n += 1;
        if self.cn_n == self.cn0_window {
            let n = self.cn_n as f64;
            let mi = self.cn_abs_i / n;
            let mq = self.cn_q / n;
            let var_q = (self.cn_q2 / n - mq * mq).max(1e-9);
            self.cn0 = (10.0 * log10((mi * mi / (2.0 * var_q * self.t_dump)).max(1e-9))) as f32;
            self.cn_n = 0;
            self.cn_abs_i = 0.0;
            self.cn_q = 0.0;
            self.cn_q2 = 0.0;
        }
        out
    }

    /// Grid index of the code period a measurement-latch tick fell in. The latched dump
    /// count is the one before that period's own dump (position.py's tick_grid_index).
    pub fn tick_k(&self, latched_dumps: u8) -> Option<u64> {
        let d = self.last_dumps?;
        let delta = (latched_dumps.wrapping_add(1).wrapping_sub(d) as i8) as i64;
        let k = self.k as i64 + delta;
        (k >= 0).then_some(k as u64)
    }
}

impl Default for Front {
    fn default() -> Self { Self::new() }
}
