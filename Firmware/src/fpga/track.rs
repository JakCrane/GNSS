use libm::{atan, sqrt};
use core::f64::consts::{PI, SQRT_2};
use super::config::{Correlators, CHIP_RATE, F_IF, F_L1};

const T_GPS: f64 = 1e-3;         // one dump (GPS: 1 ms code period)
const T_GAL: f64 = 4e-3;         // one dump (Galileo E1: 4 ms code period)
const T_BDS: f64 = 10e-3;        // one dump (BeiDou B1C: 10 ms code period)
// BeiDou B1C: 1 s FLL = 100 dumps (atan pull-in +-25 Hz: acquisition refines to a few Hz),
// PLL 10 Hz, DLL over 2 dumps = 20 ms.
const FLL_DUMPS_BDS: u32 = 100;
const PLL_BW_BDS: f64 = 10.0;
const DLL_N_BDS: u32 = 2;

const DLL_BN: f64 = 1.0;         // Hz
const DLL_N: u32 = 10;           // dumps summed per DLL update (10 ms)

const FLL_BW: f64 = 10.0;        // Hz, pull-in
const FLL_MS: u32 = 1000;        // FLL only for the first second
const PLL_BW: f64 = 40.0;        // Hz
const FLL_ASSIST_BW: f64 = 2.0;  // Hz, keeps helping once the PLL is on
// Galileo (4 ms dumps): same 1 s FLL stage = 250 dumps, a narrower PLL (bandwidth x T
// stays small), DLL over 5 dumps = 20 ms. The FLL's atan pull-in is +-1/(4T) = +-62.5 Hz,
// which the acquisition's refined Doppler (a few Hz) is well inside.
const FLL_DUMPS_GAL: u32 = 250;
const PLL_BW_GAL: f64 = 15.0;
const DLL_N_GAL: u32 = 5;
/// Code offset (chips) per unit of (E-L)/(E+L). GPS (E/L +-1/2 chip on a 1-chip triangle):
/// 0.5. Galileo BOC(1,1) with E/L +-1/8 chip: the peak falls 3x faster (1 - 3|tau|), so
/// E-L = 6 tau over E+L = 1.25: 1/4.8.
const DLL_K_GPS: f64 = 0.5;
const DLL_K_GAL: f64 = 1.0 / 4.8;

pub struct Tracker {
    pub doppler: f64,            // tracked carrier Doppler, Hz (loop integrator)
    pub carr_out: f64,           // Doppler actually written to the NCO, Hz
    pub code_corr: f64,          // DLL correction to code rate, chips/s
    pub disc: f64,               // last (E-L)/(E+L), for printing
    pub lock: f64,               // smoothed cos(2*phase error): ~1 when phase-locked
    pub carrier_loop: bool,      // false = DLL only, carrier NCO fixed
    pub csign: f64,              // +1 from the mixer maths; flip if the FLL runs away
    pub gal: bool,               // Galileo E1 (4 ms dumps, BOC); else GPS L1 C/A
    pub bds: bool,               // BeiDou B1C (10 ms dumps, BOC)
    e_sum: f64,
    l_sum: f64,
    n: u32,
    prev: Option<(f64, f64)>,    // last prompt (I, Q), for the FLL
    last_dump: Option<u8>,
    ms: u32,
}

impl Tracker {
    pub fn new(doppler: f64, carrier_loop: bool) -> Self {
        Self {
            doppler, carr_out: doppler, code_corr: 0.0, disc: 0.0, lock: 0.0,
            carrier_loop, csign: 1.0, gal: false, bds: false,
            e_sum: 0.0, l_sum: 0.0, n: 0, prev: None, last_dump: None, ms: 0,
        }
    }

    /// A Galileo E1 tracker (carrier loop on, on the pilot).
    pub fn new_gal(doppler: f64) -> Self {
        Self { gal: true, ..Self::new(doppler, true) }
    }

    /// A BeiDou B1C tracker (carrier loop on, on the pilot; same BOC E/L spacing as Galileo).
    pub fn new_bds(doppler: f64) -> Self {
        Self { gal: true, bds: true, ..Self::new(doppler, true) }
    }

    fn t(&self) -> f64 { if self.bds { T_BDS } else if self.gal { T_GAL } else { T_GPS } }
    fn fll_dumps(&self) -> u32 { if self.bds { FLL_DUMPS_BDS } else if self.gal { FLL_DUMPS_GAL } else { FLL_MS } }

    pub fn update(&mut self, c: &Correlators) {
        self.dll_update(c);
        if self.carrier_loop {
            self.carrier_update(c.ip as f64, c.qp as f64, c.dumps);
        }
    }

    fn dll_update(&mut self, c: &Correlators) {
        let mag = |i: i32, q: i32| { let (i, q) = (i as f64, q as f64); sqrt(i * i + q * q) };
        self.e_sum += mag(c.ie, c.qe);
        self.l_sum += mag(c.il, c.ql);
        self.n += 1;

        if self.n == if self.bds { DLL_N_BDS } else if self.gal { DLL_N_GAL } else { DLL_N } {
            // + : signal arrives earlier than P -> speed the code up
            self.disc = (self.e_sum - self.l_sum) / (self.e_sum + self.l_sum);
            let tau = if self.gal { DLL_K_GAL } else { DLL_K_GPS } * self.disc;   // chips
            // BeiDou: no DLL while the FLL pulls in. A 10 ms dump keeps little energy until
            // the carrier is within ~25 Hz, so E-L is mostly noise then and could walk the
            // code off BOC's narrow peak; the Doppler-aided code rate alone holds it for 1 s.
            let pulling_in = self.bds && self.carrier_loop && self.ms < self.fll_dumps();
            self.code_corr = if pulling_in { 0.0 } else { 4.0 * DLL_BN * tau };   // chips/s
            self.e_sum = 0.0;
            self.l_sum = 0.0;
            self.n = 0;
        }
    }

    /// Mixer gives prompt ~ exp(j(theta_nco - theta_sig)): if the prompt rotates
    /// forwards the NCO is too fast, so corrections are subtracted (times csign).
    fn carrier_update(&mut self, i: f64, q: f64, dumps: u8) {
        // A missed dump breaks the "consecutive prompts" pair the FLL needs.
        if self.last_dump.map_or(true, |d| dumps != d.wrapping_add(1)) {
            self.prev = None;
        }
        self.last_dump = Some(dumps);

        // FLL: rotation between consecutive prompts, Hz. atan (not atan2) so a
        // data-bit flip between them doesn't matter. Pull-in range +-250 Hz.
        let t = self.t();
        let mut f_err = 0.0;
        if let Some((pi, pq)) = self.prev {
            let cross = pi * q - i * pq;
            let dot = pi * i + pq * q;
            if dot != 0.0 {
                f_err = atan(cross / dot) / (2.0 * PI * t);
            }
        }
        self.prev = Some((i, q));

        let s = self.csign;
        if self.ms < self.fll_dumps() {
            self.doppler -= s * 4.0 * FLL_BW * t * f_err;
            self.carr_out = self.doppler;
        } else {
            // Costas PLL: phase error in cycles, insensitive to the data bit sign (and, on
            // the Galileo pilot, to its secondary code)
            let e = if i != 0.0 { atan(q / i) / (2.0 * PI) } else { 0.0 };
            let w0 = if self.bds { PLL_BW_BDS } else if self.gal { PLL_BW_GAL } else { PLL_BW } / 0.53;
            self.doppler -= s * (w0 * w0 * t * e + 4.0 * FLL_ASSIST_BW * t * f_err);
            self.carr_out = self.doppler - s * SQRT_2 * w0 * e;
        }

        let p = i * i + q * q;
        if p > 0.0 {
            self.lock += 0.01 * ((i * i - q * q) / p - self.lock);   // ~100 ms smoothing
        }
        self.ms += 1;
    }

    /// True once the FLL stage is over and the Costas PLL runs (bits are valid from here).
    pub fn in_pll(&self) -> bool { self.carrier_loop && self.ms >= self.fll_dumps() }

    /// Dumps the carrier loop has seen since it (re)started.
    pub fn dumps_seen(&self) -> u32 { self.ms }

    /// Move the carrier loop to `doppler` and pull in again from the FLL stage. Used to
    /// get out of a false lock: a PLL 500 Hz off sees the phase turn 180 deg per dump,
    /// which a Costas loop takes for data bits (the FLL's atan aliases at +-250 Hz).
    pub fn restart_carrier(&mut self, doppler: f64) {
        self.doppler = doppler;
        self.carr_out = doppler;
        self.prev = None;
        self.lock = 0.0;
        self.ms = 0;
    }

    /// Code rate is carrier-aided: follows the tracked Doppler plus the DLL's nudge.
    pub fn code_hz(&self) -> f64 { CHIP_RATE * (1.0 + self.doppler / F_L1) + self.code_corr }
    pub fn carr_hz(&self) -> f64 { F_IF + self.carr_out }
}