//! LNAV ephemeris (subframes 1-3), ionosphere + UTC parameters (subframe 4 page 18),
//! satellite position and clock. IS-GPS-200 20.3.3.3-20.3.3.5, Tables 20-I..20-IV;
//! the same field table as Sims/ephemeris.py.

use libm::{atan2, cos, fabs, sin, sqrt};

use crate::frame::Subframe;

pub const MU: f64 = 3.986005e14;              // m^3/s^2 (GPS value)
pub const MU_GAL: f64 = 3.986004418e14;       // m^3/s^2 (Galileo value)
pub const OMEGA_E: f64 = 7.2921151467e-5;     // rad/s (both systems)
const F_REL: f64 = -4.442807633e-10;          // s/m^0.5
const F_REL_GAL: f64 = -4.442807309e-10;
/// BeiDou: CGCS2000 earth rotation rate (mu is the Galileo value), and BDT = GPST - 14 s.
pub const OMEGA_E_BDS: f64 = 7.292115e-5;
pub const BDT_GPST: f64 = 14.0;
const PI: f64 = 3.1415926535898;              // the spec's pi (semicircles -> rad)
const HALF_WEEK: f64 = 302_400.0;

/// Raw unsigned value of bits `first..first+len` (1-based subframe bit numbers, MSB
/// first) from corrected data words; may span words (data bits are 1..24 of each word).
fn bits(w: &[u32; 10], pieces: &[(u16, u16)]) -> (u64, u32) {
    let (mut v, mut n) = (0u64, 0u32);
    for &(first, len) in pieces {
        for b in first..first + len {
            let (wi, pos) = (((b - 1) / 30) as usize, ((b - 1) % 30) as u32);
            v = (v << 1) | ((w[wi] >> (23 - pos)) & 1) as u64;
        }
        n += len as u32;
    }
    (v, n)
}
fn u(w: &[u32; 10], p: &[(u16, u16)]) -> f64 { bits(w, p).0 as f64 }
fn s(w: &[u32; 10], p: &[(u16, u16)]) -> f64 {
    let (v, n) = bits(w, p);
    (if v >> (n - 1) & 1 == 1 { v as i64 - (1i64 << n) } else { v as i64 }) as f64
}
fn p2(e: i32) -> f64 { libm::exp2(e as f64) }

/// GPS LNAV or Galileo I/NAV ephemeris: the same Keplerian model, slightly different
/// constants. For Galileo: iodc = IODnav, ura = SISA index, tgd = BGD(E1,E5b) (the E1
/// single-frequency correction for I/NAV clocks), toe/toc in GST seconds of week (= GPS
/// seconds of week to within the GGTO, a few ns).
#[derive(Clone, Copy, Debug, Default)]
pub struct Ephemeris {
    pub gal: bool,
    /// BeiDou-3 (B-CNAV1): times in BDT (= GPS time - 14 s), CGCS2000 constants, and the
    /// CNAV-style extra terms below; `sqrt_a` = sqrt(A0) at toe.
    pub bds: bool,
    pub a_dot: f64,          // BeiDou: semi-major axis rate, m/s
    pub dn_dot: f64,         // BeiDou: mean motion difference rate, rad/s^2
    pub wn: u16,             // week number mod 1024 (GPS)
    pub ura: u8,
    pub health: u8,
    pub iodc: u16,
    pub iode: u8,
    pub tgd: f64,
    pub toc: f64,
    pub af0: f64,
    pub af1: f64,
    pub af2: f64,
    pub crs: f64,
    pub dn: f64,
    pub m0: f64,
    pub cuc: f64,
    pub e: f64,
    pub cus: f64,
    pub sqrt_a: f64,
    pub toe: f64,
    pub cic: f64,
    pub omega0: f64,
    pub cis: f64,
    pub i0: f64,
    pub crc: f64,
    pub omega: f64,
    pub omegadot: f64,
    pub idot: f64,
    pub tow_sf1: f64,        // GPS time at which subframe 1 started
}

/// Klobuchar coefficients (s, s/semicircle^n).
#[derive(Clone, Copy, Debug, Default)]
pub struct Iono {
    pub alpha: [f64; 4],
    pub beta: [f64; 4],
}

/// Collects subframes 1, 2, 3 of one satellite until a matching set (same issue).
#[derive(Default, Clone)]
pub struct EphCollector {
    sf: [Option<Subframe>; 3],
}

impl EphCollector {
    /// Returns a new ephemeris when this subframe completes a matching 1-2-3 set.
    pub fn add(&mut self, sf: &Subframe) -> Option<Ephemeris> {
        if !(1..=3).contains(&sf.id) { return None; }
        self.sf[sf.id as usize - 1] = Some(*sf);
        let (s1, s2, s3) = (self.sf[0]?, self.sf[1]?, self.sf[2]?);
        let iodc = u(&s1.words, &[(83, 2), (211, 8)]) as u16;
        let iode2 = u(&s2.words, &[(61, 8)]) as u8;
        let iode3 = u(&s3.words, &[(271, 8)]) as u8;
        if iode2 != (iodc & 0xFF) as u8 || iode3 != iode2 { return None; }
        let sc = PI;
        let (w1, w2, w3) = (&s1.words, &s2.words, &s3.words);
        let eph = Ephemeris {
            gal: false,
            wn: u(w1, &[(61, 10)]) as u16,
            ura: u(w1, &[(73, 4)]) as u8,
            health: u(w1, &[(77, 6)]) as u8,
            iodc,
            iode: iode2,
            tgd: s(w1, &[(197, 8)]) * p2(-31),
            toc: u(w1, &[(219, 16)]) * 16.0,
            af2: s(w1, &[(241, 8)]) * p2(-55),
            af1: s(w1, &[(249, 16)]) * p2(-43),
            af0: s(w1, &[(271, 22)]) * p2(-31),
            crs: s(w2, &[(69, 16)]) * p2(-5),
            dn: s(w2, &[(91, 16)]) * p2(-43) * sc,
            m0: s(w2, &[(107, 8), (121, 24)]) * p2(-31) * sc,
            cuc: s(w2, &[(151, 16)]) * p2(-29),
            e: u(w2, &[(167, 8), (181, 24)]) * p2(-33),
            cus: s(w2, &[(211, 16)]) * p2(-29),
            sqrt_a: u(w2, &[(227, 8), (241, 24)]) * p2(-19),
            toe: u(w2, &[(271, 16)]) * 16.0,
            cic: s(w3, &[(61, 16)]) * p2(-29),
            omega0: s(w3, &[(77, 8), (91, 24)]) * p2(-31) * sc,
            cis: s(w3, &[(121, 16)]) * p2(-29),
            i0: s(w3, &[(137, 8), (151, 24)]) * p2(-31) * sc,
            crc: s(w3, &[(181, 16)]) * p2(-5),
            omega: s(w3, &[(197, 8), (211, 24)]) * p2(-31) * sc,
            omegadot: s(w3, &[(241, 24)]) * p2(-43) * sc,
            idot: s(w3, &[(279, 14)]) * p2(-43) * sc,
            tow_sf1: s1.t_start(), bds: false, a_dot: 0.0, dn_dot: 0.0,
        };
        eph.plausible().then_some(eph)
    }
}

/// Subframe 4 page 18 (SV ID 56): Klobuchar coefficients and the current GPS-UTC leap
/// second count. None for any other page.
pub fn decode_iono_utc(sf: &Subframe) -> Option<(Iono, i8)> {
    if sf.id != 4 { return None; }
    let w = &sf.words;
    if u(w, &[(63, 6)]) as u8 != 56 { return None; }
    let iono = Iono {
        alpha: [s(w, &[(69, 8)]) * p2(-30), s(w, &[(77, 8)]) * p2(-27),
                s(w, &[(91, 8)]) * p2(-24), s(w, &[(99, 8)]) * p2(-24)],
        beta: [s(w, &[(107, 8)]) * p2(11), s(w, &[(121, 8)]) * p2(14),
               s(w, &[(129, 8)]) * p2(16), s(w, &[(137, 8)]) * p2(16)],
    };
    let dt_ls = s(w, &[(241, 8)]) as i8;
    Some((iono, dt_ls))
}

fn wrap_week(mut dt: f64) -> f64 {
    if dt > HALF_WEEK { dt -= 2.0 * HALF_WEEK } else if dt < -HALF_WEEK { dt += 2.0 * HALF_WEEK }
    dt
}

impl Ephemeris {
    /// Same checks as ephemeris.py's sanity(): a GPS orbit, not decoding garbage.
    pub fn plausible(&self) -> bool {
        let r = self.sqrt_a * self.sqrt_a;
        if self.bds {
            // BeiDou-3 MEO (a ~ 27906 km) or IGSO (~42164 km), i ~ 55 deg
            ((27.0e6..28.8e6).contains(&r) || (41.5e6..42.8e6).contains(&r)) && (0.0..0.03).contains(&self.e)
                && (50f64.to_radians()..60f64.to_radians()).contains(&self.i0) && fabs(self.af0) < 1e-2
        } else if self.gal {
            // Galileo: a ~ 29600 km, i ~ 56 deg (E14/E18, in eccentric orbits, excluded)
            (29.0e6..30.2e6).contains(&r) && (0.0..0.03).contains(&self.e)
                && (50f64.to_radians()..60f64.to_radians()).contains(&self.i0)
                && fabs(self.af0) < 1e-2 && self.toe % 60.0 == 0.0
        } else {
            (26.0e6..27.2e6).contains(&r) && (0.0..0.03).contains(&self.e)
                && (50f64.to_radians()..60f64.to_radians()).contains(&self.i0)
                && fabs(self.af0) < 1e-3 && self.toe % 16.0 == 0.0
        }
    }

    /// Clock offset (s) at GPS time t, with the relativistic term (no TGD).
    pub fn clock(&self, t: f64, ek: f64) -> f64 {
        let dt = wrap_week(t - if self.bds { BDT_GPST } else { 0.0 } - self.toc);
        let f = if self.gal || self.bds { F_REL_GAL } else { F_REL };
        self.af0 + self.af1 * dt + self.af2 * dt * dt + f * self.e * self.sqrt_a * sin(ek)
    }

    /// ECEF position (m) at GPS time t, and the eccentric anomaly. Table 20-IV.
    pub fn position(&self, t: f64) -> ([f64; 3], f64) {
        let a0 = self.sqrt_a * self.sqrt_a;
        let mu = if self.gal || self.bds { MU_GAL } else { MU };
        let tk = wrap_week(t - if self.bds { BDT_GPST } else { 0.0 } - self.toe);
        let a = a0 + self.a_dot * tk;
        let n = sqrt(mu / (a0 * a0 * a0)) + self.dn + 0.5 * self.dn_dot * tk;
        let we = if self.bds { OMEGA_E_BDS } else { OMEGA_E };
        let mk = self.m0 + n * tk;
        let mut ek = mk;
        for _ in 0..30 {
            let next = mk + self.e * sin(ek);
            let done = fabs(next - ek) < 1e-13;
            ek = next;
            if done { break; }
        }
        let e = self.e;
        let vk = atan2(sqrt(1.0 - e * e) * sin(ek), cos(ek) - e);
        let phi = vk + self.omega;
        let (s2, c2) = (sin(2.0 * phi), cos(2.0 * phi));
        let uk = phi + self.cus * s2 + self.cuc * c2;
        let rk = a * (1.0 - e * cos(ek)) + self.crs * s2 + self.crc * c2;
        let ik = self.i0 + self.idot * tk + self.cis * s2 + self.cic * c2;
        let (xp, yp) = (rk * cos(uk), rk * sin(uk));
        let om = self.omega0 + (self.omegadot - we) * tk - we * self.toe;
        ([xp * cos(om) - yp * cos(ik) * sin(om),
          xp * sin(om) + yp * cos(ik) * cos(om),
          yp * sin(ik)], ek)
    }

    /// Satellite state for a transmit time read off its own clock (position.py's
    /// sat_state): GPS transmit time, position then, and clock drift (s/s).
    pub fn state(&self, t_raw: f64) -> (f64, [f64; 3]) {
        let mut t = t_raw;
        for _ in 0..2 {
            let (_, ek) = self.position(t);
            t = t_raw - (self.clock(t, ek) - self.tgd);
        }
        (t, self.position(t).0)
    }

    /// ECEF velocity (m/s) at GPS time t, by central difference.
    pub fn velocity(&self, t: f64) -> [f64; 3] {
        let (a, _) = self.position(t - 0.5);
        let (b, _) = self.position(t + 0.5);
        [b[0] - a[0], b[1] - a[1], b[2] - a[2]]
    }

    /// Seconds since toe (for staleness checks; ephemerides are good for ~2-4 h).
    pub fn age(&self, t: f64) -> f64 { wrap_week(t - if self.bds { BDT_GPST } else { 0.0 } - self.toe) }
}
