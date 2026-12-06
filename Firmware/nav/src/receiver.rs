//! The navigation side of the receiver, fed by the tracking loop:
//!   start_channel / stop_channel   a channel began (or stopped) tracking a PRN
//!   on_bit                         a 20 ms data bit from a channel's Front
//!   on_meas                        a measurement-latch tick: per channel the grid
//!                                  index of the code period plus chip/phase
//! It keeps subframe sync per channel, ephemerides per PRN, the ionosphere/UTC page,
//! and turns ticks into fixes (position.py's pipeline) and NMEA.

use crate::consts::{CHIP_RATE, NCH};
use crate::eph::{decode_iono_utc, EphCollector, Ephemeris, Iono};
use crate::frame::FrameSync;
use crate::nmea::{self, InView, Line};
use crate::solve::{el_az, solve, speed_course, Fix, Obs, SolveOpts, V3};
use crate::time::{full_week, gps_to_utc, Utc, DEFAULT_LEAP};

/// The latch reads the early replica; prompt runs 8 clocks = half a chip behind it.
pub const PROMPT_LAG_CHIPS: f64 = 0.5;
/// Ticks are ignored for this long after a channel starts (loops settling), ms.
pub const SETTLE_MS: u64 = 1000;

/// One channel's part of a latch tick.
#[derive(Clone, Copy, Debug)]
pub struct MeasCh {
    pub gen: u32,            // channel generation it was taken in (see start_channel)
    pub k: u64,              // grid index of the code period the tick fell in
    pub chip: u16,           // 0..1022 of the early replica
    pub phase: u16,          // fraction of that chip x 65536
    pub doppler: f64,        // carrier Doppler from the PLL, Hz (NaN if not known)
    pub cn0: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct MeasEpoch {
    pub ch: [Option<MeasCh>; NCH],
}

struct ChanNav {
    prn: u8,
    gen: u32,
    active: bool,
    frame: FrameSync,
    k_first: Option<u64>,
    cn0: f32,
}

impl ChanNav {
    fn new() -> Self {
        Self { prn: 0, gen: 0, active: false, frame: FrameSync::new(), k_first: None, cn0: f32::NAN }
    }
}

pub struct Receiver {
    ch: [ChanNav; NCH],
    coll: [EphCollector; 33],
    eph: [Option<Ephemeris>; 33],
    iono: Option<Iono>,
    leap: i32,
    week: Option<u32>,
    pub use_iono: bool,
    pub use_tropo: bool,
    /// +1 if the IF Doppler the PLL reports has the true Doppler's sign, -1 if the RF
    /// front end inverts the spectrum (see tests/replay.rs, which measured it).
    pub doppler_sign: f64,
    last_fix: Option<Fix>,
    last_utc: Option<Utc>,
    x0: Option<V3>,
    pub subframes: u32,
}

impl Default for Receiver {
    fn default() -> Self { Self::new() }
}

impl Receiver {
    pub fn new() -> Self {
        Self {
            ch: core::array::from_fn(|_| ChanNav::new()),
            coll: core::array::from_fn(|_| EphCollector::default()),
            eph: [None; 33],
            iono: None,
            leap: DEFAULT_LEAP,
            week: None,
            use_iono: true,
            use_tropo: true,
            doppler_sign: 1.0,
            last_fix: None,
            last_utc: None,
            x0: None,
            subframes: 0,
        }
    }

    pub fn start_channel(&mut self, ch: usize, prn: u8, gen: u32) {
        self.ch[ch] = ChanNav { prn, gen, active: true, ..ChanNav::new() };
    }

    pub fn stop_channel(&mut self, ch: usize) {
        self.ch[ch].active = false;
    }

    pub fn ephemeris(&self, prn: u8) -> Option<&Ephemeris> { self.eph.get(prn as usize)?.as_ref() }
    pub fn iono(&self) -> Option<&Iono> { self.iono.as_ref() }
    pub fn leap_seconds(&self) -> i32 { self.leap }
    pub fn last_fix(&self) -> Option<&Fix> { self.last_fix.as_ref() }
    pub fn last_utc(&self) -> Option<&Utc> { self.last_utc.as_ref() }

    /// A 20 ms data bit from channel `ch` (generation `gen`) starting at grid index k.
    pub fn on_bit(&mut self, ch: usize, gen: u32, k: u64, soft: i32) {
        let c = &mut self.ch[ch];
        if !c.active || c.gen != gen { return; }
        c.k_first.get_or_insert(k);
        let prn = c.prn;
        for sf in c.frame.push(k, soft).into_iter().flatten() {
            self.subframes += 1;
            if let Some(e) = self.coll[prn as usize].add(&sf) {
                self.week.get_or_insert(full_week(e.wn));
                self.eph[prn as usize] = Some(e);
            }
            if let Some((io, ls)) = decode_iono_utc(&sf) {
                self.iono = Some(io);
                if (10..=40).contains(&ls) { self.leap = ls as i32; }
            }
        }
    }

    /// Channels currently tracking (active), with ephemeris, with a time anchor.
    pub fn counts(&self) -> (usize, usize, usize) {
        let mut n = (0, 0, 0);
        for c in self.ch.iter().filter(|c| c.active) {
            n.0 += 1;
            if self.eph[c.prn as usize].is_some() { n.1 += 1; }
            if c.frame.anchor().is_some() { n.2 += 1; }
        }
        n
    }

    pub fn set_cn0(&mut self, ch: usize, cn0: f32) { self.ch[ch].cn0 = cn0; }

    /// Transmit time on the satellite clock for one channel's latch reading.
    pub fn t_raw(&self, ch: usize, m: &MeasCh) -> Option<f64> {
        let c = &self.ch[ch];
        if !c.active || c.gen != m.gen { return None; }
        if m.k < c.k_first? + SETTLE_MS { return None; }
        let (k_sf, tow) = c.frame.anchor()?;
        let t_sf = tow as f64 * 6.0 - 6.0;
        let pos_chips = m.chip as f64 + m.phase as f64 / 65536.0 - PROMPT_LAG_CHIPS;
        Some(t_sf + (m.k as f64 - k_sf as f64) * 1e-3 + pos_chips / CHIP_RATE)
    }

    /// A latch tick: solve if >= 4 usable channels. Updates the last fix / UTC.
    pub fn on_meas(&mut self, m: &MeasEpoch) -> Option<Fix> {
        let mut obs: [Option<Obs>; NCH] = [None; NCH];
        let mut n = 0;
        let mut tmin = f64::MAX;
        let mut tmax = f64::MIN;
        for (i, mc) in m.ch.iter().enumerate() {
            let Some(mc) = mc else { continue };
            if self.ch[i].active && self.ch[i].gen == mc.gen { self.ch[i].cn0 = mc.cn0; }
            let Some(t) = self.t_raw(i, mc) else { continue };
            let prn = self.ch[i].prn;
            let Some(eph) = self.eph[prn as usize].as_ref() else { continue };
            if eph.health != 0 || libm::fabs(eph.age(t)) > 4.0 * 3600.0 { continue; }
            tmin = tmin.min(t);
            tmax = tmax.max(t);
            obs[n] = Some(Obs { prn, eph, t_raw: t, doppler: mc.doppler * self.doppler_sign });
            n += 1;
        }
        // all ranges are 64-90 ms: a spread beyond 25 ms means a timeline is off
        if n < 4 || tmax - tmin > 0.025 { return None; }
        let list: [Obs; NCH] = core::array::from_fn(|i| obs[i].unwrap_or(obs[0].unwrap()));
        let opts = SolveOpts { tropo: self.use_tropo, iono: if self.use_iono { self.iono.as_ref() } else { None }, x0: self.x0 };
        let fix = solve(&list[..n], &opts)?;
        // reject nonsense (bad timeline / ephemeris) rather than print it
        if !(-1000.0..20_000.0).contains(&fix.h) || fix.pdop > 50.0 { return None; }
        self.x0 = Some(fix.pos);
        if let Some(w) = self.week {
            self.last_utc = Some(gps_to_utc(w, fix.t_rx, self.leap));
        }
        self.last_fix = Some(fix);
        Some(fix)
    }

    /// Forget the last fix (e.g. no fix for a while), so NMEA reports no fix.
    pub fn clear_fix(&mut self) { self.last_fix = None; }

    /// The once-a-second NMEA set: GGA, GSA, GSV..., RMC, then $PGNSS status.
    pub fn nmea(&self, state: &str, fix_valid: bool, mut out: impl FnMut(&Line)) {
        let fix = if fix_valid { self.last_fix.as_ref() } else { None };
        let utc = self.last_utc.as_ref();
        let (tracked, with_eph, _) = self.counts();
        out(&nmea::gga(utc, fix, tracked));
        out(&nmea::gsa(fix));
        let mut iv: heapless::Vec<InView, NCH> = heapless::Vec::new();
        for c in self.ch.iter().filter(|c| c.active) {
            let el_az = match (self.last_fix.as_ref(), self.eph[c.prn as usize].as_ref()) {
                (Some(f), Some(e)) => {
                    let (el, az) = el_az(f.pos, e.position(f.t_rx).0);
                    Some((el.to_degrees(), az.to_degrees()))
                }
                _ => None,
            };
            let _ = iv.push(InView { prn: c.prn, el_az, cn0: Some(c.cn0) });
        }
        nmea::gsv(&iv, &mut out);
        let sc = fix.and_then(|f| f.vel_enu).map(speed_course);
        out(&nmea::rmc(utc, fix, sc));
        out(&nmea::status(state, tracked, with_eph, fix.map_or(0, |f| f.n_used)));
    }
}
