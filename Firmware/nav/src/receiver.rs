//! The navigation side of the receiver, fed by the tracking loop:
//!   start_channel / stop_channel   a channel began (or stopped) tracking a PRN
//!   on_bit                         a 20 ms GPS data bit from a channel's Front
//!   on_symbol                      a 4 ms Galileo I/NAV symbol (one per dump)
//!   on_meas                        a measurement-latch tick: per channel the grid
//!                                  index of the code period plus chip/phase
//! It keeps subframe / page sync per channel, ephemerides per satellite, the
//! ionosphere/UTC page, and turns ticks into fixes (position.py's pipeline) and NMEA.
//!
//! Galileo ranges use "coarse time": a Galileo channel's latch gives where in the 4 ms code
//! period the signal is; the whole number of periods is fixed from a position and a GPS
//! time good to well under 2 ms - a GPS fix from the same tick, or the last fix plus one
//! GPS satellite. So Galileo needs no navigation-message timing at all, only its ephemeris,
//! and it joins the fix with one extra unknown (the Galileo-GPS offset).

use crate::consts::{CHIP_RATE, NCH, C};
use crate::eph::{decode_iono_utc, EphCollector, Ephemeris, Iono};
use crate::frame::FrameSync;
use crate::bcnav::{BcNav, LdpcWork};
use crate::galileo::{Inav, WordSet};
use crate::nmea::{self, InView, Line};
use crate::solve::{el_az, solve, speed_course, Fix, Obs, SolveOpts, V3};
use crate::time::{full_week, gps_to_utc, Utc, DEFAULT_LEAP};

/// The latch reads the early replica; GPS prompt runs 8 clocks = half a chip behind it.
pub const PROMPT_LAG_CHIPS: f64 = 0.5;
/// Galileo channels space early/prompt/late 2 clocks apart: prompt is 1/8 chip behind.
pub const PROMPT_LAG_CHIPS_GAL: f64 = 0.125;
/// Ticks are ignored for this long after a channel starts (loops settling), ms.
pub const SETTLE_MS: u64 = 1000;
const GAL_PERIOD: f64 = 4e-3;
/// I/NAV page length (2 s: an even and an odd 1 s part).
const GAL_PAGE_S: f64 = 2.0;
/// Where E1-B pages start in each 2 s of GST until a fix has measured it (`page_phase`).
/// E1-B carries the same pages as E5b-I one second later, so odd seconds is the first
/// guess. (Even seconds was tried: the board's cross-check disagreed every time, PG0/2039.)
const GAL_PAGE_PHASE: f64 = 1.0;
/// Largest believable Galileo-GPS range offset (m) in a page-timed fix: really a few
/// metres to tens of metres (inter-system time offset + receiver biases).
const GAL_OFFSET_SANE_M: f64 = 1000.0;
const BDS_PERIOD: f64 = 10e-3;
/// A last fix used to place Galileo ranges must be this recent.
const COARSE_MAX_AGE_S: f64 = 30.0;
pub const GAL_MAX_PRN: usize = 36;

/// One channel's part of a latch tick.
#[derive(Clone, Copy, Debug)]
pub struct MeasCh {
    pub gen: u32,            // channel generation it was taken in (see start_channel)
    pub k: u64,              // grid index of the code period the tick fell in (GPS)
    pub chip: u16,           // early replica: 0..1022 (GPS) / 0..4091 (Galileo)
    pub phase: u16,          // fraction of that chip x 65536
    pub doppler: f64,        // carrier Doppler from the PLL, Hz (NaN if not known)
    pub cn0: f32,
    /// Carrier phase (RTK): the replica's Doppler cycles accumulated since the PLL last
    /// (re)locked, as the NCO counts them (same sign as `doppler`); NaN = not available.
    /// Valid up to a whole number of half cycles (Costas loop) - see `raw_epoch`.
    pub carr: f64,
    pub carr_ticks: u32,     // ticks the carrier count has run without a break
}

/// One satellite's raw observation for RTK (RINEX-style), at a whole GPS second.
#[derive(Clone, Copy, Debug)]
pub struct RawObs {
    pub gal: bool,
    pub bds: bool,
    pub prn: u8,
    pub pr_m: f64,           // pseudorange, m
    pub carr_cyc: f64,       // carrier phase, cycles (RINEX sign: grows with the range)
    pub doppler: f64,        // Hz (positive = approaching)
    pub cn0: f32,
    pub lock_ticks: u32,     // 0.1 s units the phase has been continuous; drops = cycle slip
}

#[derive(Clone, Copy, Debug)]
pub struct MeasEpoch {
    pub ch: [Option<MeasCh>; NCH],
    /// Running count of latch ticks (100 ms apart on the FPGA clock): fixes are stamped
    /// with it, so satellite code positions can be predicted at any later tick.
    pub tick_id: u32,
}

/// A predicted satellite (aiding): where its signal is at latch tick `tick_id`.
#[derive(Clone, Copy, Debug)]
pub struct Pred {
    pub bds: bool,
    pub gal: bool,
    pub prn: u8,
    pub doppler: f64,        // Hz, in the PLL's sense (what a tracker starts at)
    pub pos_chips: f64,      // received code position (prompt) at that tick, chips into the period
    pub tick_id: u32,
    pub el_deg: f64,
}

struct ChanNav {
    prn: u8,
    gen: u32,
    gal: bool,
    active: bool,
    frame: FrameSync,         // GPS
    inav: Inav,               // Galileo
    bds: bool,
    bnav: BcNav,              // BeiDou B-CNAV1
    k_first: Option<u64>,
    cn0: f32,
    /// Data polarity from the last subframe / I/NAV page: true = inverted, i.e. the Costas
    /// loop sits half a cycle out. Known polarity resolves the carrier's half-cycle ambiguity.
    pol: Option<bool>,
    pol_seen: Option<bool>,   // polarity as of the last raw epoch
    pol_tick: u32,            // tick it last changed (the phase restarts there)
    /// Galileo: dump index (4 ms code period) where the last decoded I/NAV page started.
    /// Pages start on even GST seconds, so this times the channel without a position.
    page_k: Option<u64>,
}

impl ChanNav {
    fn new() -> Self {
        Self { prn: 0, gen: 0, gal: false, active: false, frame: FrameSync::new(), inav: Inav::new(),
               bds: false, bnav: BcNav::new(1),
               k_first: None, cn0: f32::NAN, pol: None, pol_seen: None, pol_tick: 0, page_k: None }
    }
}

/// Galileo decoding progress, for the $PGNSS,GAL report.
#[derive(Clone, Copy, Debug, Default)]
pub struct GalStatus {
    pub prn: u8,
    pub cn0: f32,
    pub pages_ok: u32,
    pub pages_bad: u32,
    pub conv: Option<usize>,
    pub eph: bool,
}

pub struct Receiver {
    ch: [ChanNav; NCH],
    coll: [EphCollector; 33],
    eph: [Option<Ephemeris>; 33],
    gal_words: [WordSet; GAL_MAX_PRN + 1],
    gal_eph: [Option<Ephemeris>; GAL_MAX_PRN + 1],
    bds_eph: [Option<Ephemeris>; 64],
    iono: Option<Iono>,
    leap: i32,
    week: Option<u32>,
    pub use_iono: bool,
    pub use_tropo: bool,
    /// +1 if the IF Doppler the PLL reports has the true Doppler's sign, -1 if the RF
    /// front end inverts the spectrum (see tests/replay.rs, which measured it).
    pub doppler_sign: f64,
    pub use_galileo: bool,
    pub use_beidou: bool,
    last_fix: Option<Fix>,
    last_utc: Option<Utc>,
    x0: Option<V3>,
    pub subframes: u32,
    /// Galileo-GPS range offset (m), learned from fixes where it is over-determined.
    gal_offset: Option<f64>,
    /// BeiDou-GPS range offset (m), the same way.
    bds_offset: Option<f64>,
    /// Position from the saved state (hot start): good enough to place Galileo ranges
    /// (and to predict satellites) before this power-up's first fix.
    stored_pos: Option<V3>,
    fix_tick: Option<u32>,
    /// Something worth saving changed since the last save.
    dirty: bool,
    saved_pos: Option<V3>,
    raw_last: Option<f64>,       // whole second of the last raw epoch
    /// Page-timed vs position-timed Galileo transmit times, compared whenever both exist:
    /// (agree, disagree) - a check on page timing for the $PGNSS,GAL line.
    page_check: (u32, u32),
    /// Where E1-B pages start within each 2 s of GST, seconds: measured from fixes (see
    /// `t_raw_gal_paged`); GAL_PAGE_PHASE until then.
    page_phase: Option<f64>,
}

impl Default for Receiver {
    fn default() -> Self { Self::new() }
}

impl Receiver {
    pub fn new() -> Self {
        let mut r = core::mem::MaybeUninit::<Self>::uninit();
        // Safety: init_at writes every field (checked by `_init_at_sets_every_field`)
        unsafe {
            Self::init_at(r.as_mut_ptr());
            r.assume_init()
        }
    }

    /// Build a new Receiver (the same value as `new()`) directly at `p`. A Receiver is
    /// ~100 KB, more than the firmware's whole stack: `new()` builds the value on the stack
    /// before moving it, which overflowed it, so the firmware keeps it in a static built here.
    /// # Safety
    /// `p` must be valid for writes and aligned. An old value there is overwritten, not dropped.
    pub unsafe fn init_at(p: *mut Self) {
        use core::ptr::addr_of_mut as at;
        unsafe fn fill<T, const N: usize>(a: *mut [T; N], f: impl Fn() -> T) {
            let e = a as *mut T;
            for i in 0..N { unsafe { e.add(i).write(f()) } }
        }
        unsafe {
            fill(at!((*p).ch), ChanNav::new);
            fill(at!((*p).coll), EphCollector::default);
            fill(at!((*p).eph), || None);
            fill(at!((*p).gal_words), WordSet::default);
            fill(at!((*p).gal_eph), || None);
            fill(at!((*p).bds_eph), || None);
            at!((*p).iono).write(None);
            at!((*p).leap).write(DEFAULT_LEAP);
            at!((*p).week).write(None);
            at!((*p).use_iono).write(true);
            at!((*p).use_tropo).write(true);
            at!((*p).doppler_sign).write(1.0);
            at!((*p).use_galileo).write(true);
            at!((*p).use_beidou).write(true);
            at!((*p).last_fix).write(None);
            at!((*p).last_utc).write(None);
            at!((*p).x0).write(None);
            at!((*p).subframes).write(0);
            at!((*p).gal_offset).write(None);
            at!((*p).bds_offset).write(None);
            at!((*p).stored_pos).write(None);
            at!((*p).fix_tick).write(None);
            at!((*p).dirty).write(false);
            at!((*p).saved_pos).write(None);
            at!((*p).raw_last).write(None);
            at!((*p).page_check).write((0, 0));
            at!((*p).page_phase).write(None);
        }
    }

    /// Fails to compile when a field is added to Receiver: add it to `init_at` too.
    #[allow(dead_code)]
    fn _init_at_sets_every_field(r: Self) {
        let Self { ch: _, coll: _, eph: _, gal_words: _, gal_eph: _, bds_eph: _, iono: _, leap: _,
                   week: _, use_iono: _, use_tropo: _, doppler_sign: _, use_galileo: _, use_beidou: _,
                   last_fix: _, last_utc: _, x0: _, subframes: _, gal_offset: _, bds_offset: _,
                   stored_pos: _, fix_tick: _, dirty: _, saved_pos: _, raw_last: _, page_check: _, page_phase: _ } = r;
    }

    /// A channel started tracking (`gal`: Galileo E1, `bds`: BeiDou B1C, else GPS L1 C/A).
    pub fn start_channel(&mut self, ch: usize, prn: u8, gen: u32, gal: bool, bds: bool) {
        self.ch[ch] = ChanNav { prn, gen, gal, bds, active: true, bnav: BcNav::new(prn), ..ChanNav::new() };
    }

    /// A BeiDou B1C data symbol (the data prompt, quadrature arm, of one 10 ms dump).
    /// `w`: the LDPC decoder's workspace (used when a whole frame has arrived).
    pub fn on_bsym(&mut self, ch: usize, gen: u32, k: u64, soft: i32, w: &mut LdpcWork) {
        let c = &mut self.ch[ch];
        if !c.active || c.gen != gen || !c.bds { return; }
        c.k_first.get_or_insert(k);
        let prn = c.prn as usize;
        let Some(f) = c.bnav.push(k, soft, w) else { return };
        c.pol = Some(f.inv);
        let Some((e, _wn, _how)) = crate::bcnav::ephemeris(&f.sf2) else { return };
        if !e.plausible() || prn >= 64 { return; }
        if self.bds_eph[prn].is_none_or(|o| o.iode != e.iode || o.toe != e.toe) { self.dirty = true; }
        self.bds_eph[prn] = Some(e);
    }

    pub fn bds_ephemeris(&self, prn: u8) -> Option<&Ephemeris> { self.bds_eph.get(prn as usize)?.as_ref() }

    /// BeiDou channels tracking, with ephemeris; frames decoded / failed (all channels).
    pub fn bds_counts(&self) -> (usize, usize) {
        let mut n = (0, 0);
        for c in self.ch.iter().filter(|c| c.active && c.bds) {
            n.0 += 1;
            if self.bds_eph[c.prn as usize].is_some() { n.1 += 1; }
        }
        n
    }

    /// BeiDou channels' decoding progress: (PRN, C/N0, frames ok, frames failed, ephemeris).
    pub fn bds_status(&self, mut out: impl FnMut(u8, f32, u32, u32, bool)) {
        for c in self.ch.iter().filter(|c| c.active && c.bds) {
            out(c.prn, c.cn0, c.bnav.frames_ok, c.bnav.frames_bad, self.bds_eph[c.prn as usize].is_some());
        }
    }
    pub fn bds_offset(&self) -> Option<f64> { self.bds_offset }

    /// BeiDou transmit time (satellite clock, on the GPS time scale) for a latch reading,
    /// from a position and GPS time good to well under 5 ms (as Galileo, 10 ms periods).
    pub fn t_raw_bds(eph: &Ephemeris, m: &MeasCh, x: V3, t_rx: f64) -> f64 {
        let tau = (m.chip as f64 + m.phase as f64 / 65536.0 - PROMPT_LAG_CHIPS_GAL) / CHIP_RATE;
        let mut t_tx = t_rx - 0.08;
        for _ in 0..2 {
            let (r, _) = eph.position(t_tx);
            let d = [r[0] - x[0], r[1] - x[1], r[2] - x[2]];
            t_tx = t_rx - libm::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) / C;
        }
        let (_, ek) = eph.position(t_tx);
        let t_raw_pred = t_tx + eph.clock(t_tx, ek) - eph.tgd;
        let n = libm::round((t_raw_pred - tau) / BDS_PERIOD);
        n * BDS_PERIOD + tau
    }

    pub fn stop_channel(&mut self, ch: usize) {
        self.ch[ch].active = false;
    }

    pub fn ephemeris(&self, prn: u8) -> Option<&Ephemeris> { self.eph.get(prn as usize)?.as_ref() }
    pub fn gal_ephemeris(&self, prn: u8) -> Option<&Ephemeris> { self.gal_eph.get(prn as usize)?.as_ref() }
    pub fn iono(&self) -> Option<&Iono> { self.iono.as_ref() }
    pub fn leap_seconds(&self) -> i32 { self.leap }
    pub fn last_fix(&self) -> Option<&Fix> { self.last_fix.as_ref() }
    pub fn last_utc(&self) -> Option<&Utc> { self.last_utc.as_ref() }

    /// A 20 ms GPS data bit from channel `ch` (generation `gen`) starting at grid index k.
    pub fn on_bit(&mut self, ch: usize, gen: u32, k: u64, soft: i32) {
        let c = &mut self.ch[ch];
        if !c.active || c.gen != gen || c.gal { return; }
        c.k_first.get_or_insert(k);
        let prn = c.prn;
        for sf in c.frame.push(k, soft).into_iter().flatten() {
            self.subframes += 1;
            self.ch[ch].pol = Some(sf.inverted);
            if let Some(e) = self.coll[prn as usize].add(&sf) {
                self.week.get_or_insert(full_week(e.wn));
                if self.eph[prn as usize].is_none_or(|o| o.iodc != e.iodc || o.toe != e.toe) { self.dirty = true; }
                self.eph[prn as usize] = Some(e);
            }
            if let Some((io, ls)) = decode_iono_utc(&sf) {
                self.iono = Some(io);
                if (10..=40).contains(&ls) { self.leap = ls as i32; }
            }
        }
    }

    /// A Galileo I/NAV symbol (the data prompt of one 4 ms dump) from channel `ch`.
    pub fn on_symbol(&mut self, ch: usize, gen: u32, k: u64, soft: i32) {
        let c = &mut self.ch[ch];
        if !c.active || c.gen != gen || !c.gal { return; }
        c.k_first.get_or_insert(k);
        let prn = c.prn as usize;
        if let Some(w) = c.inav.push(k, soft) {
            c.pol = Some(w.pol < 0);
            c.page_k = Some(w.k);
            if prn <= GAL_MAX_PRN {
                if let Some(e) = self.gal_words[prn].add(prn as u8, &w.data) {
                    if self.gal_eph[prn].is_none_or(|o| o.iodc != e.iodc || o.toe != e.toe) { self.dirty = true; }
                    self.gal_eph[prn] = Some(e);
                }
            }
        }
    }

    /// Galileo channels' decoding progress.
    pub fn gal_status(&self, out: &mut heapless::Vec<GalStatus, NCH>) {
        for c in self.ch.iter().filter(|c| c.active && c.gal) {
            let _ = out.push(GalStatus {
                prn: c.prn, cn0: c.cn0, pages_ok: c.inav.pages_ok, pages_bad: c.inav.pages_bad,
                conv: c.inav.conv(),
                eph: self.gal_eph.get(c.prn as usize).is_some_and(|e| e.is_some()),
            });
        }
    }

    /// Channels currently tracking (active), with ephemeris, with a time anchor (GPS).
    pub fn counts(&self) -> (usize, usize, usize) {
        let mut n = (0, 0, 0);
        for c in self.ch.iter().filter(|c| c.active && !c.gal && !c.bds) {
            n.0 += 1;
            if self.eph[c.prn as usize].is_some() { n.1 += 1; }
            if c.frame.anchor().is_some() { n.2 += 1; }
        }
        n
    }

    /// Galileo channels tracking, and with ephemeris.
    /// The learned Galileo-GPS offset (m), if any.
    pub fn gal_offset(&self) -> Option<f64> { self.gal_offset }

    pub fn gal_counts(&self) -> (usize, usize) {
        let mut n = (0, 0);
        for c in self.ch.iter().filter(|c| c.active && c.gal) {
            n.0 += 1;
            if self.gal_eph.get(c.prn as usize).is_some_and(|e| e.is_some()) { n.1 += 1; }
        }
        n
    }

    pub fn set_cn0(&mut self, ch: usize, cn0: f32) { self.ch[ch].cn0 = cn0; }

    /// Transmit time on the satellite clock for one GPS channel's latch reading.
    pub fn t_raw(&self, ch: usize, m: &MeasCh) -> Option<f64> {
        let c = &self.ch[ch];
        if !c.active || c.gen != m.gen || c.gal { return None; }
        if m.k < c.k_first? + SETTLE_MS { return None; }
        let (k_sf, tow) = c.frame.anchor()?;
        let t_sf = tow as f64 * 6.0 - 6.0;
        let pos_chips = m.chip as f64 + m.phase as f64 / 65536.0 - PROMPT_LAG_CHIPS;
        Some(t_sf + (m.k as f64 - k_sf as f64) * 1e-3 + pos_chips / CHIP_RATE)
    }

    /// Galileo transmit time (satellite clock) for a latch reading, given a receiver
    /// position and GPS time good to well under 2 ms (coarse time).
    pub fn t_raw_gal(eph: &Ephemeris, m: &MeasCh, x: V3, t_rx: f64) -> f64 {
        let tau = (m.chip as f64 + m.phase as f64 / 65536.0 - PROMPT_LAG_CHIPS_GAL) / CHIP_RATE;
        // predicted transmit time: two passes of range / c
        let mut t_tx = t_rx - 0.08;
        for _ in 0..2 {
            let (r, _) = eph.position(t_tx);
            let d = [r[0] - x[0], r[1] - x[1], r[2] - x[2]];
            t_tx = t_rx - libm::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) / C;
        }
        let (_, ek) = eph.position(t_tx);
        let t_raw_pred = t_tx + eph.clock(t_tx, ek) - eph.tgd;
        let n = libm::round((t_raw_pred - tau) / GAL_PERIOD);
        n * GAL_PERIOD + tau
    }

    /// Time from the start of the page that began at dump `page_k` to a latch reading.
    fn since_page(page_k: u64, m: &MeasCh) -> f64 {
        let tau = (m.chip as f64 + m.phase as f64 / 65536.0 - PROMPT_LAG_CHIPS_GAL) / CHIP_RATE;
        (m.k as f64 - page_k as f64) * GAL_PERIOD + tau
    }

    /// Galileo transmit time (satellite clock) for a latch reading from the channel's own
    /// I/NAV page timing, no position needed. Pages are 2 s and start at the same point of
    /// every 2 s of GST (GST runs with GPS time) - `phase` seconds in - so the reading is
    /// that start plus 4 ms per dump since plus the code phase. Which start: the one that
    /// puts it nearest `t_ref`, any GPS satellite's transmit time (all are within ~40 ms).
    pub fn t_raw_gal_paged(page_k: u64, m: &MeasCh, t_ref: f64, phase: f64) -> f64 {
        let x = Self::since_page(page_k, m) + phase;
        x + GAL_PAGE_S * libm::round((t_ref - x) / GAL_PAGE_S)
    }

    /// Page-timed vs position-timed Galileo times: (agreed, disagreed) so far, and the
    /// page phase measured (s; None until a fix has measured it).
    pub fn page_check(&self) -> (u32, u32, Option<f64>) { (self.page_check.0, self.page_check.1, self.page_phase) }

    /// A latch tick: solve if enough usable channels. Updates the last fix / UTC.
    pub fn on_meas(&mut self, m: &MeasEpoch) -> Option<Fix> {
        let mut gps: [Option<Obs>; NCH] = [None; NCH];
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
            gps[n] = Some(Obs { prn, eph, t_raw: t, doppler: mc.doppler * self.doppler_sign, gal: false, bds: false });
            n += 1;
        }
        // all ranges are 64-90 ms: a spread beyond 25 ms means a timeline is off
        if n > 0 && tmax - tmin > 0.025 { n = 0; }
        let opts = SolveOpts { tropo: self.use_tropo, iono: if self.use_iono { self.iono.as_ref() } else { None },
                               x0: self.x0, gal_prior: None, bds_prior: None };

        // 1. GPS on its own, when it can: the position + time Galileo ranges hang off
        let gps_fix = if n >= 4 {
            let list: [Obs; NCH] = core::array::from_fn(|i| gps[i].unwrap_or(gps[0].unwrap()));
            solve(&list[..n], &opts)
        } else { None };

        // 2. Galileo ranges by coarse time: from that fix, or the last fix + one GPS range
        let coarse = match (&gps_fix, &self.last_fix, n) {
            (Some(f), _, _) => Some((f.pos, f.t_rx)),
            (None, Some(lf), k) if k >= 1 => {
                let o = gps[0].unwrap();
                let (t_gps, r) = o.eph.state(o.t_raw);
                let d = [r[0] - lf.pos[0], r[1] - lf.pos[1], r[2] - lf.pos[2]];
                let t_rx = t_gps + libm::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) / C;
                (libm::fabs(t_rx - lf.t_rx) < COARSE_MAX_AGE_S).then_some((lf.pos, t_rx))
            }
            // no fix yet this power-up: the saved position (hot start) does - placing a
            // Galileo range only needs the position to ~100 km
            (None, None, k) if k >= 1 && self.stored_pos.is_some() => {
                let x = self.stored_pos.unwrap();
                let o = gps[0].unwrap();
                let (t_gps, r) = o.eph.state(o.t_raw);
                let d = [r[0] - x[0], r[1] - x[1], r[2] - x[2]];
                Some((x, t_gps + libm::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) / C))
            }
            _ => None,
        };
        let mut all = gps;
        let mut na = n;
        // Galileo: timed from the coarse position + time when there is one. Before any
        // position (no fix yet, nothing saved), from the channel's I/NAV page timing and
        // one GPS satellite's time instead - so e.g. 3 GPS + 3 Galileo fix from cold.
        let t_ref = if n > 0 { gps[0].map(|o| o.t_raw) } else { None };
        let mut paged = false;
        let mut check = (0u32, 0u32);
        let mut measured: Option<f64> = None;
        if self.use_galileo && (coarse.is_some() || t_ref.is_some()) {
            for (i, mc) in m.ch.iter().enumerate() {
                let Some(mc) = mc else { continue };
                let c = &self.ch[i];
                if !c.active || !c.gal || c.gen != mc.gen || na >= NCH { continue; }
                let Some(Some(eph)) = self.gal_eph.get(c.prn as usize) else { continue };
                let phase = self.page_phase.unwrap_or(GAL_PAGE_PHASE);
                let t_page = match (c.page_k, t_ref) {
                    (Some(pk), Some(tr)) if mc.k >= pk => Some(Self::t_raw_gal_paged(pk, mc, tr, phase)),
                    _ => None,
                };
                let t = match coarse {
                    Some((x, t_rx)) => {
                        if eph.health != 0 || libm::fabs(eph.age(t_rx)) > 4.0 * 3600.0 { continue; }
                        let t = Self::t_raw_gal(eph, mc, x, t_rx);
                        if let Some(tp) = t_page {
                            if libm::fabs(tp - t) < 1e-6 { check.0 += 1; } else { check.1 += 1; }
                        }
                        // measure the page phase: where in its 2 s this page really started
                        if let Some(pk) = c.page_k.filter(|&pk| mc.k >= pk) {
                            let ph = t - Self::since_page(pk, mc);
                            measured = Some(ph - GAL_PAGE_S * libm::floor(ph / GAL_PAGE_S));
                        }
                        t
                    }
                    None => {
                        let Some(tp) = t_page else { continue };
                        if eph.health != 0 || libm::fabs(eph.age(tp)) > 4.0 * 3600.0 { continue; }
                        // a sanity bound: a GPS and a Galileo transmit time differ by < 50 ms
                        if libm::fabs(tp - t_ref.unwrap()) > 0.05 { continue; }
                        paged = true;
                        tp
                    }
                };
                all[na] = Some(Obs { prn: c.prn, eph, t_raw: t, doppler: mc.doppler * self.doppler_sign, gal: true, bds: false });
                na += 1;
            }
        }
        self.page_check.0 = self.page_check.0.saturating_add(check.0);
        self.page_check.1 = self.page_check.1.saturating_add(check.1);
        if measured.is_some() { self.page_phase = measured; }
        if let (true, Some((x, t_rx))) = (self.use_beidou, coarse) {
            for (i, mc) in m.ch.iter().enumerate() {
                let Some(mc) = mc else { continue };
                let c = &self.ch[i];
                if !c.active || !c.bds || c.gen != mc.gen || na >= NCH { continue; }
                let Some(Some(eph)) = self.bds_eph.get(c.prn as usize) else { continue };
                if libm::fabs(eph.age(t_rx)) > 4.0 * 3600.0 { continue; }
                let t = Self::t_raw_bds(eph, mc, x, t_rx);
                all[na] = Some(Obs { prn: c.prn, eph, t_raw: t, doppler: mc.doppler * self.doppler_sign, gal: false, bds: true });
                na += 1;
            }
        }

        // 3. everything together (GPS-only when no Galileo range was added)
        let fix = if na > n {
            let list: [Obs; NCH] = core::array::from_fn(|i| all[i].unwrap_or(all[0].unwrap()));
            // page-timed Galileo: no offset prior, so that a timing error would show as an
            // impossible offset (a whole 4 ms period is 1200 km) instead of a wrong position
            let o = SolveOpts { x0: coarse.map(|c| c.0).or(opts.x0),
                                gal_prior: if paged { None } else { self.gal_offset },
                                bds_prior: self.bds_offset, ..opts };
            let f = solve(&list[..na], &o)
                .filter(|f| !paged || f.n_gal == 0 || libm::fabs(f.gal_offset_m) < GAL_OFFSET_SANE_M);
            // learn the offsets where the fix over-determines them (>= 6 ranges, or 2+ of the system)
            if let Some(f) = f.as_ref() {
                if f.n_bds > 0 && (f.n_used >= 6 || f.n_bds >= 2) {
                    self.bds_offset = Some(match self.bds_offset {
                        Some(g) => g + 0.1 * (f.bds_offset_m - g),
                        None => f.bds_offset_m,
                    });
                }
                if f.n_gal > 0 && !paged && (f.n_used >= 6 || f.n_gal >= 2) {
                    self.gal_offset = Some(match self.gal_offset {
                        Some(g) => g + 0.1 * (f.gal_offset_m - g),
                        None => f.gal_offset_m,
                    });
                }
            }
            match (f, gps_fix) {
                // a combined fix with impossible geometry: GPS alone, if that is sane
                (Some(f), Some(g)) if f.pdop > 50.0 => Some(g),
                (f, g) => f.or(g),
            }
        } else {
            gps_fix
        }?;
        // reject nonsense (bad timeline / ephemeris) rather than print it
        if !(-1000.0..20_000.0).contains(&fix.h) || fix.pdop > 50.0 { return None; }
        self.x0 = Some(fix.pos);
        self.fix_tick = Some(m.tick_id);
        if self.saved_pos.is_none_or(|p| {
            let d = [p[0] - fix.pos[0], p[1] - fix.pos[1], p[2] - fix.pos[2]];
            d[0] * d[0] + d[1] * d[1] + d[2] * d[2] > 100.0 * 100.0
        }) { self.dirty = true; }
        if let Some(w) = self.week {
            self.last_utc = Some(gps_to_utc(w, fix.t_rx, self.leap));
        }
        self.last_fix = Some(fix);
        Some(fix)
    }

    // ------------------------------------------------------------------ hot start
    /// Anything new worth saving (an ephemeris, a move of > 100 m)?
    pub fn needs_save(&self) -> bool { self.dirty }

    /// The state to keep across power cycles.
    pub fn snapshot(&mut self) -> crate::store::Saved {
        self.dirty = false;
        let pos = self.last_fix.map(|f| f.pos).or(self.stored_pos);
        self.saved_pos = pos;
        let (week, tow) = match (self.week, self.last_fix) {
            (Some(w), Some(f)) => (w, f.t_rx),
            _ => (0, 0.0),
        };
        crate::store::Saved {
            week, tow, pos, gal_offset: self.gal_offset, iono: self.iono, leap: self.leap,
            gps: self.eph, gal: self.gal_eph,
            bds: self.bds_eph.iter().enumerate().filter_map(|(p, e)| e.map(|e| (p as u8, e))).take(12).collect(),
        }
    }

    /// Load saved state at power-up. Ephemerides that are too old for the current time
    /// are skipped by the usual age check once the time is known.
    pub fn restore(&mut self, s: &crate::store::Saved) {
        for p in 1..33 { if self.eph[p].is_none() { self.eph[p] = s.gps[p]; } }
        for p in 1..=GAL_MAX_PRN { if self.gal_eph[p].is_none() { self.gal_eph[p] = s.gal[p]; } }
        for (p, e) in s.bds.iter() { if (*p as usize) < 64 && self.bds_eph[*p as usize].is_none() { self.bds_eph[*p as usize] = Some(*e); } }
        if self.iono.is_none() { self.iono = s.iono; }
        if (10..=40).contains(&s.leap) { self.leap = s.leap; }
        if self.gal_offset.is_none() { self.gal_offset = s.gal_offset; }
        if s.week != 0 { self.week.get_or_insert(s.week); }
        self.stored_pos = s.pos;
        self.saved_pos = s.pos;
    }

    /// Is this satellite on a channel?
    pub fn is_tracked(&self, gal: bool, prn: u8) -> bool {
        self.ch.iter().any(|c| c.active && c.gal == gal && !c.bds && c.prn == prn)
    }
    pub fn is_tracked_bds(&self, prn: u8) -> bool {
        self.ch.iter().any(|c| c.active && c.bds && c.prn == prn)
    }

    /// Ephemerides held (GPS, Galileo), e.g. for a "loaded N from flash" report.
    pub fn eph_held(&self) -> (usize, usize) {
        (self.eph.iter().flatten().count(), self.gal_eph.iter().flatten().count())
    }
    pub fn bds_eph_held(&self) -> usize { self.bds_eph.iter().flatten().count() }

    // ------------------------------------------------------------------ aiding
    /// Every satellite with an ephemeris that should be above `min_el_deg` at latch tick
    /// `tick_id`, with its Doppler and where its code is then - from the latest fix (which
    /// must be recent: the time between ticks comes from the receiver's own clock).
    /// GPS and Galileo alike: whichever system gave the fix, both get aided.
    pub fn predictions(&self, tick_id: u32, min_el_deg: f64, mut out: impl FnMut(Pred)) {
        let (Some(f), Some(ft)) = (self.last_fix.as_ref(), self.fix_tick) else { return };
        let dt_ticks = tick_id.wrapping_sub(ft) as f64;
        if dt_ticks > 600.0 { return; }                              // fix older than a minute
        let d = if f.drift_mps.is_finite() { f.drift_mps } else { 0.0 };
        let t_rx = f.t_rx + 0.1 * dt_ticks * (1.0 - d / C);
        let x = f.pos;
        let vr = f.vel.unwrap_or([0.0; 3]);
        let lambda = crate::consts::LAMBDA_L1;
        for sys in 0..3u8 {
            let (gal, bds) = (sys == 1, sys == 2);
            let list: &[Option<Ephemeris>] = match sys { 0 => &self.eph[..], 1 => &self.gal_eph[..], _ => &self.bds_eph[..] };
            for (prn, e) in list.iter().enumerate() {
                let Some(e) = e else { continue };
                if e.health != 0 || libm::fabs(e.age(t_rx)) > 4.0 * 3600.0 { continue; }
                if bds && !(crate::bds::MIN_PRN as usize..=crate::bds::MAX_PRN as usize).contains(&prn) { continue; }
                let mut t_tx = t_rx - 0.075;
                let mut r = [0.0; 3];
                for _ in 0..3 {
                    r = e.position(t_tx).0;
                    let dd = [r[0] - x[0], r[1] - x[1], r[2] - x[2]];
                    t_tx = t_rx - libm::sqrt(dd[0] * dd[0] + dd[1] * dd[1] + dd[2] * dd[2]) / C;
                }
                let (el, _) = el_az(x, r);
                let el_deg = el.to_degrees();
                if el_deg < min_el_deg { continue; }
                let (_, ek) = e.position(t_tx);
                let t_raw = t_tx + e.clock(t_tx, ek) - e.tgd;
                let (period, chips) = if bds { (BDS_PERIOD, 10230.0) } else if gal { (4e-3, 4092.0) } else { (1e-3, 1023.0) };
                let ph = t_raw / period;
                let pos_chips = (ph - libm::floor(ph)) * chips;
                let dd = [r[0] - x[0], r[1] - x[1], r[2] - x[2]];
                let rng = libm::sqrt(dd[0] * dd[0] + dd[1] * dd[1] + dd[2] * dd[2]);
                let u = [dd[0] / rng, dd[1] / rng, dd[2] / rng];
                let vs = e.velocity(t_tx);
                let rr = u[0] * (vs[0] - vr[0]) + u[1] * (vs[1] - vr[1]) + u[2] * (vs[2] - vr[2]) + d;
                let doppler = -rr / lambda * self.doppler_sign;
                out(Pred { gal, bds, prn: prn as u8, doppler, pos_chips, tick_id, el_deg });
            }
        }
    }

    // ------------------------------------------------------------------ RTK raw data
    /// Raw observations for RTK post-processing, once per GPS second: call at every latch
    /// tick; returns (GPS week, whole second of week) at the one tick nearest a whole second
    /// (within 0.05 s), with the observations moved to exactly that second by their
    /// Doppler (good to a millimetre over 50 ms).
    ///
    /// Receiver time comes from the last fix (propagated tick by tick with the clock drift),
    /// so pseudoranges have the receiver clock already removed (RINEX "RCV CLOCK OFFS
    /// APPL"); the carrier keeps the oscillator's own drift, common to every satellite and
    /// gone in RTK's double differences.
    ///
    /// Carrier phase = -(accumulated Doppler cycles) + 1/2 if the data arrive inverted.
    /// Reported only once the polarity is known; a polarity change or a break in the
    /// count restarts `lock_ticks` (a cycle slip for RTKLIB).
    pub fn raw_epoch(&mut self, m: &MeasEpoch, out: &mut heapless::Vec<RawObs, NCH>) -> Option<(u32, f64)> {
        out.clear();
        let (Some(f), Some(ft), Some(week)) = (self.last_fix.as_ref(), self.fix_tick, self.week) else { return None };
        let dt_ticks = m.tick_id.wrapping_sub(ft) as f64;
        if dt_ticks > 600.0 { return None; }
        let d = if f.drift_mps.is_finite() { f.drift_mps } else { 0.0 };
        let t_rx = f.t_rx + 0.1 * dt_ticks * (1.0 - d / C);
        let sec = libm::round(t_rx);
        let shift = sec - t_rx;                     // s, to move the observations by
        if libm::fabs(shift) > 0.05 || self.raw_last == Some(sec) { return None; }
        self.raw_last = Some(sec);
        let x = f.pos;
        let lambda = crate::consts::LAMBDA_L1;
        for (i, mc) in m.ch.iter().enumerate() {
            let Some(mc) = mc else { continue };
            {
                let c = &mut self.ch[i];
                if !c.active || c.gen != mc.gen { continue; }
                if c.pol != c.pol_seen { c.pol_seen = c.pol; c.pol_tick = m.tick_id; }
            }
            let c = &self.ch[i];
            let (Some(inv), true, true) = (c.pol, mc.carr.is_finite(), mc.doppler.is_finite()) else { continue };
            let t_tx = if c.bds {
                let Some(Some(e)) = self.bds_eph.get(c.prn as usize) else { continue };
                Self::t_raw_bds(e, mc, x, t_rx) - crate::eph::BDT_GPST     // BDT, as RINEX wants
            } else if c.gal {
                let Some(Some(e)) = self.gal_eph.get(c.prn as usize) else { continue };
                Self::t_raw_gal(e, mc, x, t_rx)
            } else {
                let Some(t) = self.t_raw(i, mc) else { continue };
                t
            };
            let fd = mc.doppler * self.doppler_sign;          // true Doppler, Hz
            let pr = C * (t_rx - t_tx) - lambda * fd * shift;  // range rate = -lambda * fd
            let carr = -(mc.carr * self.doppler_sign) + if inv { 0.5 } else { 0.0 } - fd * shift;
            let lock_ticks = mc.carr_ticks.min(m.tick_id.wrapping_sub(c.pol_tick));
            // (BeiDou: the pseudorange is against BDT; RINEX time tags are GPS time, so add
            //  the 14 s back: the range itself must stay ~20000 km)
            let pr = if c.bds { pr - C * crate::eph::BDT_GPST } else { pr };
            let _ = out.push(RawObs { gal: c.gal, bds: c.bds, prn: c.prn, pr_m: pr, carr_cyc: carr, doppler: fd,
                                      cn0: mc.cn0, lock_ticks });
        }
        if sec >= 604800.0 { return Some((week as u32 + 1, sec - 604800.0)); }
        Some((week as u32, sec))
    }

    /// Forget the last fix (e.g. no fix for a while), so NMEA reports no fix.
    pub fn clear_fix(&mut self) { self.last_fix = None; }

    /// The once-a-second NMEA set: GGA, GSA (per system), GSV (per system), RMC, then
    /// $PGNSS status. Talker GN for the combined sentences once Galileo is in the fix.
    pub fn nmea(&self, state: &str, fix_valid: bool, mut out: impl FnMut(&Line)) {
        let fix = if fix_valid { self.last_fix.as_ref() } else { None };
        let utc = self.last_utc.as_ref();
        let (tracked, with_eph, _) = self.counts();
        let (gal_tracked, gal_eph) = self.gal_counts();
        let (bds_tracked, _) = self.bds_counts();
        let gn = fix.is_some_and(|f| f.n_gal > 0 || f.n_bds > 0);
        out(&nmea::gga(utc, fix, tracked + gal_tracked + bds_tracked, gn));
        out(&nmea::gsa(fix, 0));
        if fix.is_some_and(|f| f.n_gal > 0) { out(&nmea::gsa(fix, 1)); }
        if fix.is_some_and(|f| f.n_bds > 0) { out(&nmea::gsa(fix, 2)); }
        for sys in 0..3u8 {
            let mut iv: heapless::Vec<InView, NCH> = heapless::Vec::new();
            for c in self.ch.iter().filter(|c| c.active && (c.bds as u8 * 2 + c.gal as u8) == sys) {
                let e = match sys {
                    0 => self.eph[c.prn as usize].as_ref(),
                    1 => self.gal_eph.get(c.prn as usize).and_then(|e| e.as_ref()),
                    _ => self.bds_eph.get(c.prn as usize).and_then(|e| e.as_ref()),
                };
                let el_az = match (self.last_fix.as_ref(), e) {
                    (Some(f), Some(e)) => {
                        let (el, az) = el_az(f.pos, e.position(f.t_rx).0);
                        Some((el.to_degrees(), az.to_degrees()))
                    }
                    _ => None,
                };
                let _ = iv.push(InView { prn: c.prn, el_az, cn0: Some(c.cn0) });
            }
            if sys == 0 || !iv.is_empty() { nmea::gsv(&iv, sys, &mut out); }
        }
        let sc = fix.and_then(|f| f.vel_enu).map(speed_course);
        out(&nmea::rmc(utc, fix, sc, gn));
        let used = fix.map_or(0, |f| f.n_used);
        let gal_used = fix.map_or(0, |f| f.n_gal);
        let bds_used = fix.map_or(0, |f| f.n_bds);
        out(&nmea::status(state, tracked, with_eph, used - gal_used - bds_used, gal_tracked, gal_eph, gal_used));
    }
}
