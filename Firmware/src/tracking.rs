//! The tracking task: everything on the FPGA's 1 ms clock. Runs on a high-priority
//! interrupt executor, so the nav task's long computations (acquisition, fixes) in the
//! background never delay a loop update.
//!
//! Each pass (paced by the FPGA's IRQ, at most one per PASS_MIN_US):
//!   1. one burst read of every channel's correlators
//!   2. code-phase searches advance by one dump (any number of channels in parallel)
//!   3. tracked channels: DLL / FLL / PLL update; once the PLL runs, the channel's Front
//!      turns prompts into 20 ms bits for the nav task, estimates C/N0 and watches for a
//!      500 Hz false lock
//!   4. one burst write of the new NCO words
//!   5. every new measurement-latch tick: per channel grid index + chip + phase -> nav
//!
//! auto on (default): the channel manager below finds satellites (capture -> nav task's
//! acquisition), searches and tracks them, drops ones that are lost, and looks again
//! when channels are free. auto off: channels move only on ch / srch / trk (track.py),
//! and the raw stream / status / meas lines come back; closing the serial port turns
//! auto back on.

use core::fmt::Write as _;
use embassy_futures::select::{select, Either};
use embassy_time::{Duration, Instant, Timer};
use heapless::String;
use nav::acq::CAPTURE_BYTES;
use nav::front::Front;
use nav::receiver::{MeasCh, MeasEpoch};

use crate::commands::{Cmd, CMDS};
use crate::fpga::{self, Correlators, Fpga, Tracker};
use crate::shared::*;
use crate::usb;

pub const NCH: usize = 16;     // must match the bitstream ("nch:" on connect)
const _: () = assert!(NCH <= fpga::MAX_CH && NCH == nav::consts::NCH);
const MEAS_BYTES: usize = 1 + 5 * NCH;   // must match regs.sv
const CARR_BYTES: usize = 1 + 5 * NCH;   // carrier latch (regs.sv A_CARRMEAS)
/// IF cycles in one 0.1 s tick: the carrier NCO counts IF + Doppler, and the IF is exactly
/// a quarter of the sample clock (fword 2^30), so 1636800 / 4 per tick.
const IF_CYCLES_PER_TICK: f64 = 409_200.0;
/// Carrier count sanity: a tick's Doppler cycles vs the loop's frequency x 0.1 s.
const CARR_MAX_ERR_CYC: f64 = 5.0;
/// PLL lock indicator (smoothed cos 2*phase error) below this = phase not trusted.
const CARR_LOCK_MIN: f64 = 0.4;
/// Shortest time between tracking passes. Every channel dumps once per ms, so passes just
/// under 1 ms apart see each dump once, and the gap leaves the other tasks time to run.
const PASS_MIN_US: u64 = 900;
/// ...and at least this long after a pass ends. This task pre-empts everything in thread
/// mode (USB, commands, the nav task), so a pass that overran must still leave them a gap.
const IDLE_MIN_US: u64 = 150;

/// Streamed per dump (manual mode): I_P (3 bytes), Q_P (3), dump count (1).
const STREAM_REC: usize = 7;
const STREAM_BYTES: usize = 10 * STREAM_REC;

/// Code-phase search: slew the code half a chip, skip the dump that straddled the slew,
/// add up |P|^2 over SEARCH_DWELL dumps; 2046 steps go once round the code period.
const SEARCH_STEP: u16 = 8;                      // samples: half a chip
const SEARCH_N: u16 = 16368 / SEARCH_STEP;       // 2046 steps = one full code period
const SEARCH_DWELL: u8 = 5;                      // 2046 x 6 ms = ~12 s a search
/// Noise alone gives a peak/mean of ~3.3 (99%: 4.3) with the 5 ms dwell.
const SEARCH_MIN_RATIO: f64 = 5.0;

/// Channel manager (auto mode).
const LOST_CN0: f32 = 28.0;                      // dB-Hz: noise alone reads ~25 on this estimate
/// A false lock keeps the signal's power (it's in I, flipping sign every dump), so it only
/// counts as one with healthy C/N0; noise flips I's sign half the time too.
const FL_MIN_CN0: f32 = 32.0;
const LOST_SECS: u8 = 3;                         // consecutive 1 s C/N0 windows below it
const RETRY_AFTER: Duration = Duration::from_secs(30);   // before a dropped PRN is tried again
const REACQ_AFTER: Duration = Duration::from_secs(30);   // min time between acquisitions
const CAND_MAX_AGE: Duration = Duration::from_secs(90);  // acquisition Dopplers go stale
/// While an acquisition is still running, only candidates this strong get a channel
/// straight away; the rest wait for the full list, so the strongest get the channels.
const EARLY_RATIO: f32 = 5.0;
const FL_SHIFT_HZ: f64 = 500.0;
/// Galileo's 4 ms dumps put its false lock 125 Hz off (180 deg per dump).
const FL_SHIFT_HZ_GAL: f64 = 125.0;
/// BeiDou B1C: the FLL's atan pull-in is only +-25 Hz with 10 ms dumps, and a start error
/// beyond it settles 1/(2T) = 50 Hz off - a false lock that reads ~4 dB low and (seen
/// outdoors: 20 dB-Hz against Galileo's 28) gets the channel dropped as weak. So a weak
/// BeiDou channel first tries the carrier 50 Hz up, then down, then gives up.
const FL_SHIFT_HZ_BDS: f64 = 50.0;
/// The BeiDou carrier retries, Hz from where it first locked: the +-25 Hz between the
/// FLL's pull-in range and its 50 Hz alias first (the -50 Hz try read best outdoors, 23
/// against 17-20, so the start can be off by an amount between the two), then +-50.
const BDS_FL_SEQ: [f64; 4] = [25.0, -25.0, FL_SHIFT_HZ_BDS, -FL_SHIFT_HZ_BDS];
/// BeiDou loss limit: noise alone reads 1/(pi T) = 15 dB-Hz on this estimate with 10 ms
/// dumps (Galileo, 4 ms: 19; GPS, 1 ms: 25), so 24 was far stricter than for the others.
const LOST_CN0_BDS: f32 = 19.0;
/// $PGNSS,BTRK diagnostics: every this many dumps (0.5 s) per BeiDou channel.
const BTRK_EVERY: u32 = 50;
const CAP_CHUNK_BUSY: usize = 64;                // capture bytes read per pass while tracking
const CAP_CHUNK_IDLE: usize = 128;

/// Galileo E1: a channel's code is lined up from the capture (see `GalAlign`) to within a
/// few chips, then a window search with 1/8-chip steps (the BOC peak is only ~1/3 chip
/// wide) finds it: +-GAL_WIN chips, GAL_DWELL dumps (4 ms each) per step, ~2.3 s.
const GAL_PERIOD_SAMPLES: u32 = 4092 * 16;
const GAL_STEP: u16 = 2;                          // samples: 1/8 chip
const GAL_WIN: f64 = 12.0;                        // chips either side
const GAL_DWELL: u8 = 2;
const GAL_MIN_RATIO: f64 = 6.0;                   // window peak / mean (noise alone reached 3.9 on the bench)
const GAL_LOST_WINDOW: u32 = 250;                 // dumps per C/N0 window (1 s)
/// Galileo's 4 ms integration puts the noise-only reading of the C/N0 estimate ~6 dB
/// lower (~19 dB-Hz against ~25 for GPS), and the pilot it tracks has half the signal:
/// keep Galileo satellites down to 24 dB-Hz.
const LOST_CN0_GAL: f32 = 24.0;
const GAL_REF_MAX_AGE: Duration = Duration::from_secs(400);
const CHIPS_PER_S: f64 = 1.023e6;
/// Aiding (a satellite predicted from a fix): predictions land within ~0.1 chip (measured
/// on a recorded run, nav/tests/replay.rs), so a small window does: GPS +-4 chips in half
/// chips, Galileo +-3 chips in 1/8 chips.
const AID_WIN_GPS: f64 = 4.0;
const AID_WIN_GAL: f64 = 3.0;
const AID_MIN_RATIO: f64 = 4.0;
/// Predictions older than this (latch ticks) are dropped (BeiDou capture candidates can be
/// a few tens of seconds old by the time the search finishes).
const PRED_MAX_AGE_TICKS: u32 = 600;
/// BeiDou B1C: 10 ms code periods (10230 chips x 16 samples); window peak / mean needed;
/// dumps per C/N0 window (1 s).
const BDS_PERIOD_SAMPLES: u32 = 10230 * 16;
const BDS_MIN_RATIO: f64 = 5.0;
const BDS_LOST_WINDOW: u32 = 100;
/// A BeiDou hint older than this isn't rechecked (its Doppler may have drifted too far
/// for the narrow search: up to ~1 Hz/s, see navtask BDS_DRIFT_HZ_PER_S).
const BDS_HINT_MAX_AGE: Duration = Duration::from_secs(600);
const BDS_WORDS: u16 = nav::bds::IMAGE_WORDS as u16;
const L1_HZ: f64 = 1575.42e6;

/// The FPGA driver crosses to the high-priority executor once, at start-up.
pub struct SendFpga(pub Fpga);
unsafe impl Send for SendFpga {}

/// Boot report lines, printed whenever a terminal opens the port.
pub struct Banner {
    pub flash: &'static str,
    pub boot: &'static str,
    pub rf: &'static str,
    /// The last run's crash (diag.rs), if it crashed.
    pub crash: Option<String<160>>,
}

struct Search {
    first: u32,          // samples to slew before the first step (GPS: one step)
    step: u16,           // samples per step
    n_steps: u16,
    dwell: u8,           // dumps summed per step
    period: u32,         // samples per code period
    min_ratio: f64,      // peak / mean needed to start tracking
    k: u16,              // current step (0 = not started)
    slewed_at: u8,       // channel's dump count just after the last slew
    last: Option<u8>,    // dump count last looked at
    n: u8,               // dumps summed so far in this step
    p: u64,              // |P|^2 summed in this step
    best: (u16, u64),    // strongest step and its power
    total: u64,          // sum over all steps (for the mean)
}

impl Search {
    /// GPS: once round the code period in half-chip steps.
    fn new() -> Self {
        Self { first: SEARCH_STEP as u32, step: SEARCH_STEP, n_steps: SEARCH_N, dwell: SEARCH_DWELL,
               period: 16368, min_ratio: SEARCH_MIN_RATIO, k: 0, slewed_at: 0, last: None, n: 0, p: 0,
               best: (0, 0), total: 0 }
    }

    /// A window search: slew `first` samples to the window's start, then steps across
    /// +-`win` chips (GPS: half-chip steps; Galileo: 1/8-chip steps).
    fn window(first: u32, gal: bool, bds: bool, win: f64, min_ratio: f64) -> Self {
        let (step, dwell, period) = if bds { (GAL_STEP, GAL_DWELL, BDS_PERIOD_SAMPLES) }
                                    else if gal { (GAL_STEP, GAL_DWELL, GAL_PERIOD_SAMPLES) }
                                    else { (SEARCH_STEP, 3, 16368) };
        let n_steps = (2.0 * win * 16.0 / step as f64) as u16;
        Self { first, step, n_steps, dwell, period, min_ratio, ..Self::new() }
    }

    /// Feed the channel's latest results. Returns Some((samples, done)) when the caller must
    /// slew the code by `samples` (and, unless done, set `slewed_at` from the dump count).
    fn step(&mut self, c: &Correlators) -> Option<(u32, bool)> {
        if self.k == 0 {
            self.k = 1;
            return Some((self.first, false));
        }
        if self.last == Some(c.dumps) { return None; }
        self.last = Some(c.dumps);
        if c.dumps.wrapping_sub(self.slewed_at) < 2 { return None; }   // straddled the slew
        self.p += (c.ip as i64 * c.ip as i64 + c.qp as i64 * c.qp as i64) as u64;
        self.n += 1;
        if self.n < self.dwell { return None; }
        self.total += self.p;
        if self.p > self.best.1 { self.best = (self.k, self.p); }
        self.p = 0;
        self.n = 0;
        if self.k == self.n_steps {
            // back to the best step: a delay of a period less the distance from it (for the
            // GPS full circle that's just best x step)
            let back = (self.n_steps - self.best.0) as u32 * self.step as u32;
            let d = (self.period - back % self.period) % self.period;
            return Some((d, true));
        }
        self.k += 1;
        Some((self.step as u32, false))
    }

    /// (best step, peak power, mean power)
    fn result(&self) -> (u16, u64, u64) {
        (self.best.0, self.best.1, self.total / self.n_steps as u64)
    }
}

/// Everything kept per FPGA channel.
struct Chan {
    prn: u8,
    doppler: f64,
    gal: bool,                   // Galileo E1 channel
    bds: bool,                   // BeiDou B1C channel (neither: GPS)
    gref: bool,                  // the Galileo reference channel (a clock, tracks nothing)
    galign: Option<Align>,       // channel being lined up (Galileo capture or aiding)
    trk: Option<Tracker>,
    search: Option<Search>,
    last_dump: Option<u8>,       // dump count last fed to the tracker
    // nav side (once the PLL runs)
    front: Front,
    gcheck: nav::galileo::LockCheck,   // Galileo false-lock check (pilot vs CS25)
    gen: u32,
    nav_on: bool,
    dop_sum: f64,
    dop_n: u32,
    cn0_n: u32,
    carr: Option<CarrAcc>,       // carrier-phase count (RTK)
    low: u8,                     // consecutive low-C/N0 seconds
    fl_try: u8,                  // false-lock recovery attempts (0 = none)
    fl_f0: f64,                  // the falsely locked frequency
    // manual-mode output
    stream: heapless::Vec<u8, STREAM_BYTES>,
    tick: u32,
}

impl Chan {
    fn new() -> Self {
        Self {
            prn: 0, doppler: 0.0, gal: false, bds: false, gref: false, galign: None, trk: None, search: None, last_dump: None,
            front: Front::new(), gcheck: nav::galileo::LockCheck::new(), gen: 0, nav_on: false, dop_sum: 0.0, dop_n: 0, cn0_n: 0,
            carr: None, low: 0, fl_try: 0, fl_f0: 0.0, stream: heapless::Vec::new(), tick: 0,
        }
    }
    fn idle(&self) -> bool {
        self.trk.is_none() && self.search.is_none() && self.galign.is_none() && !self.gref
    }

    /// Stop tracking / searching (the FPGA channel keeps running open loop).
    fn stop(&mut self, ch: usize) {
        self.trk = None;
        self.search = None;
        self.galign = None;
        self.gref = false;
        self.nav_stop(ch);
    }
    fn nav_stop(&mut self, ch: usize) {
        if self.nav_on {
            let _ = NAV_MSG.try_send(NavMsg::Stop { ch: ch as u8 });
        }
        self.nav_on = false;
    }
    fn start_tracking(&mut self, doppler: f64, pll: bool, csign: f64) {
        let mut t = if self.bds { Tracker::new_bds(doppler) } else if self.gal { Tracker::new_gal(doppler) } else { Tracker::new(doppler, pll) };
        t.csign = csign;
        self.trk = Some(t);
        self.search = None;
        self.stream.clear();
        self.tick = 0;
        self.low = 0;
        self.fl_try = 0;
    }
}

/// Where a satellite's code is believed to be.
#[derive(Clone, Copy)]
enum Src {
    /// Galileo acquisition: code phase in a capture with a running reference channel
    Capture { code_phase: f32 },
    /// Aiding: predicted from a fix - prompt position (chips) at latch tick `tick_id`
    Pred { pos_chips: f64, tick_id: u32 },
}

/// A channel's carrier phase, counted tick to tick from the FPGA's latch (RTK). Restarts
/// whenever the PLL isn't locked, the channel restarts, or a tick's count doesn't match
/// the loop's frequency (a slip, or a missed reading too long to bridge).
#[derive(Clone, Copy)]
struct CarrAcc {
    gen: u32,
    tick_id: u32,
    cyc: u32,                    // latched whole cycles (24 bits)
    frac: u16,
    acc: f64,                    // Doppler cycles since the start
    ticks: u32,
}

/// Lining a channel up with its satellite's code (see `align`).
struct Align {
    gal: bool,
    bds: bool,
    prn: u8,
    doppler: f64,
    src: Src,
    load_word: u16,              // next code-memory word to write (Galileo 512 / BeiDou 1279 = done)
    released_tick: Option<u32>,  // latch tick id known when the channel was released
}

/// The Galileo reference: a channel released at a timed moment just before a capture,
/// running at exactly 1.023 Mchip/s, so the measurement latch shows how much time has
/// passed since the capture (mod 4 ms) - which is what places each satellite's code.
#[derive(Clone, Copy)]
struct GalRef {
    ch: usize,
    id: u32,                     // the capture it belongs to
    delta: f64,                  // s from the reference's release to the capture start
    t_cap: Instant,
    done: bool,                  // nav finished searching that capture
}

/// The latest measurement-latch tick: per channel the early replica's position (chips).
#[derive(Clone, Copy)]
struct Latch {
    tick_id: u32,                // running count of ticks (see MeasEpoch::tick_id)
    pos: [f64; NCH],
    at: Instant,
}

/// Capture states; `gal` = the id of the Galileo reference started with this capture
/// (0 = none): the nav task searches Galileo only in a capture that has one.
/// `recheck`: a BeiDou recheck capture (only the hinted satellites are searched in it).
enum Cap {
    Idle,
    Started(Instant, u32, bool),
    Reading { buf: &'static mut [u8; CAPTURE_BYTES], off: usize, gal: u32, stamp: Option<(u32, u32)>, recheck: bool },
    Waiting(Instant),
}

/// The channel manager's state (auto mode).
struct Auto {
    on: bool,
    cands: Candidates,
    cands_at: Option<Instant>,
    cap: Cap,
    last_acq: Option<Instant>,
    retry_after: [Option<Instant>; 33],
    force: u64,                  // bit p: PRN p was offered with "cand ... force"
    gcands: heapless::Vec<GalCandidate, 16>,
    gal_retry: [Option<Instant>; 37],
    bds_retry: [Option<Instant>; 64],
    /// Captures time-stamped on the latch grid: (id, tick id, samples after it) - BeiDou
    caps: heapless::Vec<(u32, u32, u32), 4>,
    /// BeiDou satellites to look for again in a fresh capture (see BdsHint)
    bds_hints: heapless::Vec<BdsHint, 8>,
    last_tick_byte: Option<u8>,
    preds: heapless::Vec<nav::receiver::Pred, 24>,
    gref: Option<GalRef>,
    next_id: u32,
    latch: Option<Latch>,
}

impl Auto {
    fn new(on: bool) -> Self {
        Self { on, cands: Candidates::new(), cands_at: None, cap: Cap::Idle, last_acq: None, retry_after: [None; 33], force: 0,
               gcands: heapless::Vec::new(), gal_retry: [None; 37], bds_retry: [None; 64], caps: heapless::Vec::new(), bds_hints: heapless::Vec::new(), last_tick_byte: None,
               preds: heapless::Vec::new(), gref: None,
               next_id: 1, latch: None }
    }
    fn capturing(&self) -> bool { matches!(self.cap, Cap::Started(..) | Cap::Reading { .. }) }
}

/// Worst-case times (us) since the last report.
#[derive(Default)]
struct Timing {
    pass: u64,
    rd: u64,
    upd: u64,
    wr: u64,
    out: u64,
    passes: u32,
}

fn in_use(chans: &[Chan; NCH], prn: u8, gal: bool) -> bool {
    chans.iter().any(|c| c.prn == prn && c.gal == gal && !c.bds && !c.idle())
}
fn in_use_bds(chans: &[Chan; NCH], prn: u8) -> bool {
    chans.iter().any(|c| c.prn == prn && c.bds && !c.idle())
}

#[embassy_executor::task]
pub async fn run(fpga: SendFpga, banner: Banner) -> ! {
    let mut fpga = fpga.0;
    let mut chans: [Chan; NCH] = core::array::from_fn(|_| Chan::new());
    let mut csign: f64 = 1.0;
    let mut tm = Timing::default();
    let mut next_meas = Instant::now();
    let mut last_tick: Option<u8> = None;
    let mut tick_id: u32 = 0;                    // running count of latch ticks
    let mut next_pass = Instant::now();
    let mut auto = Auto::new(true);
    let mut was_connected = false;
    let nch_fpga = fpga.num_channels().await.unwrap_or(0);

    loop {
        // boot report + "nch:" each time a terminal opens the port (track.py reads nch)
        let connected = usb::connected();
        if connected && !was_connected {
            Timer::after_millis(100).await;
            usb::send_wait(banner.flash).await;
            usb::send_wait(banner.boot).await;
            usb::send_wait(banner.rf).await;
            if let Some(c) = &banner.crash { usb::send_wait(c).await; }
            let mut st: String<64> = String::new();
            let _ = write!(st, "stack: {} of {} bytes never used\r\n", crate::diag::stack_free(), crate::diag::stack_size());
            usb::send_wait(&st).await;
            let mut l: String<48> = String::new();
            let _ = write!(l, "nch: {}\r\nauto: {}\r\n", nch_fpga, if auto.on { "on" } else { "off" });
            usb::send_wait(&l).await;
        }
        if !connected && was_connected && !auto.on {
            // the port closed after a manual session (track.py): back to auto
            for (i, c) in chans.iter_mut().enumerate() { c.stop(i); }
            auto = Auto::new(true);
        }
        was_connected = connected;

        let busy = chans.iter().any(|c| !c.idle());
        let capturing = auto.capturing();
        // Busy: wake on the FPGA's IRQ (some channel has an unread dump), paced.
        // Reading a capture with nothing else to do: every 0.5 ms. Otherwise 10 Hz.
        let wait = async {
            if busy {
                fpga.wait_irq().await;
                Timer::at(next_pass.max(Instant::now() + Duration::from_micros(IDLE_MIN_US))).await;
            }
            else if capturing { Timer::after_micros(500).await; }
            else { Timer::after_millis(100).await; }
        };
        let ev = select(CMDS.receive(), wait).await;

        match ev {
            Either::First(cmd) => {
                command(cmd, &mut fpga, &mut chans, &mut auto, &mut csign).await;
            }
            Either::Second(()) => {
                if busy {
                    let pass_t = Instant::now();
                    next_pass = pass_t + Duration::from_micros(PASS_MIN_US);
                    pass(&mut fpga, &mut chans, &mut auto, csign, &mut tm, pass_t).await;
                    // measurement latch: every new tick (10 Hz), polled every 50 ms
                    if Instant::now() >= next_meas {
                        next_meas = Instant::now() + Duration::from_millis(50);
                        let mut m = [0u8; MEAS_BYTES];
                        if fpga.read_meas(&mut m).await.is_ok() && last_tick != Some(m[0]) {
                            if let Some(l) = last_tick { tick_id = tick_id.wrapping_add(m[0].wrapping_sub(l) as u32); }
                            last_tick = Some(m[0]);
                            let mut cb = [0u8; CARR_BYTES];
                            // same tick? (the latch could move between the two reads)
                            let carr = (fpga.read_carr(&mut cb).await.is_ok() && cb[0] == m[0]).then_some(&cb);
                            meas_tick(&m, carr, &mut chans, &mut auto, tick_id);
                        }
                    }
                } else if !auto.on {
                    // manual, nothing running: channel 0's status line, as before
                    let _ = fpga.select(0).await;
                    if let Ok(cor) = fpga.read_correlators().await {
                        send_status_line(0, &cor, None);
                    }
                }
                if auto.on {
                    manage(&mut fpga, &mut chans, &mut auto, busy).await;
                }
                let st = if !auto.on { ST_MAN }
                    else if chans.iter().any(|c| c.nav_on) { ST_TRK }
                    else if chans.iter().any(|c| !c.idle()) { ST_SRCH }
                    else { ST_ACQ };
                STATE.store(st, core::sync::atomic::Ordering::Release);
            }
        }
    }
}

/// Manual control takes over: stop everything the manager started.
async fn auto_off(chans: &mut [Chan; NCH], auto: &mut Auto) {
    if !auto.on { return; }
    for (i, c) in chans.iter_mut().enumerate() { c.stop(i); }
    if let Cap::Reading { .. } = auto.cap { CAPTURE.abandon_fill(); }
    ACQ_ABORT.store(true, core::sync::atomic::Ordering::Release);
    *auto = Auto::new(false);
    STATE.store(ST_MAN, core::sync::atomic::Ordering::Release);
    usb::send_wait("auto: off\r\n").await;
}

async fn command(cmd: Cmd, fpga: &mut Fpga, chans: &mut [Chan; NCH], auto: &mut Auto, csign: &mut f64) {
    match cmd {
        Cmd::Auto { on: true } => {
            for (i, c) in chans.iter_mut().enumerate() { c.stop(i); }
            *auto = Auto::new(true);
            usb::send_wait("auto: on\r\n").await;
        }
        Cmd::Auto { on: false } => {
            if auto.on { auto_off(chans, auto).await; } else { usb::send_wait("auto: off\r\n").await; }
        }
        Cmd::Cand { prn, doppler, force } => {
            if auto.on {
                auto.retry_after[prn as usize] = None;
                if force { auto.force |= 1 << prn; }
                let _ = auto.cands.insert(0, Candidate { prn, doppler, ratio: 99.0 });
                auto.cands_at = Some(Instant::now());
            }
        }
        Cmd::GCand { prn, doppler, code_phase } => {
            let mut l: String<64> = String::new();
            match auto.gref {
                Some(r) if auto.on => {
                    let _ = auto.gcands.insert(0, GalCandidate { prn, doppler, code_phase, ratio: 99.0, capture: r.id });
                    auto.gal_retry[prn as usize] = None;
                    let _ = write!(l, "gcand: E{:02} for capture {} (ref ch {})\r\n", prn, r.id, r.ch);
                }
                _ => { let _ = write!(l, "gcand: no Galileo reference running\r\n"); }
            }
            usb::send_wait(&l).await;
        }
        Cmd::Bds { on } => {
            BDS_ENABLE.store(on, core::sync::atomic::Ordering::Relaxed);
            let _ = on;
        }
        Cmd::Gal { on } => {
            GAL_ENABLE.store(on, core::sync::atomic::Ordering::Relaxed);
            usb::send_wait(if on { "gal: on\r\n" } else { "gal: off\r\n" }).await;
        }
        Cmd::RfWrite { reg, data } => {
            let mut l: String<64> = String::new();
            if !fpga::max2769::safe(reg, data) {
                let _ = write!(l, "rf: refused reg {} = {:07X} (only CONF1..3, chip kept on)\r\n", reg, data);
            } else {
                let ok = fpga.rf_write(reg, data).await.is_ok();
                let _ = write!(l, "rf: reg {} = {:07X} {}\r\n", reg, data, if ok { "ok" } else { "FAILED" });
            }
            usb::send_wait(&l).await;
        }
        Cmd::SetChannel { ch, prn, doppler } => {
            auto_off(chans, auto).await;
            let Some(c) = chans.get_mut(ch as usize) else { return };
            c.stop(ch as usize);
            c.prn = prn;
            c.doppler = doppler;
            c.gal = false;
            let _ = fpga.select(ch).await;
            let _ = fpga.set_channel(prn, doppler, false, false).await;
            let mut l: String<64> = String::new();
            let _ = write!(l, "ch: n={} prn {} doppler {}\r\n", ch, prn, doppler);
            usb::send_wait(&l).await;
        }
        Cmd::Capture => {
            auto_off(chans, auto).await;
            dump_capture(fpga).await;
        }
        Cmd::Track { ch, pll } => {
            auto_off(chans, auto).await;
            let Some(c) = chans.get_mut(ch as usize) else { return };
            c.nav_stop(ch as usize);
            c.start_tracking(c.doppler, pll, *csign);
            c.last_dump = None;
            let mut l: String<48> = String::new();
            let _ = write!(l, "trk: n={} on ({})\r\n", ch, if pll { "dll+pll" } else { "dll" });
            usb::send_wait(&l).await;
        }
        Cmd::Search { ch } => {
            auto_off(chans, auto).await;
            let Some(c) = chans.get_mut(ch as usize) else { return };
            c.stop(ch as usize);
            // doesn't block: each pass steps it one dump; "search:" goes out at the end
            c.search = Some(Search::new());
        }
        Cmd::FlipCarrierSign => {
            *csign = -*csign;
            for c in chans.iter_mut() {
                if let Some(t) = c.trk.as_mut() { t.csign = *csign; }
            }
            let mut l: String<32> = String::new();
            let _ = write!(l, "csign: {:+}\r\n", *csign);
            usb::send_wait(&l).await;
        }
        Cmd::SpiSpeed { mhz } => {
            let ok = fpga.set_spi_hz(mhz * 1_000_000).is_ok();
            let mut l: String<48> = String::new();
            let _ = write!(l, "spi: {} MHz {}\r\n", mhz, if ok { "ok" } else { "rejected" });
            usb::send_wait(&l).await;
        }
        Cmd::SpiTest { n } => {
            let t = Instant::now();
            let (bad_id, bad_sel) = fpga.spi_test(n).await;
            let us = t.elapsed().as_micros();
            let mut l: String<96> = String::new();
            let _ = write!(l, "spitest: n={} bad_id={} bad_sel={} ({} us/round)\r\n",
                           n, bad_id, bad_sel, us / n.max(1) as u64);
            usb::send_wait(&l).await;
        }
    }
}

/// One tracking pass (see the module doc).
async fn pass(fpga: &mut Fpga, chans: &mut [Chan; NCH], auto: &mut Auto, csign: f64,
              tm: &mut Timing, pass_t: Instant) {
    let t = Instant::now();
    let mut all = [0u8; fpga::RESULTS_BYTES * NCH];
    if fpga.read_all_results(&mut all).await.is_err() { return; }
    tm.rd = tm.rd.max(t.elapsed().as_micros());
    let raw_of = |i: usize| -> [u8; fpga::RESULTS_BYTES] {
        all[i * fpga::RESULTS_BYTES..(i + 1) * fpga::RESULTS_BYTES].try_into().unwrap()
    };

    // code-phase searches, all channels at once
    for i in 0..NCH {
        let c = &mut chans[i];
        let Some(s) = c.search.as_mut() else { continue };
        let cor = Correlators::parse(&raw_of(i));
        let Some((samples, done)) = s.step(&cor) else { continue };
        let _ = fpga.select(i as u8).await;
        let _ = fpga.slew(samples).await;
        if !done {
            if let Ok(n) = fpga.dump_count().await { s.slewed_at = n; }
            continue;
        }
        let (k, peak, mean) = s.result();
        let ratio = peak as f64 / mean.max(1) as f64;
        let s_min = s.min_ratio;
        c.search = None;
        if auto.on {
            if ratio >= s_min || (!c.gal && auto.force & (1 << c.prn) != 0) {
                c.start_tracking(c.doppler, true, csign);
                c.last_dump = Some(cor.dumps);   // start from the next (post-slew) dump
            } else if c.bds {
                auto.bds_retry[c.prn as usize] = Some(Instant::now() + RETRY_AFTER);
            } else if c.gal {
                auto.gal_retry[c.prn as usize] = Some(Instant::now() + RETRY_AFTER);
            } else {
                auto.retry_after[c.prn as usize] = Some(Instant::now() + RETRY_AFTER);
            }
            if c.gal || c.bds || s_min == AID_MIN_RATIO {
                // $PGNSS,GSRCH (Galileo) / BSRCH (BeiDou) / ASRCH (GPS, aided): <prn>,<ratio>,<TRK|FAIL>
                usb::send(&nav::nmea::sentence(format_args!("PGNSS,{},{},{:.1},{}",
                    if c.bds { "BSRCH" } else if c.gal { "GSRCH" } else { "ASRCH" }, c.prn, ratio,
                    if c.trk.is_some() { "TRK" } else { "FAIL" })));
            }
        } else {
            let mut l: String<96> = String::new();
            let _ = write!(l, "search: n={} step {} peak {} mean {} ratio {:.1}\r\n", i, k, peak, mean, ratio);
            usb::send_wait(&l).await;
        }
    }

    // tracking loops
    let mut nco = [0u8; 2 + 8 * NCH];        // [mask lo, mask hi, code/carr words per channel]
    let mut nco_mask = 0u16;
    for i in 0..NCH {
        let c = &mut chans[i];
        let Some(trk) = c.trk.as_mut() else { continue };
        let raw = raw_of(i);
        let cor = Correlators::parse(&raw);
        // channels dump at different moments: feed each dump to the loops once
        if c.last_dump == Some(cor.dumps) { continue; }
        c.last_dump = Some(cor.dumps);

        let t = Instant::now();
        trk.update(&cor);
        tm.upd = tm.upd.max(t.elapsed().as_micros());

        // BeiDou diagnostics (auto mode): what the loops are doing, twice a second.
        // $PGNSS,BTRK,<prn>,<F|P>,<|P|>,<|E|>,<|L|>,<lock>,<Doppler Hz>,<E-L disc>,<C/N0>
        if c.bds && auto.on && trk.dumps_seen() % BTRK_EVERY == 0 {
            let m = |i: i32, q: i32| libm::sqrt((i as f64) * (i as f64) + (q as f64) * (q as f64));
            usb::send(&nav::nmea::sentence(format_args!("PGNSS,BTRK,{},{},{:.0},{:.0},{:.0},{:.2},{:.1},{:.3},{:.0}",
                c.prn, if trk.in_pll() { 'P' } else { 'F' }, m(cor.ip, cor.qp), m(cor.ie, cor.qe), m(cor.il, cor.ql),
                trk.lock, trk.doppler, trk.disc, if c.front.cn0.is_finite() { c.front.cn0 } else { 0.0 })));
        }

        // nav side: from the moment the PLL runs
        let mut false_lock = false;
        let mut lost = false;
        if trk.in_pll() {
            if !c.nav_on {
                c.front = if c.bds { Front::new_bds() } else if c.gal { Front::new_gal() } else { Front::new() };
                c.gcheck = nav::galileo::LockCheck::new();
                c.gen = c.gen.wrapping_add(1);
                c.nav_on = true;
                c.cn0_n = 0;
                c.low = 0;
                c.dop_sum = 0.0;
                c.dop_n = 0;
                let _ = NAV_MSG.try_send(NavMsg::Start { ch: i as u8, prn: c.prn, gen: c.gen, gal: c.gal, bds: c.bds });
            }
            let o = c.front.push(cor.dumps, cor.ip, cor.qp);
            if c.bds {
                // one B-CNAV1 symbol per 10 ms dump: the data component sits in quadrature
                // with the pilot the PLL locks to, so it is the data prompt's Q
                let _ = NAV_MSG.try_send(NavMsg::BSym { ch: i as u8, gen: c.gen, k: c.front.k(), soft: cor.qpd });
            } else if c.gal {
                // one I/NAV symbol per 4 ms dump: the data prompt, in the PLL's frame
                let _ = NAV_MSG.try_send(NavMsg::Sym { ch: i as u8, gen: c.gen, k: c.front.k(), soft: cor.ipd });
            } else if let Some(b) = o.bit {
                let _ = NAV_MSG.try_send(NavMsg::Bit { ch: i as u8, gen: c.gen, k: b.k, soft: b.soft });
            }
            c.dop_sum += trk.doppler;
            c.dop_n += 1;
            if c.gal {
                // the pilot's secondary code flips I_P's sign by design, so Galileo checks
                // the pattern of flips instead (nav::galileo::LockCheck)
                match c.gcheck.push(c.front.k(), cor.ip) {
                    Some(nav::galileo::Lock::False) => false_lock = true,
                    Some(nav::galileo::Lock::Good) => c.fl_try = 0,
                    _ => {}
                }
            } else if !c.bds {
                false_lock = o.false_lock && c.front.cn0 >= FL_MIN_CN0;
            }
            c.cn0_n += 1;
            if c.cn0_n % if c.bds { BDS_LOST_WINDOW } else if c.gal { GAL_LOST_WINDOW } else { 1000 } == 0 {
                let weak = !(c.front.cn0 >= if c.bds { LOST_CN0_BDS } else if c.gal { LOST_CN0_GAL } else { LOST_CN0 });
                c.low = if weak { c.low + 1 } else { 0 };
                if c.fl_try > 0 {
                    if weak { false_lock = true; }                     // that guess lost the signal
                    else if c.front.bit_synced() || c.bds { c.fl_try = 0; }   // recovered
                } else if c.bds && weak {
                    false_lock = true;                                 // weak: maybe 50 Hz off (see FL_SHIFT_HZ_BDS)
                }
                lost = auto.on && c.low >= LOST_SECS;
            }
        }

        nco_mask |= 1 << i;
        nco[2 + 8 * i..6 + 8 * i].copy_from_slice(&fpga::fword(trk.code_hz()).to_le_bytes());
        nco[6 + 8 * i..10 + 8 * i].copy_from_slice(&fpga::fword(trk.carr_hz()).to_le_bytes());

        // false lock: the PLL sits 500 Hz (GPS) / 125 Hz (Galileo) off. Try +, then -,
        // from where it locked.
        if false_lock {
            if c.fl_try == 0 { c.fl_f0 = trk.doppler; }
            c.fl_try += 1;
            let shift = if c.bds { FL_SHIFT_HZ_BDS } else if c.gal { FL_SHIFT_HZ_GAL } else { FL_SHIFT_HZ };
            if c.bds {
                // $PGNSS,BFL,<prn>,<try>,<Hz where it locked>,<C/N0 read>
                usb::send(&nav::nmea::sentence(format_args!("PGNSS,BFL,{},{},{:.0},{:.0}",
                    c.prn, c.fl_try, c.fl_f0, if c.front.cn0.is_finite() { c.front.cn0 } else { 0.0 })));
            } else if c.gal {
                usb::send(&nav::nmea::sentence(format_args!("PGNSS,GFL,{},{},{:.0}", c.prn, c.fl_try, c.fl_f0)));
            }
            if c.bds {
                match BDS_FL_SEQ.get(c.fl_try as usize - 1) {
                    Some(d) => trk.restart_carrier(c.fl_f0 + d),
                    None => {
                        trk.restart_carrier(c.fl_f0);
                        c.fl_try = 0;
                        lost |= auto.on;
                    }
                }
            } else {
                match c.fl_try {
                    1 => trk.restart_carrier(c.fl_f0 + shift),
                    2 => trk.restart_carrier(c.fl_f0 - shift),
                    _ => {
                        trk.restart_carrier(c.fl_f0);
                        c.fl_try = 0;
                        lost |= auto.on;
                    }
                }
            }
            if c.nav_on { let _ = NAV_MSG.try_send(NavMsg::Stop { ch: i as u8 }); }
            c.nav_on = false;
        }
        if lost {
            if c.bds { auto.bds_retry[c.prn as usize] = Some(Instant::now() + RETRY_AFTER); }
            else if c.gal { auto.gal_retry[c.prn as usize] = Some(Instant::now() + RETRY_AFTER); }
            else { auto.retry_after[c.prn as usize] = Some(Instant::now() + RETRY_AFTER); }
            c.stop(i);
            continue;
        }

        if !auto.on {
            let t = Instant::now();
            push_stream(i as u8, &mut c.stream, &raw);
            tm.out = tm.out.max(t.elapsed().as_micros());
            c.tick += 1;
            if c.tick % 100 == 0 {
                send_status_line(i as u8, &cor, c.trk.as_ref());
            }
        }
    }
    if nco_mask != 0 {
        let last = 15 - nco_mask.leading_zeros() as usize;   // up to the highest channel that changed
        nco[..2].copy_from_slice(&nco_mask.to_le_bytes());
        let t = Instant::now();
        let _ = fpga.write_all_nco(&nco[..2 + 8 * (last + 1)]).await;
        tm.wr = tm.wr.max(t.elapsed().as_micros());
    }

    // timing report every 1000 passes (manual mode)
    tm.pass = tm.pass.max(pass_t.elapsed().as_micros());
    tm.passes += 1;
    if tm.passes % 1000 == 0 {
        if auto.on {
            // every 10 s: $PGNSS,LOOP,<worst pass us>,<worst burst read>,<worst NCO write>,<dropped lines>
            if tm.passes % 10_000 == 0 {
                usb::send(&nav::nmea::sentence(format_args!("PGNSS,LOOP,{},{},{},{},{}",
                    tm.pass, tm.rd, tm.wr, usb::take_dropped(), crate::diag::stack_free())));
            }
        } else {
            let (errs, cleared) = usb::take_errors();
            let mut l: String<160> = String::new();
            let _ = write!(l, "loop: pass max {} us | read all {} nco all {} | per ch: upd {} out {} us | dropped {} usb_err {} cleared {}\r\n",
                           tm.pass, tm.rd, tm.wr, tm.upd, tm.out, usb::take_dropped(), errs, cleared);
            usb::send(&l);
        }
        if !auto.on || tm.passes % 10_000 == 0 {
            *tm = Timing { passes: tm.passes, ..Timing::default() };
        }
    }
}

/// A new measurement-latch tick: to the nav task (and as a "meas:" line in manual mode).
fn meas_tick(m: &[u8; MEAS_BYTES], cb: Option<&[u8; CARR_BYTES]>, chans: &mut [Chan; NCH], auto: &mut Auto, tick_id: u32) {
    if !auto.on { send_meas_line(m); }
    let mut pos = [0f64; NCH];
    for (i, p) in pos.iter_mut().enumerate() {
        let b = &m[1 + 5 * i..6 + 5 * i];
        *p = u16::from_le_bytes([b[0], b[1]]) as f64 + u16::from_le_bytes([b[2], b[3]]) as f64 / 65536.0;
    }
    auto.latch = Some(Latch { tick_id, pos, at: Instant::now() });
    auto.last_tick_byte = Some(m[0]);
    let mut ep = MeasEpoch { ch: [None; NCH], tick_id };
    for (i, c) in chans.iter_mut().enumerate() {
        if !c.nav_on { continue; }
        let b = &m[1 + 5 * i..6 + 5 * i];
        let (carr, carr_ticks) = carrier_tick(c, cb.map(|cb| &cb[1 + 5 * i..6 + 5 * i]), tick_id);
        if let Some(k) = c.front.tick_k(b[4]) {
            ep.ch[i] = Some(MeasCh {
                gen: c.gen, k,
                chip: u16::from_le_bytes([b[0], b[1]]),
                phase: u16::from_le_bytes([b[2], b[3]]),
                doppler: if c.dop_n > 0 { c.dop_sum / c.dop_n as f64 } else { f64::NAN },
                cn0: c.front.cn0,
                carr, carr_ticks,
            });
        }
        c.dop_sum = 0.0;
        c.dop_n = 0;
    }
    let _ = MEAS.try_send(ep);
}

/// Carry channel `c`'s carrier count on by one latch reading (`b`: cycles u24 LE, fraction
/// u16 LE). Returns (Doppler cycles since the count started, ticks it has run), or NaN.
fn carrier_tick(c: &mut Chan, b: Option<&[u8]>, tick_id: u32) -> (f64, u32) {
    let locked = c.trk.as_ref().filter(|t| t.in_pll() && t.lock > CARR_LOCK_MIN);
    let (Some(t), Some(b)) = (locked, b) else { c.carr = None; return (f64::NAN, 0) };
    let cyc = u32::from_le_bytes([b[0], b[1], b[2], 0]);
    let frac = u16::from_le_bytes([b[3], b[4]]);
    let start = CarrAcc { gen: c.gen, tick_id, cyc, frac, acc: 0.0, ticks: 0 };
    let next = match c.carr.filter(|a| a.gen == c.gen) {
        Some(a) => {
            let n = tick_id.wrapping_sub(a.tick_id);
            // 2^24 cycles = 41 ticks of IF: bridge a missed reading or two, no more
            if n == 0 || n > 20 { start } else {
                let d = (cyc.wrapping_sub(a.cyc) & 0xFF_FFFF) as f64
                      + (frac as f64 - a.frac as f64) / 65536.0 - IF_CYCLES_PER_TICK * n as f64;
                if libm::fabs(d - t.doppler * 0.1 * n as f64) > CARR_MAX_ERR_CYC * n as f64 { start }
                else { CarrAcc { tick_id, cyc, frac, acc: a.acc + d, ticks: a.ticks + n, ..a } }
            }
        }
        None => start,
    };
    c.carr = Some(next);
    (next.acc, next.ticks)
}

/// The channel manager (auto mode), run after every pass / idle wake-up.
///
/// GPS: acquisition candidates -> code search -> tracking, strongest first.
/// Galileo (when enabled and a channel is free at capture time): the capture comes with a
/// reference channel (`GalRef`); each Galileo satellite the nav task finds in it gets a
/// free channel, which is loaded with that satellite's codes, released, lined up from the
/// reference's latch reading (`gal_align`), window-searched and tracked. GPS candidates
/// have first call on free channels.
async fn manage(fpga: &mut Fpga, chans: &mut [Chan; NCH], auto: &mut Auto, busy: bool) {
    let now = Instant::now();
    let gal_on = GAL_ENABLE.load(core::sync::atomic::Ordering::Relaxed);
    let bds_on = BDS_ENABLE.load(core::sync::atomic::Ordering::Relaxed);

    // satellites from the running acquisition, kept strongest first
    while let Ok(cd) = ACQ_FOUND.try_receive() {
        if in_use(chans, cd.prn, false) { continue; }
        let at = auto.cands.iter().position(|c| c.ratio < cd.ratio).unwrap_or(auto.cands.len());
        let _ = auto.cands.insert(at, cd);
        auto.cands_at = Some(now);
    }
    while let Ok(gc) = GAL_FOUND.try_receive() {
        if in_use(chans, gc.prn, true) || auto.gref.is_none_or(|r| r.id != gc.capture) { continue; }
        let at = auto.gcands.iter().position(|c| c.ratio < gc.ratio).unwrap_or(auto.gcands.len());
        let _ = auto.gcands.insert(at, gc);
    }
    // BeiDou satellites found in a capture: placed on the latch grid by the capture's time
    // stamp, they line up exactly like an aiding prediction. At the capture start the
    // signal's code was at chip -code_phase; at the tick before it, rate x (samples / fs)
    // chips earlier.
    while let Ok(h) = BDS_HINT.try_receive() {
        if in_use_bds(chans, h.prn) { continue; }
        if let Some(q) = auto.bds_hints.iter_mut().find(|q| q.prn == h.prn) { *q = h; }
        else if auto.bds_hints.push(h).is_err() {
            // full: the oldest goes
            auto.bds_hints.remove(0);
            let _ = auto.bds_hints.push(h);
        }
    }
    // hints too old to recheck narrowly (the next full search will see them again)
    auto.bds_hints.retain(|h| now - h.at < BDS_HINT_MAX_AGE && !in_use_bds(chans, h.prn));
    while let Ok(b) = BDS_FOUND.try_receive() {
        let Some(&(_, tick, div)) = auto.caps.iter().find(|c| c.0 == b.capture) else { continue };
        if in_use_bds(chans, b.prn) { continue; }
        let rate = CHIPS_PER_S * (1.0 + b.doppler as f64 / L1_HZ);
        let x = -(b.code_phase as f64) - rate * div as f64 / 16.368e6;
        let pos_chips = x - libm::floor(x / 10230.0) * 10230.0;
        let p = nav::receiver::Pred { bds: true, gal: false, prn: b.prn, doppler: b.doppler as f64, pos_chips,
                                      tick_id: tick, el_deg: -1.0 };
        if let Some(q) = auto.preds.iter_mut().find(|q| q.bds && q.prn == b.prn) { *q = p; }
        else { let _ = auto.preds.push(p); }
    }
    while let Ok(p) = PRED.try_receive() {
        if let Some(q) = auto.preds.iter_mut().find(|q| q.gal == p.gal && q.bds == p.bds && q.prn == p.prn) { *q = p; }
        else { let _ = auto.preds.push(p); }
    }
    if let Some(l) = auto.latch {
        auto.preds.retain(|p| l.tick_id.wrapping_sub(p.tick_id) < PRED_MAX_AGE_TICKS);
    }
    if let Some(id) = GAL_DONE.try_take() {
        if let Some(r) = auto.gref.as_mut() { if r.id == id { r.done = true; } }
    }
    let acq_running = matches!(auto.cap, Cap::Waiting(_));
    if ACQ_DONE.try_take().is_some() {
        auto.cap = Cap::Idle;
    }
    if auto.cands_at.is_some_and(|t| now - t > CAND_MAX_AGE) {
        auto.cands.clear();
        auto.cands_at = None;
    }

    // aiding first: predicted satellites go straight to a short window search. Higher
    // satellites first; GPS and Galileo alike (whichever system gave the fix).
    if auto.latch.is_some() {
        for i in 0..NCH {
            if !chans[i].idle() { continue; }
            let pick = auto.preds.iter().enumerate()
                .filter(|(_, p)| if p.bds { !in_use_bds(chans, p.prn) } else { !in_use(chans, p.prn, p.gal) })
                .filter(|(_, p)| {
                    let retry = if p.bds { auto.bds_retry.get(p.prn as usize).copied().flatten() }
                                else if p.gal { auto.gal_retry.get(p.prn as usize).copied().flatten() }
                                else { auto.retry_after.get(p.prn as usize).copied().flatten() };
                    retry.is_none_or(|t| now >= t) && (!p.gal || gal_on) && (!p.bds || bds_on)
                })
                .max_by(|a, b| a.1.el_deg.partial_cmp(&b.1.el_deg).unwrap_or(core::cmp::Ordering::Equal))
                .map(|(j, _)| j);
            let Some(j) = pick else { break };
            let p = auto.preds.remove(j);
            let c = &mut chans[i];
            c.prn = p.prn;
            c.doppler = p.doppler;
            c.gal = p.gal;
            c.bds = p.bds;
            let mem = p.gal || p.bds;
            let _ = fpga.select(i as u8).await;
            // Galileo / BeiDou: held in reset while the codes load; GPS: released at once
            let _ = fpga.set_channel_b(p.prn, p.doppler, mem, p.gal, p.bds).await;
            c.galign = Some(Align {
                gal: p.gal, bds: p.bds, prn: p.prn, doppler: p.doppler,
                src: Src::Pred { pos_chips: p.pos_chips, tick_id: p.tick_id },
                load_word: if mem { 0 } else { BDS_WORDS },
                released_tick: if mem { None } else { auto.latch.map(|l| l.tick_id) },
            });
        }
    }

    // free channels take the strongest GPS candidates not already in use
    for i in 0..NCH {
        if !chans[i].idle() { continue; }
        let pick = auto.cands.iter().position(|cd| {
            !in_use(chans, cd.prn, false) && auto.retry_after[cd.prn as usize].is_none_or(|t| now >= t)
                && (!acq_running || cd.ratio >= EARLY_RATIO)
        });
        let Some(j) = pick else { break };
        let cd = auto.cands.remove(j);
        let c = &mut chans[i];
        c.prn = cd.prn;
        c.doppler = cd.doppler as f64;
        c.gal = false;
        c.bds = false;
        let _ = fpga.select(i as u8).await;
        let _ = fpga.set_channel(cd.prn, c.doppler, false, false).await;
        c.search = Some(Search::new());
    }

    // ...then Galileo candidates, while their capture's reference is still running
    if let Some(r) = auto.gref {
        for i in 0..NCH {
            if !chans[i].idle() { continue; }
            let pick = auto.gcands.iter().position(|g| {
                g.capture == r.id && !in_use(chans, g.prn, true)
                    && auto.gal_retry.get(g.prn as usize).is_some_and(|t| t.is_none_or(|t| now >= t))
            });
            let Some(j) = pick else { break };
            let g = auto.gcands.remove(j);
            let c = &mut chans[i];
            c.prn = g.prn;
            c.doppler = g.doppler as f64;
            c.gal = true;
            c.bds = false;
            let _ = fpga.select(i as u8).await;
            let _ = fpga.set_channel(g.prn, c.doppler, true, true).await;   // held in reset to load
            c.galign = Some(Align { gal: true, bds: false, prn: g.prn, doppler: g.doppler as f64,
                                    src: Src::Capture { code_phase: g.code_phase }, load_word: 0, released_tick: None });
        }
    }

    // channels being lined up: one step each per call
    for i in 0..NCH {
        if chans[i].galign.is_none() { continue; }
        align(fpga, chans, auto, i).await;
    }

    // the reference is no longer needed once its capture is searched and lined up
    if let Some(r) = auto.gref {
        let aligning = chans.iter().any(|c| matches!(c.galign, Some(Align { src: Src::Capture { .. }, .. })));
        let pending = auto.gcands.iter().any(|g| g.capture == r.id);
        if (r.done && !aligning && !pending) || now - r.t_cap > GAL_REF_MAX_AGE {
            chans[r.ch].gref = false;
            auto.gref = None;
            auto.gcands.retain(|g| g.capture != r.id);
        }
    }

    // capture -> acquisition when channels are free and nothing is left to try
    let mut next: Option<Cap> = None;
    match &mut auto.cap {
        Cap::Idle => {
            let free = chans.iter().position(|c| c.idle());
            let due = auto.last_acq.is_none_or(|t| now - t >= REACQ_AFTER);
            // BeiDou recheck first: hinted satellites, in a fresh capture, while the hints
            // are young (needs a latch tick to time-stamp the capture). While one is wanted no
            // ordinary capture starts: nav says ACQ_DONE after the GPS stage but holds the
            // buffer through the minutes-long Galileo/BeiDou stages, and an ordinary capture
            // kept retrying meanwhile always took the buffer the moment it was freed - so the
            // recheck never ran and the hints expired.
            let recheck = bds_on && !auto.bds_hints.is_empty() && auto.latch.is_some() && free.is_some();
            if recheck {
                if CAPTURE.is_free() && fpga.capture_start().await.is_ok() {
                    next = Some(Cap::Started(now, 0, true));
                }
            } else if let (Some(rch), true, true) = (free, auto.cands.is_empty(), due) {
                // with Galileo: the free channel becomes the capture's timing reference
                // (exactly 1.023 Mchip/s, released just before the capture starts)
                let mut started = false;
                let mut gal = 0;
                if gal_on && auto.gref.is_none() && auto.gcands.is_empty() {
                    let _ = fpga.select(rch as u8).await;
                    if fpga.set_channel(0, 0.0, true, true).await.is_ok() {
                        if let Ok(delta) = fpga.release_then_capture(rch as u8, 0, true) {
                            let id = auto.next_id;
                            auto.next_id = auto.next_id.wrapping_add(1).max(1);
                            chans[rch].gref = true;
                            chans[rch].gal = true;
                            chans[rch].prn = 0;
                            auto.gref = Some(GalRef { ch: rch, id, delta, t_cap: now, done: false });
                            started = true;
                            gal = id;
                        }
                    }
                }
                if !started { started = fpga.capture_start().await.is_ok(); }
                if started {
                    next = Some(Cap::Started(now, gal, false));
                    auto.last_acq = Some(now);
                }
            }
        }
        Cap::Started(t0, _, recheck) if !*recheck && bds_on && !auto.bds_hints.is_empty() => {
            // an ordinary capture started before the hints came, still waiting for the
            // buffer: give way to the recheck (else it takes the buffer the moment it's free)
            next = Some(Cap::Idle);
            if let Some(r) = auto.gref {
                if !r.done && r.t_cap == *t0 {
                    chans[r.ch].gref = false;
                    auto.gref = None;
                }
            }
        }
        Cap::Started(t0, gal, recheck) => {
            match fpga.capture_busy().await {
                Ok(false) => {
                    // (None: nav still holds the previous capture; try again next time)
                    if let Some(buf) = CAPTURE.begin_fill() {
                        // where the capture started on the latch grid (BeiDou lines up by it)
                        let stamp = match (fpga.read_captime().await, auto.latch, auto.last_tick_byte) {
                            (Ok((tick, div)), Some(l), Some(lb)) =>
                                Some((l.tick_id.wrapping_add((tick.wrapping_sub(lb) as i8) as i32 as u32), div)),
                            _ => None,
                        };
                        next = Some(Cap::Reading { buf, off: 0, gal: *gal, stamp, recheck: *recheck });
                    }
                }
                _ if now - *t0 > Duration::from_millis(200) => {
                    next = Some(Cap::Idle);
                    // that capture never reached the nav task: its Galileo reference is no use
                    if let Some(r) = auto.gref {
                        if !r.done && r.t_cap == *t0 {
                            chans[r.ch].gref = false;
                            auto.gref = None;
                        }
                    }
                }
                _ => {}
            }
        }
        Cap::Reading { buf, off, gal, stamp, recheck } => {
            let n = if busy { CAP_CHUNK_BUSY } else { CAP_CHUNK_IDLE };
            let end = (*off + n).min(CAPTURE_BYTES);
            if fpga.capture_read(&mut buf[*off..end]).await.is_ok() {
                *off = end;
            }
            if *off == CAPTURE_BYTES {
                let (mut exclude, mut gal_exclude, mut bds_exclude) = (0u32, 0u64, 0u64);
                for c in chans.iter().filter(|c| !c.idle() && !c.gref) {
                    if c.bds { bds_exclude |= 1 << c.prn; }
                    else if c.gal { gal_exclude |= 1 << c.prn; }
                    else if (1..=32).contains(&c.prn) { exclude |= 1 << (c.prn - 1); }
                }
                // a reference started with this capture (and still running): search Galileo too
                let gal_id = if auto.gref.is_some_and(|r| r.id == *gal && !r.done) { *gal } else { 0 };
                // time-stamped: search BeiDou too
                let bds_id = match (*stamp, BDS_ENABLE.load(core::sync::atomic::Ordering::Relaxed)) {
                    (Some((tick, div)), true) => {
                        let id = auto.next_id;
                        auto.next_id = auto.next_id.wrapping_add(1).max(1);
                        if auto.caps.is_full() { auto.caps.remove(0); }
                        let _ = auto.caps.push((id, tick, div));
                        id
                    }
                    _ => 0,
                };
                if *recheck {
                    if bds_id == 0 {
                        // no time stamp: no use; try again with the next capture
                        CAPTURE.abandon_fill();
                        next = Some(Cap::Idle);
                    } else {
                        for h in auto.bds_hints.iter() { let _ = BDS_RECHECK.try_send(*h); }
                        auto.bds_hints.clear();
                        CAPTURE.finish_fill(0, 0, 0, bds_exclude, bds_id, true);
                        next = Some(Cap::Waiting(now));
                    }
                } else {
                    CAPTURE.finish_fill(exclude, gal_exclude, gal_id, bds_exclude, bds_id, false);
                    next = Some(Cap::Waiting(now));
                }
            }
        }
        Cap::Waiting(t0) => {
            if now - *t0 > Duration::from_secs(180) { next = Some(Cap::Idle); }   // nav never answered
        }
    }
    if let Some(n) = next { auto.cap = n; }
}

/// One step of lining up channel `i` (see `Align`):
///   1. Galileo: load the satellite's codes into the channel's memory, one SPI frame per call
///   2. release the channel (Doppler-aided code rate, so it then keeps pace with the signal)
///   3. at the first latch tick after that, work out where the signal's code is now:
///      - Src::Capture (Galileo acquisition): at the capture start the signal was at chip
///        -tau0 (tau0 = acquisition code phase); since then the reference has advanced
///        (p_ref - 1.023e6 x delta) chips (mod 4092) - the time elapsed x 1.023e6 exactly -
///        and the signal that plus its code Doppler (fd / L1 x 1.023e6 chips/s x elapsed s,
///        which only needs elapsed roughly)
///      - Src::Pred (aiding): the predicted position at its tick, plus the signal's code rate
///        x the ticks since (0.1 s each)
///      the early replica should sit the prompt lag ahead of it (GPS 1/2 chip, Galileo 1/8);
///      delay the channel by the difference less the window, then window-search.
async fn align(fpga: &mut Fpga, chans: &mut [Chan; NCH], auto: &mut Auto, i: usize) {
    let gref = auto.gref;
    let c = &mut chans[i];
    let Some(a) = c.galign.as_mut() else { return };
    if matches!(a.src, Src::Capture { .. }) && gref.is_none() { c.stop(i); return; }
    if a.gal && a.load_word < 512 {
        let image = nav::galileo::code_image(a.prn);
        let chunk = Fpga::CODE_CHUNK.min(1024 - 2 * a.load_word as usize);
        let _ = fpga.select(i as u8).await;
        let start = 2 * a.load_word as usize;
        if fpga.load_code(a.load_word, &image[start..start + chunk]).await.is_ok() {
            a.load_word += (chunk / 2) as u16;
        }
        return;
    }
    if a.bds && a.load_word < BDS_WORDS {
        // BeiDou: the image is built chunk by chunk from the Weil codes
        let chunk = Fpga::CODE_CHUNK.min(2 * (BDS_WORDS - a.load_word) as usize);
        let mut b = [0u8; Fpga::CODE_CHUNK];
        nav::bds::image_bytes(a.prn, a.load_word as usize, &mut b[..chunk]);
        let _ = fpga.select(i as u8).await;
        if fpga.load_code(a.load_word, &b[..chunk]).await.is_ok() {
            a.load_word += (chunk / 2) as u16;
        }
        return;
    }
    let Some(latch) = auto.latch else { return };
    let Some(rel) = a.released_tick else {
        let _ = fpga.select(i as u8).await;
        if fpga.set_channel_b(a.prn, a.doppler, false, a.gal, a.bds).await.is_ok() {
            a.released_tick = Some(latch.tick_id);
        }
        return;
    };
    // a tick at least two on from the one known at release was latched after it
    if latch.tick_id.wrapping_sub(rel) < 2 { return; }
    let (m, lag) = if a.bds { (10230.0, 0.125) } else if a.gal { (4092.0, 0.125) } else { (1023.0, 0.5) };
    let wrap = |x: f64| x - libm::floor(x / m) * m;
    let rate = CHIPS_PER_S * (1.0 + a.doppler / L1_HZ);       // the signal's chips per second
    let (s_now, win, min_ratio) = match a.src {
        Src::Capture { code_phase } => {
            let r = gref.unwrap();
            let elapsed = (latch.at - r.t_cap).as_micros() as f64 * 1e-6 - 0.025;   // tick ~25 ms before read
            let s_cap = wrap(-(code_phase as f64));
            let ref_moved = latch.pos[r.ch] - CHIPS_PER_S * r.delta;
            (s_cap + ref_moved + a.doppler / L1_HZ * CHIPS_PER_S * elapsed, GAL_WIN, GAL_MIN_RATIO)
        }
        Src::Pred { pos_chips, tick_id } => {
            let dt = latch.tick_id.wrapping_sub(tick_id) as f64 * 0.1;
            (pos_chips + rate * dt, if a.gal || a.bds { AID_WIN_GAL } else { AID_WIN_GPS },
             if a.bds { BDS_MIN_RATIO } else { AID_MIN_RATIO })
        }
    };
    let early_want = s_now + lag;
    let delay = wrap(latch.pos[i] - early_want - win);
    let period = if a.bds { BDS_PERIOD_SAMPLES } else if a.gal { GAL_PERIOD_SAMPLES } else { 16368 };
    let first = libm::round(delay * 16.0) as u32 % period;
    let (gal, bds) = (a.gal, a.bds);
    c.galign = None;
    c.search = Some(Search::window(first, gal, bds, win, min_ratio));
}

async fn dump_capture(fpga: &mut Fpga) {
    match fpga.capture().await {
        Ok(()) => {
            usb::send_wait("capture: begin\r\n").await;
            for _ in 0..fpga::CAPTURE_BYTES / 16 {
                let mut chunk = [0u8; 16];
                let _ = fpga.capture_read(&mut chunk).await;
                let mut line: String<40> = String::new();
                for b in chunk {
                    let _ = write!(line, "{:02x}", b);
                }
                let _ = line.push_str("\r\n");
                usb::send_wait(&line).await;
            }
            usb::send_wait("capture: end\r\n").await;
        }
        Err(_) => usb::send_wait("capture: failed\r\n").await,
    }
}

const HEX: &[u8; 16] = b"0123456789abcdef";

/// Add one dump's prompt (I_P, Q_P, dump count: bytes 6..12 and 18 of the results) to a
/// channel's stream buffer; every 10 dumps, send them as one "P<ch> <hex>" line.
fn push_stream(ch: u8, stream: &mut heapless::Vec<u8, STREAM_BYTES>, raw: &[u8; fpga::RESULTS_BYTES]) {
    let _ = stream.extend_from_slice(&raw[6..12]);
    let _ = stream.push(raw[18]);
    if !stream.is_full() {
        return;
    }
    let mut line = [0u8; 3 + 2 * STREAM_BYTES + 2];       // "P<ch> " + hex + "\r\n"
    line[0] = b'P';
    line[1] = b'0' + ch;
    line[2] = b' ';
    for (k, &b) in stream.iter().enumerate() {
        line[3 + 2 * k] = HEX[(b >> 4) as usize];
        line[4 + 2 * k] = HEX[(b & 0xF) as usize];
    }
    let n = line.len();
    line[n - 2] = b'\r';
    line[n - 1] = b'\n';
    usb::send_bytes(&line);
    stream.clear();
}

/// The human-readable 10 Hz line: "E i,q  P i,q  L i,q  d=n" (+ DLL state when tracking).
fn send_status_line(ch: u8, c: &Correlators, trk: Option<&Tracker>) {
    let mut l: String<160> = String::new();
    let _ = write!(l, "c{} E {:7},{:7}  P {:7},{:7}  L {:7},{:7}  d={}",
                   ch, c.ie, c.qe, c.ip, c.qp, c.il, c.ql, c.dumps);
    if let Some(t) = trk {
        let _ = write!(l, "  dll={:+.3} corr={:+.4}", t.disc, t.code_corr);
        if t.carrier_loop {
            let _ = write!(l, " f={:+.2} lock={:+.2}", t.doppler, t.lock);
        }
    }
    let _ = l.push_str("\r\n");
    usb::send(&l);
}

/// "meas: <tick> <chip> <phase> <dumps> ..." one triple per channel, in channel order.
fn send_meas_line(m: &[u8; MEAS_BYTES]) {
    let mut l: String<160> = String::new();
    let _ = write!(l, "meas: {}", m[0]);
    for ch in 0..NCH {
        let b = &m[1 + 5 * ch..6 + 5 * ch];
        let chip = u16::from_le_bytes([b[0], b[1]]);
        let phase = u16::from_le_bytes([b[2], b[3]]);
        let _ = write!(l, " {} {} {}", chip, phase, b[4]);
    }
    let _ = l.push_str("\r\n");
    usb::send(&l);
}
