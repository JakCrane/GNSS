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

pub const NCH: usize = 8;      // must match the bitstream ("nch:" on connect)
const _: () = assert!(NCH <= fpga::MAX_CH && NCH == nav::consts::NCH);
const MEAS_BYTES: usize = 1 + 5 * NCH;   // must match regs.sv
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
const CAP_CHUNK_BUSY: usize = 64;                // capture bytes read per pass while tracking
const CAP_CHUNK_IDLE: usize = 128;

/// The FPGA driver crosses to the high-priority executor once, at start-up.
pub struct SendFpga(pub Fpga);
unsafe impl Send for SendFpga {}

/// Boot report lines, printed whenever a terminal opens the port.
pub struct Banner {
    pub flash: &'static str,
    pub boot: &'static str,
    pub rf: &'static str,
}

struct Search {
    k: u16,              // current step (0 = not started)
    slewed_at: u8,       // channel's dump count just after the last slew
    last: Option<u8>,    // dump count last looked at
    n: u8,               // dumps summed so far in this step
    p: u64,              // |P|^2 summed in this step
    best: (u16, u64),    // strongest step and its power
    total: u64,          // sum over all steps (for the mean)
}

impl Search {
    fn new() -> Self {
        Self { k: 0, slewed_at: 0, last: None, n: 0, p: 0, best: (0, 0), total: 0 }
    }

    /// Feed the channel's latest results. Returns Some((samples, done)) when the caller must
    /// slew the code by `samples` (and, unless done, set `slewed_at` from the dump count).
    fn step(&mut self, c: &Correlators) -> Option<(u16, bool)> {
        if self.k == 0 {
            self.k = 1;
            return Some((SEARCH_STEP, false));
        }
        if self.last == Some(c.dumps) { return None; }
        self.last = Some(c.dumps);
        if c.dumps.wrapping_sub(self.slewed_at) < 2 { return None; }   // straddled the slew
        self.p += (c.ip as i64 * c.ip as i64 + c.qp as i64 * c.qp as i64) as u64;
        self.n += 1;
        if self.n < SEARCH_DWELL { return None; }
        self.total += self.p;
        if self.p > self.best.1 { self.best = (self.k, self.p); }
        self.p = 0;
        self.n = 0;
        if self.k == SEARCH_N {
            // a full period round, back to the start: slew on to the best step
            return Some((self.best.0 * SEARCH_STEP, true));
        }
        self.k += 1;
        Some((SEARCH_STEP, false))
    }

    /// (best step, peak power, mean power)
    fn result(&self) -> (u16, u64, u64) {
        (self.best.0, self.best.1, self.total / SEARCH_N as u64)
    }
}

/// Everything kept per FPGA channel.
struct Chan {
    prn: u8,
    doppler: f64,
    trk: Option<Tracker>,
    search: Option<Search>,
    last_dump: Option<u8>,       // dump count last fed to the tracker
    // nav side (once the PLL runs)
    front: Front,
    gen: u32,
    nav_on: bool,
    dop_sum: f64,
    dop_n: u32,
    cn0_n: u32,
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
            prn: 0, doppler: 0.0, trk: None, search: None, last_dump: None,
            front: Front::new(), gen: 0, nav_on: false, dop_sum: 0.0, dop_n: 0, cn0_n: 0,
            low: 0, fl_try: 0, fl_f0: 0.0, stream: heapless::Vec::new(), tick: 0,
        }
    }
    fn idle(&self) -> bool { self.trk.is_none() && self.search.is_none() }

    /// Stop tracking / searching (the FPGA channel keeps running open loop).
    fn stop(&mut self, ch: usize) {
        self.trk = None;
        self.search = None;
        self.nav_stop(ch);
    }
    fn nav_stop(&mut self, ch: usize) {
        if self.nav_on {
            let _ = NAV_MSG.try_send(NavMsg::Stop { ch: ch as u8 });
        }
        self.nav_on = false;
    }
    fn start_tracking(&mut self, doppler: f64, pll: bool, csign: f64) {
        let mut t = Tracker::new(doppler, pll);
        t.csign = csign;
        self.trk = Some(t);
        self.search = None;
        self.stream.clear();
        self.tick = 0;
        self.low = 0;
        self.fl_try = 0;
    }
}

enum Cap {
    Idle,
    Started(Instant),
    Reading { buf: &'static mut [u8; CAPTURE_BYTES], off: usize },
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
}

impl Auto {
    fn new(on: bool) -> Self {
        Self { on, cands: Candidates::new(), cands_at: None, cap: Cap::Idle, last_acq: None, retry_after: [None; 33], force: 0 }
    }
    fn capturing(&self) -> bool { matches!(self.cap, Cap::Started(_) | Cap::Reading { .. }) }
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

fn in_use(chans: &[Chan; NCH], prn: u8) -> bool {
    chans.iter().any(|c| c.prn == prn && !c.idle())
}

#[embassy_executor::task]
pub async fn run(fpga: SendFpga, banner: Banner) -> ! {
    let mut fpga = fpga.0;
    let mut chans: [Chan; NCH] = core::array::from_fn(|_| Chan::new());
    let mut csign: f64 = 1.0;
    let mut tm = Timing::default();
    let mut next_meas = Instant::now();
    let mut last_tick: Option<u8> = None;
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
                            last_tick = Some(m[0]);
                            meas_tick(&m, &mut chans, auto.on);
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
            let _ = fpga.select(ch).await;
            let _ = fpga.set_channel(prn, doppler, false).await;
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
        c.search = None;
        if auto.on {
            if ratio >= SEARCH_MIN_RATIO || auto.force & (1 << c.prn) != 0 {
                c.start_tracking(c.doppler, true, csign);
                c.last_dump = Some(cor.dumps);   // start from the next (post-slew) dump
            } else {
                auto.retry_after[c.prn as usize] = Some(Instant::now() + RETRY_AFTER);
            }
        } else {
            let mut l: String<96> = String::new();
            let _ = write!(l, "search: n={} step {} peak {} mean {} ratio {:.1}\r\n", i, k, peak, mean, ratio);
            usb::send_wait(&l).await;
        }
    }

    // tracking loops
    let mut nco = [0u8; 1 + 8 * NCH];        // [mask, code/carr words per channel]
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

        // nav side: from the moment the PLL runs
        let mut false_lock = false;
        let mut lost = false;
        if trk.in_pll() {
            if !c.nav_on {
                c.front = Front::new();
                c.gen = c.gen.wrapping_add(1);
                c.nav_on = true;
                c.cn0_n = 0;
                c.low = 0;
                c.dop_sum = 0.0;
                c.dop_n = 0;
                let _ = NAV_MSG.try_send(NavMsg::Start { ch: i as u8, prn: c.prn, gen: c.gen });
            }
            let o = c.front.push(cor.dumps, cor.ip, cor.qp);
            if let Some(b) = o.bit {
                let _ = NAV_MSG.try_send(NavMsg::Bit { ch: i as u8, gen: c.gen, k: b.k, soft: b.soft });
            }
            c.dop_sum += trk.doppler;
            c.dop_n += 1;
            false_lock = o.false_lock && c.front.cn0 >= FL_MIN_CN0;
            c.cn0_n += 1;
            if c.cn0_n % 1000 == 0 {
                let weak = !(c.front.cn0 >= LOST_CN0);
                c.low = if weak { c.low + 1 } else { 0 };
                if c.fl_try > 0 {
                    if weak { false_lock = true; }                     // that guess lost the signal
                    else if c.front.bit_synced() { c.fl_try = 0; }     // recovered
                }
                lost = auto.on && c.low >= LOST_SECS;
            }
        }

        nco[0] |= 1 << i;
        nco[1 + 8 * i..5 + 8 * i].copy_from_slice(&fpga::fword(trk.code_hz()).to_le_bytes());
        nco[5 + 8 * i..9 + 8 * i].copy_from_slice(&fpga::fword(trk.carr_hz()).to_le_bytes());

        // false lock: the PLL sits 500 Hz off. Try +500, then -500, from where it locked.
        if false_lock {
            if c.fl_try == 0 { c.fl_f0 = trk.doppler; }
            c.fl_try += 1;
            match c.fl_try {
                1 => trk.restart_carrier(c.fl_f0 + FL_SHIFT_HZ),
                2 => trk.restart_carrier(c.fl_f0 - FL_SHIFT_HZ),
                _ => {
                    trk.restart_carrier(c.fl_f0);
                    c.fl_try = 0;
                    lost |= auto.on;
                }
            }
            if c.nav_on { let _ = NAV_MSG.try_send(NavMsg::Stop { ch: i as u8 }); }
            c.nav_on = false;
        }
        if lost {
            auto.retry_after[c.prn as usize] = Some(Instant::now() + RETRY_AFTER);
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
    if nco[0] != 0 {
        let last = 7 - nco[0].leading_zeros() as usize;   // up to the highest channel that changed
        let t = Instant::now();
        let _ = fpga.write_all_nco(&nco[..1 + 8 * (last + 1)]).await;
        tm.wr = tm.wr.max(t.elapsed().as_micros());
    }

    // timing report every 1000 passes (manual mode)
    tm.pass = tm.pass.max(pass_t.elapsed().as_micros());
    tm.passes += 1;
    if tm.passes % 1000 == 0 {
        if auto.on {
            // every 10 s: $PGNSS,LOOP,<worst pass us>,<worst burst read>,<worst NCO write>,<dropped lines>
            if tm.passes % 10_000 == 0 {
                usb::send(&nav::nmea::sentence(format_args!("PGNSS,LOOP,{},{},{},{}",
                    tm.pass, tm.rd, tm.wr, usb::take_dropped())));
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
fn meas_tick(m: &[u8; MEAS_BYTES], chans: &mut [Chan; NCH], auto_on: bool) {
    if !auto_on { send_meas_line(m); }
    let mut ep = MeasEpoch { ch: [None; NCH] };
    for (i, c) in chans.iter_mut().enumerate() {
        if !c.nav_on { continue; }
        let b = &m[1 + 5 * i..6 + 5 * i];
        if let Some(k) = c.front.tick_k(b[4]) {
            ep.ch[i] = Some(MeasCh {
                gen: c.gen, k,
                chip: u16::from_le_bytes([b[0], b[1]]),
                phase: u16::from_le_bytes([b[2], b[3]]),
                doppler: if c.dop_n > 0 { c.dop_sum / c.dop_n as f64 } else { f64::NAN },
                cn0: c.front.cn0,
            });
        }
        c.dop_sum = 0.0;
        c.dop_n = 0;
    }
    let _ = MEAS.try_send(ep);
}

/// The channel manager (auto mode), run after every pass / idle wake-up.
async fn manage(fpga: &mut Fpga, chans: &mut [Chan; NCH], auto: &mut Auto, busy: bool) {
    let now = Instant::now();

    // satellites from the running acquisition, kept strongest first
    while let Ok(cd) = ACQ_FOUND.try_receive() {
        if in_use(chans, cd.prn) { continue; }
        let at = auto.cands.iter().position(|c| c.ratio < cd.ratio).unwrap_or(auto.cands.len());
        let _ = auto.cands.insert(at, cd);
        auto.cands_at = Some(now);
    }
    let acq_running = matches!(auto.cap, Cap::Waiting(_));
    if ACQ_DONE.try_take().is_some() {
        auto.cap = Cap::Idle;
    }
    if auto.cands_at.is_some_and(|t| now - t > CAND_MAX_AGE) {
        auto.cands.clear();
        auto.cands_at = None;
    }

    // free channels take the strongest candidates not already in use
    for i in 0..NCH {
        if !chans[i].idle() { continue; }
        let pick = auto.cands.iter().position(|cd| {
            !in_use(chans, cd.prn) && auto.retry_after[cd.prn as usize].is_none_or(|t| now >= t)
                && (!acq_running || cd.ratio >= EARLY_RATIO)
        });
        let Some(j) = pick else { break };
        let cd = auto.cands.remove(j);
        let c = &mut chans[i];
        c.prn = cd.prn;
        c.doppler = cd.doppler as f64;
        let _ = fpga.select(i as u8).await;
        let _ = fpga.set_channel(cd.prn, c.doppler, false).await;
        c.search = Some(Search::new());
    }

    // capture -> acquisition when channels are free and nothing is left to try
    let mut next: Option<Cap> = None;
    match &mut auto.cap {
        Cap::Idle => {
            let free = chans.iter().any(|c| c.idle());
            let due = auto.last_acq.is_none_or(|t| now - t >= REACQ_AFTER);
            if free && auto.cands.is_empty() && due && fpga.capture_start().await.is_ok() {
                next = Some(Cap::Started(now));
                auto.last_acq = Some(now);
            }
        }
        Cap::Started(t0) => {
            match fpga.capture_busy().await {
                Ok(false) => {
                    // (None: nav still holds the previous capture; try again next time)
                    if let Some(buf) = CAPTURE.begin_fill() {
                        next = Some(Cap::Reading { buf, off: 0 });
                    }
                }
                _ if now - *t0 > Duration::from_millis(200) => next = Some(Cap::Idle),
                _ => {}
            }
        }
        Cap::Reading { buf, off } => {
            let n = if busy { CAP_CHUNK_BUSY } else { CAP_CHUNK_IDLE };
            let end = (*off + n).min(CAPTURE_BYTES);
            if fpga.capture_read(&mut buf[*off..end]).await.is_ok() {
                *off = end;
            }
            if *off == CAPTURE_BYTES {
                let mut exclude = 0u32;
                for c in chans.iter().filter(|c| !c.idle()) {
                    if (1..=32).contains(&c.prn) { exclude |= 1 << (c.prn - 1); }
                }
                CAPTURE.finish_fill(exclude);
                next = Some(Cap::Waiting(now));
            }
        }
        Cap::Waiting(t0) => {
            if now - *t0 > Duration::from_secs(180) { next = Some(Cap::Idle); }   // nav never answered
        }
    }
    if let Some(n) = next { auto.cap = n; }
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
