//! The nav task: runs in thread mode (lowest priority) under the tracking task, so its
//! long computations only use time the 1 ms loops don't need.
//!
//!   - acquisition on each capture the tracking task hands over, one Doppler bin at a
//!     time with a yield in between (USB keeps going): GPS first (nav::acq), then - if the
//!     capture came with a Galileo reference channel - Galileo E1 (nav::galacq); results go
//!     back as candidates the moment each satellite is found
//!   - GPS bits -> subframes -> ephemerides; Galileo symbols -> I/NAV pages -> ephemerides
//!   - every 10th latch tick (1 Hz): a fix (GPS + Galileo), then the NMEA set
//!     ($GxGGA, $GPGSA [+$GAGSA], $GPGSV [+$GAGSV], $GxRMC, $PGNSS status) and every 10 s
//!     a $PGNSS,GAL line on Galileo decoding progress

use core::mem::ManuallyDrop;
use core::ptr::addr_of_mut;
use embassy_time::{Duration, Instant, Timer};
use nav::acq::{self, AcqBuffers, AcqResult, PrnSearch, CAPTURE_BYTES};
use nav::fft::{Fft, Fft8k};
use nav::galacq::{self, GalBuffers, GalSearch};
use nav::receiver::{GalStatus, Receiver, GAL_MAX_PRN};

use crate::shared::*;
use crate::usb;

/// A fix older than this is not reported as valid.
const FIX_STALE: Duration = Duration::from_secs(3);

/// GPS and Galileo acquisition never run at the same time, so they share one buffer.
#[repr(C)]
union AcqMem {
    gps: ManuallyDrop<AcqBuffers>,
    gal: ManuallyDrop<GalBuffers>,
}
const _: () = assert!(core::mem::size_of::<GalBuffers>() <= core::mem::size_of::<AcqBuffers>());

static mut ACQ_MEM: AcqMem = AcqMem { gps: ManuallyDrop::new(AcqBuffers::new()) };
static mut FFT: Fft = Fft::empty();
static mut FFT8K: Fft8k = Fft8k::empty();

enum Stage {
    Gps { prepared: usize, prn: u8, search: Option<PrnSearch> },
    Gal { prepared: usize, prn: u8, search: Option<GalSearch> },
    Done,
}

struct AcqJob {
    cap: &'static [u8; CAPTURE_BYTES],
    exclude: u32,
    gal_exclude: u64,
    gal_id: u32,
    mean: f32,
    stage: Stage,
    found: Candidates,
    gal_found: u32,
}

/// What a slice of work finished.
enum Done { Nothing, Gps, Gal, All }

impl AcqJob {
    /// One slice of work (a few ms).
    fn step(&mut self, mem: &mut AcqMem, fft: &Fft, fft8k: &Fft8k) -> Done {
        match &mut self.stage {
            Stage::Gps { prepared, prn, search } => {
                let buf = unsafe { &mut mem.gps };
                if *prepared < acq::NB {
                    if *prepared == 0 { self.mean = acq::capture_mean(self.cap); }
                    acq::prepare_block(buf, fft, self.cap, self.mean, *prepared);
                    *prepared += 1;
                    return Done::Nothing;
                }
                if search.is_none() {
                    while *prn <= 32 && self.exclude & (1 << (*prn - 1)) != 0 { *prn += 1; }
                    if *prn > 32 {
                        self.stage = if self.gal_id != 0 && GAL_ENABLE.load(core::sync::atomic::Ordering::Relaxed) {
                            Stage::Gal { prepared: 0, prn: 1, search: None }
                        } else { Stage::Done };
                        return Done::Gps;
                    }
                    *search = Some(PrnSearch::new(buf, fft, *prn));
                    return Done::Nothing;
                }
                if let Some(r) = search.as_mut().unwrap().step(buf, fft) {
                    *search = None;
                    *prn += 1;
                    if r.ratio > acq::THRESHOLD { self.found_gps(r); }
                }
                Done::Nothing
            }
            Stage::Gal { prepared, prn, search } => {
                let buf = unsafe { &mut mem.gal };
                if *prepared < galacq::NB {
                    galacq::prepare_block(buf, fft8k, self.cap, self.mean, *prepared);
                    *prepared += 1;
                    return Done::Nothing;
                }
                if search.is_none() {
                    while *prn as usize <= GAL_MAX_PRN && self.gal_exclude & (1 << *prn) != 0 { *prn += 1; }
                    if *prn as usize > GAL_MAX_PRN {
                        self.stage = Stage::Done;
                        return Done::Gal;
                    }
                    *search = Some(GalSearch::new(buf, fft8k, *prn));
                    return Done::Nothing;
                }
                if let Some(r) = search.as_mut().unwrap().step(buf, fft8k) {
                    *search = None;
                    *prn += 1;
                    if r.ratio > galacq::THRESHOLD {
                        let refined = galacq::refine_doppler(self.cap, self.mean, &r);
                        let doppler = if (refined - r.doppler).abs() <= 90.0 { refined } else { r.doppler };
                        let _ = GAL_FOUND.try_send(GalCandidate {
                            prn: r.prn, doppler, code_phase: r.code_phase, ratio: r.ratio, capture: self.gal_id,
                        });
                        self.gal_found += 1;
                    }
                }
                Done::Nothing
            }
            Stage::Done => Done::All,
        }
    }

    fn found_gps(&mut self, r: AcqResult) {
        let refined = acq::refine_doppler(self.cap, self.mean, r.prn, r.doppler, r.code_phase);
        // the refinement is only trusted within half a bin of the coarse Doppler
        let doppler = if (refined - r.doppler).abs() <= acq::DOPPLER_STEP / 2.0 { refined } else { r.doppler };
        let c = Candidate { prn: r.prn, doppler, ratio: r.ratio };
        let _ = self.found.push(c);
        let _ = ACQ_FOUND.try_send(c);          // the tracking task can start on it now
    }
}

pub async fn run() -> ! {
    // Safety: these statics are only ever touched here, by this one task.
    let mem: &'static mut AcqMem = unsafe { &mut *addr_of_mut!(ACQ_MEM) };
    let fft: &'static mut Fft = unsafe { &mut *addr_of_mut!(FFT) };
    fft.init();
    let fft: &'static Fft = fft;
    let fft8k: &'static mut Fft8k = unsafe { &mut *addr_of_mut!(FFT8K) };
    fft8k.init();
    let fft8k: &'static Fft8k = fft8k;

    let mut rx = Receiver::new();
    rx.doppler_sign = 1.0;            // measured on a recorded run (nav/tests/replay.rs)
    let mut job: Option<AcqJob> = None;
    let mut epochs: u32 = 0;
    let mut last_out = Instant::now();
    let mut last_fix: Option<Instant> = None;
    let mut acq_t0 = Instant::now();
    let mut last_gal_report = Instant::now();

    loop {
        // everything the tracking task sent
        while let Ok(m) = NAV_MSG.try_receive() {
            match m {
                NavMsg::Start { ch, prn, gen, gal } => rx.start_channel(ch as usize, prn, gen, gal),
                NavMsg::Stop { ch } => rx.stop_channel(ch as usize),
                NavMsg::Bit { ch, gen, k, soft } => rx.on_bit(ch as usize, gen, k, soft),
                NavMsg::Sym { ch, gen, k, soft } => rx.on_symbol(ch as usize, gen, k, soft),
            }
        }
        while let Ok(ep) = MEAS.try_receive() {
            for (i, mc) in ep.ch.iter().enumerate() {
                if let Some(mc) = mc { rx.set_cn0(i, mc.cn0); }
            }
            epochs += 1;
            if epochs % 10 == 0 {
                rx.use_galileo = GAL_ENABLE.load(core::sync::atomic::Ordering::Relaxed);
                if rx.on_meas(&ep).is_some() { last_fix = Some(Instant::now()); }
                emit(&rx, last_fix);
                last_out = Instant::now();
            }
        }
        // 1 Hz NMEA even with nothing tracked (no ticks then; with ticks, every 10th sends)
        if last_out.elapsed() >= Duration::from_millis(1000) {
            emit(&rx, last_fix);
            last_out = Instant::now();
        }
        if last_gal_report.elapsed() >= Duration::from_secs(10) {
            last_gal_report = Instant::now();
            gal_report(&rx);
        }

        // acquisition, a slice at a time
        if ACQ_ABORT.swap(false, core::sync::atomic::Ordering::AcqRel) {
            if let Some(j) = job.take() {
                if j.gal_id != 0 { GAL_DONE.signal(j.gal_id); }
                CAPTURE.release();
            }
            while CAPTURE.take().is_some() { CAPTURE.release(); }   // a capture handed over meanwhile
        }
        if job.is_none() {
            if let Some((cap, exclude, gal_exclude, gal_id)) = CAPTURE.take() {
                job = Some(AcqJob {
                    cap, exclude, gal_exclude, gal_id, mean: 0.0,
                    stage: Stage::Gps { prepared: 0, prn: 1, search: None },
                    found: Candidates::new(), gal_found: 0,
                });
                acq_t0 = Instant::now();
            }
        }
        if let Some(j) = job.as_mut() {
            match j.step(mem, fft, fft8k) {
                Done::Nothing => {}
                Done::Gps => {
                    // $PGNSS,ACQ,<seconds>,<found>,<prn:ratio>...
                    let mut l: heapless::String<160> = heapless::String::new();
                    let _ = core::fmt::Write::write_fmt(&mut l, format_args!("PGNSS,ACQ,{:.1},{}", acq_t0.elapsed().as_millis() as f32 / 1000.0, j.found.len()));
                    let mut sorted = j.found.clone();
                    sorted.sort_unstable_by(|a, b| b.ratio.partial_cmp(&a.ratio).unwrap_or(core::cmp::Ordering::Equal));
                    for c in sorted.iter().take(6) {
                        let _ = core::fmt::Write::write_fmt(&mut l, format_args!(",{}:{:.1}", c.prn, c.ratio));
                    }
                    usb::send(&nav::nmea::sentence(format_args!("{}", l)));
                    ACQ_DONE.signal(());
                    // Galileo switched off since the capture: its reference channel is free
                    if j.gal_id != 0 && matches!(j.stage, Stage::Done) { GAL_DONE.signal(j.gal_id); }
                }
                Done::Gal => {
                    // $PGNSS,GACQ,<seconds since the capture>,<found>
                    usb::send(&nav::nmea::sentence(format_args!("PGNSS,GACQ,{:.1},{}",
                        acq_t0.elapsed().as_millis() as f32 / 1000.0, j.gal_found)));
                    GAL_DONE.signal(j.gal_id);
                }
                Done::All => {
                    CAPTURE.release();
                    job = None;
                }
            }
            embassy_futures::yield_now().await;
            continue;
        }
        Timer::after_millis(5).await;
    }
}

fn emit(rx: &Receiver, last_fix: Option<Instant>) {
    let valid = last_fix.is_some_and(|t| t.elapsed() < FIX_STALE);
    rx.nmea(state_name(), valid, |l| usb::send(l));
}

/// $PGNSS,GAL,<prn>:<C/N0>:<pages ok>/<pages failed>:<Viterbi order or ->:<ephemeris 0/1>,...
fn gal_report(rx: &Receiver) {
    let mut st: heapless::Vec<GalStatus, { nav::consts::NCH }> = heapless::Vec::new();
    rx.gal_status(&mut st);
    if st.is_empty() { return; }
    let mut l: heapless::String<160> = heapless::String::new();
    let _ = core::fmt::Write::write_str(&mut l, "PGNSS,GAL");
    for g in st.iter().take(6) {
        let conv = match g.conv { Some(0) => '0', Some(_) => '1', None => '-' };
        let _ = core::fmt::Write::write_fmt(&mut l, format_args!(",{}:{:.0}:{}/{}:{}:{}",
            g.prn, if g.cn0.is_finite() { g.cn0 } else { 0.0 }, g.pages_ok, g.pages_bad, conv, g.eph as u8));
    }
    // last field: the learned Galileo-GPS offset, m (blank until measured)
    let _ = match rx.gal_offset() {
        Some(o) => core::fmt::Write::write_fmt(&mut l, format_args!(",OFF{:.1}", o)),
        None => core::fmt::Write::write_str(&mut l, ",OFF"),
    };
    usb::send(&nav::nmea::sentence(format_args!("{}", l)));
}
