//! The nav task: runs in thread mode (lowest priority) under the tracking task, so its
//! long computations only use time the 1 ms loops don't need.
//!
//!   - acquisition on each capture the tracking task hands over (nav::acq), one Doppler
//!     bin at a time with a yield in between (USB keeps going); results go back as
//!     candidates, strongest first
//!   - bits -> subframes -> ephemerides (nav::receiver)
//!   - every 10th latch tick (1 Hz): a fix, then the NMEA set
//!     ($GPGGA, $GPGSA, $GPGSV, $GPRMC, $PGNSS status)

use core::ptr::addr_of_mut;
use embassy_time::{Duration, Instant, Timer};
use nav::acq::{self, AcqBuffers, AcqResult, PrnSearch, CAPTURE_BYTES};
use nav::fft::Fft;
use nav::receiver::Receiver;

use crate::shared::*;
use crate::usb;

/// A fix older than this is not reported as valid.
const FIX_STALE: Duration = Duration::from_secs(3);

static mut ACQ_BUF: AcqBuffers = AcqBuffers::new();
static mut FFT: Fft = Fft::empty();

struct AcqJob {
    cap: &'static [u8; CAPTURE_BYTES],
    exclude: u32,
    mean: f32,
    prepared: usize,                 // blocks prepared so far
    prn: u8,
    search: Option<PrnSearch>,
    found: Candidates,
}

impl AcqJob {
    /// One slice of work (a few ms). Returns the candidates when every PRN is done.
    fn step(&mut self, buf: &mut AcqBuffers, fft: &Fft) -> Option<Candidates> {
        if self.prepared < acq::NB {
            if self.prepared == 0 { self.mean = acq::capture_mean(self.cap); }
            acq::prepare_block(buf, fft, self.cap, self.mean, self.prepared);
            self.prepared += 1;
            return None;
        }
        if self.search.is_none() {
            while self.prn <= 32 && self.exclude & (1 << (self.prn - 1)) != 0 { self.prn += 1; }
            if self.prn > 32 {
                let mut out = core::mem::take(&mut self.found);
                out.sort_unstable_by(|a, b| b.ratio.partial_cmp(&a.ratio).unwrap_or(core::cmp::Ordering::Equal));
                return Some(out);
            }
            self.search = Some(PrnSearch::new(buf, fft, self.prn));
            return None;
        }
        let s = self.search.as_mut().unwrap();
        if let Some(r) = s.step(buf, fft) {
            self.search = None;
            self.prn += 1;
            if r.ratio > acq::THRESHOLD {
                self.found_one(r);
            }
        }
        None
    }

    fn found_one(&mut self, r: AcqResult) {
        let refined = acq::refine_doppler(self.cap, self.mean, r.prn, r.doppler, r.code_phase);
        // the refinement is only trusted within half a bin of the coarse Doppler
        let doppler = if (refined - r.doppler).abs() <= acq::DOPPLER_STEP / 2.0 { refined } else { r.doppler };
        let c = Candidate { prn: r.prn, doppler, ratio: r.ratio };
        let _ = self.found.push(c);
        let _ = ACQ_FOUND.try_send(c);          // the tracking task can start on it now
    }
}

pub async fn run() -> ! {
    // Safety: these two statics are only ever touched here, by this one task.
    let buf: &'static mut AcqBuffers = unsafe { &mut *addr_of_mut!(ACQ_BUF) };
    let fft: &'static mut Fft = unsafe { &mut *addr_of_mut!(FFT) };
    fft.init();
    let fft: &'static Fft = fft;

    let mut rx = Receiver::new();
    rx.doppler_sign = 1.0;            // measured on a recorded run (nav/tests/replay.rs)
    let mut job: Option<AcqJob> = None;
    let mut epochs: u32 = 0;
    let mut last_out = Instant::now();
    let mut last_fix: Option<Instant> = None;
    let mut acq_t0 = Instant::now();

    loop {
        // everything the tracking task sent
        while let Ok(m) = NAV_MSG.try_receive() {
            match m {
                NavMsg::Start { ch, prn, gen } => rx.start_channel(ch as usize, prn, gen),
                NavMsg::Stop { ch } => rx.stop_channel(ch as usize),
                NavMsg::Bit { ch, gen, k, soft } => rx.on_bit(ch as usize, gen, k, soft),
            }
        }
        while let Ok(ep) = MEAS.try_receive() {
            for (i, mc) in ep.ch.iter().enumerate() {
                if let Some(mc) = mc { rx.set_cn0(i, mc.cn0); }
            }
            epochs += 1;
            if epochs % 10 == 0 {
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

        // acquisition, a slice at a time
        if ACQ_ABORT.swap(false, core::sync::atomic::Ordering::AcqRel) {
            if job.take().is_some() { CAPTURE.release(); }
            while CAPTURE.take().is_some() { CAPTURE.release(); }   // a capture handed over meanwhile
        }
        if job.is_none() {
            if let Some((cap, exclude)) = CAPTURE.take() {
                job = Some(AcqJob { cap, exclude, mean: 0.0, prepared: 0, prn: 1, search: None, found: Candidates::new() });
                acq_t0 = Instant::now();
            }
        }
        if let Some(j) = job.as_mut() {
            if let Some(found) = j.step(buf, fft) {
                // $PGNSS,ACQ,<seconds>,<found>,<prn:ratio>...
                let mut l: heapless::String<160> = heapless::String::new();
                let _ = core::fmt::Write::write_fmt(&mut l, format_args!("PGNSS,ACQ,{:.1},{}", acq_t0.elapsed().as_millis() as f32 / 1000.0, found.len()));
                for c in found.iter().take(6) {
                    let _ = core::fmt::Write::write_fmt(&mut l, format_args!(",{}:{:.1}", c.prn, c.ratio));
                }
                usb::send(&nav::nmea::sentence(format_args!("{}", l)));
                ACQ_DONE.signal(());
                CAPTURE.release();
                job = None;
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
