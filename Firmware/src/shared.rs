//! What the tracking task (high priority) and the nav task (background) hand each other.
//!
//!   tracking -> nav:  NAV_MSG   channel started / stopped, 20 ms data bits
//!                     MEAS      one measurement-latch tick (10 Hz)
//!                     CAPTURE   a raw sample capture to run acquisition on
//!   nav -> tracking:  ACQ_FOUND   each GPS satellite as acquisition finds it
//!                     ACQ_DONE    that acquisition has finished (GPS part)
//!                     GAL_FOUND   each Galileo satellite (with its code phase)
//!                     GAL_DONE    the Galileo part has finished
//!                     PRED        satellites predicted from a fix (aiding)
//!                     BDS_HINT    a BeiDou satellite seen in a (slow) full search: recheck it
//!                     BDS_FOUND   a BeiDou satellite confirmed in a fresh recheck capture
//!   tracking -> nav:  BDS_RECHECK the hints a recheck capture is for
//!
//! The tracking task never waits on any of these (try_send / try_receive only), so a
//! busy nav task can't stall the 1 ms loops; at worst a message is dropped.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU32, AtomicU8, Ordering::{AcqRel, Acquire, Release}};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Cs;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use nav::acq::CAPTURE_BYTES;
use nav::receiver::MeasEpoch;

pub enum NavMsg {
    /// Channel `ch` is now tracking `prn` with its carrier loop locked; bits from this
    /// generation on belong to it.
    Start { ch: u8, prn: u8, gen: u32, gal: bool, bds: bool },
    Stop { ch: u8 },
    Bit { ch: u8, gen: u32, k: u64, soft: i32 },
    /// Galileo: one I/NAV symbol (the data prompt of one 4 ms dump)
    Sym { ch: u8, gen: u32, k: u64, soft: i32 },
    /// BeiDou: one B-CNAV1 symbol (the data prompt's quadrature arm, one 10 ms dump)
    BSym { ch: u8, gen: u32, k: u64, soft: i32 },
}

pub static NAV_MSG: Channel<Cs, NavMsg, 128> = Channel::new();
pub static MEAS: Channel<Cs, MeasEpoch, 4> = Channel::new();

#[derive(Clone, Copy, Debug)]
pub struct Candidate {
    pub prn: u8,
    pub doppler: f32,
    pub ratio: f32,
}
pub type Candidates = heapless::Vec<Candidate, 32>;
pub static ACQ_FOUND: Channel<Cs, Candidate, 32> = Channel::new();
pub static ACQ_DONE: Signal<Cs, ()> = Signal::new();

/// A Galileo satellite found in a capture.
#[derive(Clone, Copy, Debug)]
pub struct GalCandidate {
    pub prn: u8,
    pub doppler: f32,       // Hz, refined
    pub code_phase: f32,    // chips: the code period started this long after the capture start
    pub ratio: f32,
    pub capture: u32,       // which capture (its reference channel is needed to line it up)
}
pub static GAL_FOUND: Channel<Cs, GalCandidate, 16> = Channel::new();
/// A BeiDou B1C satellite found in a capture (`capture`: the capture's id, whose start the
/// FPGA time-stamped on the latch grid: that places the code, no reference channel needed).
#[derive(Clone, Copy, Debug)]
pub struct BdsCandidate {
    pub prn: u8,
    pub doppler: f32,
    pub code_phase: f32,    // chips: the code period started this long after the capture start
    pub ratio: f32,
    pub capture: u32,
}
pub static BDS_FOUND: Channel<Cs, BdsCandidate, 16> = Channel::new();
/// A BeiDou satellite seen by the full search of a capture. That search takes minutes,
/// so by its end the satellite's code and Doppler have moved too far to line it up from
/// that capture: it is a hint to look again in a fresh capture (a "recheck"), only that
/// satellite, near that Doppler. `at`: when the capture was taken.
#[derive(Clone, Copy)]
pub struct BdsHint {
    pub prn: u8,
    pub doppler: f32,
    pub at: embassy_time::Instant,
}
/// Nav -> tracking: hints from full searches.
pub static BDS_HINT: Channel<Cs, BdsHint, 16> = Channel::new();
/// Tracking -> nav: the hints to look for in the recheck capture just handed over.
pub static BDS_RECHECK: Channel<Cs, BdsHint, 8> = Channel::new();
/// BeiDou on (default) / off (command "bds off").
pub static BDS_ENABLE: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(true);
/// Aiding: satellites predicted from the latest fix + ephemerides (GPS and Galileo), with
/// where their code is at a given latch tick - lined up directly, no acquisition needed.
pub static PRED: Channel<Cs, nav::receiver::Pred, 24> = Channel::new();
pub static GAL_DONE: Signal<Cs, u32> = Signal::new();
/// Galileo on (default) / off (command "gal off"): off = GPS-only, as before Galileo.
pub static GAL_ENABLE: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(true);

/// Receiver state for the $PGNSS line.
pub const ST_ACQ: u8 = 0;      // looking for satellites (capture / acquisition)
pub const ST_SRCH: u8 = 1;     // satellites found, code searches running, none tracked yet
pub const ST_TRK: u8 = 2;      // tracking
pub const ST_MAN: u8 = 3;      // manual (auto off: track.py drives the channels)
pub static STATE: AtomicU8 = AtomicU8::new(ST_ACQ);
/// Set by the tracking task when auto goes off: the nav task drops any acquisition in
/// progress (in manual mode the USB link is busy with the raw stream).
pub static ACQ_ABORT: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

pub fn state_name() -> &'static str {
    match STATE.load(Acquire) { ST_ACQ => "ACQ", ST_SRCH => "SRCH", ST_TRK => "TRK", _ => "MAN" }
}

/// RAM outside the AXI SRAM (which the 16-channel firmware otherwise fills, leaving no
/// stack): the capture samples and the Galileo FFT's twiddles in SRAM4 (64 KB from
/// 0x3800_0000, always clocked), CPU access only.
pub const SRAM4: usize = 0x3800_0000;
pub const CAPTURE_MEM: usize = SRAM4;
pub const FFT8K_MEM: usize = SRAM4 + CAPTURE_BYTES;
const _: () = assert!(CAPTURE_BYTES + core::mem::size_of::<nav::fft::Fft8k>() <= 64 * 1024);

/// The capture buffer, passed between the tasks by an ownership flag:
/// FREE -> (tracking) FILLING -> READY -> (nav) BUSY -> FREE.
pub struct CaptureBuf {
    state: AtomicU8,
    exclude: AtomicU32,                  // bit p-1 set: PRN p is already tracked, skip it
    gal_exclude: [AtomicU32; 2],         // same for Galileo (bit p of the 64-bit mask, in halves)
    gal_id: AtomicU32,                   // 0: no Galileo search; else the capture's id
    bds_exclude: [AtomicU32; 2],
    bds_id: AtomicU32,                   // 0: no BeiDou search; else the capture's id
    recheck: AtomicU8,                   // 1: a BeiDou recheck capture (see BdsHint)
    buf: UnsafeCell<()>,                 // (the samples live in SRAM4: see CAPTURE_MEM)
}
unsafe impl Sync for CaptureBuf {}

const FREE: u8 = 0;
const FILLING: u8 = 1;
const READY: u8 = 2;
const BUSY: u8 = 3;

impl CaptureBuf {
    const fn new() -> Self {
        Self { state: AtomicU8::new(FREE), exclude: AtomicU32::new(0),
               gal_exclude: [AtomicU32::new(0), AtomicU32::new(0)], gal_id: AtomicU32::new(0),
               bds_exclude: [AtomicU32::new(0), AtomicU32::new(0)], bds_id: AtomicU32::new(0),
               recheck: AtomicU8::new(0), buf: UnsafeCell::new(()) }
    }

    /// Tracking: claim the buffer to fill it. None while nav still has the last one.
    #[allow(clippy::mut_from_ref)]
    pub fn begin_fill(&self) -> Option<&mut [u8; CAPTURE_BYTES]> {
        self.state.compare_exchange(FREE, FILLING, AcqRel, Acquire).ok()?;
        Some(unsafe { &mut *(CAPTURE_MEM as *mut [u8; CAPTURE_BYTES]) })
    }

    /// Tracking: the buffer is full; hand it to nav. `gal_id` != 0: also search Galileo
    /// (it names the capture; its reference channel lines the satellites up later).
    /// `recheck`: a BeiDou recheck capture: search only the satellites sent on BDS_RECHECK.
    pub fn finish_fill(&self, exclude: u32, gal_exclude: u64, gal_id: u32, bds_exclude: u64, bds_id: u32, recheck: bool) {
        self.recheck.store(recheck as u8, Release);
        self.bds_exclude[0].store(bds_exclude as u32, Release);
        self.bds_exclude[1].store((bds_exclude >> 32) as u32, Release);
        self.bds_id.store(bds_id, Release);
        self.exclude.store(exclude, Release);
        self.gal_exclude[0].store(gal_exclude as u32, Release);
        self.gal_exclude[1].store((gal_exclude >> 32) as u32, Release);
        self.gal_id.store(gal_id, Release);
        self.state.store(READY, Release);
    }

    /// Tracking: give up a fill (e.g. auto switched off).
    pub fn abandon_fill(&self) {
        let _ = self.state.compare_exchange(FILLING, FREE, AcqRel, Acquire);
    }

    /// Nav: take a filled buffer: (samples, GPS PRNs to skip, Galileo PRNs to skip, Galileo id).
    pub fn take(&self) -> Option<(&[u8; CAPTURE_BYTES], u32, u64, u32, u64, u32)> {
        self.state.compare_exchange(READY, BUSY, AcqRel, Acquire).ok()?;
        Some((unsafe { &*(CAPTURE_MEM as *const [u8; CAPTURE_BYTES]) }, self.exclude.load(Acquire),
              self.gal_exclude[0].load(Acquire) as u64 | (self.gal_exclude[1].load(Acquire) as u64) << 32,
              self.gal_id.load(Acquire),
              self.bds_exclude[0].load(Acquire) as u64 | (self.bds_exclude[1].load(Acquire) as u64) << 32,
              self.bds_id.load(Acquire)))
    }

    /// Is the buffer free (nav done with the last capture)?
    pub fn is_free(&self) -> bool { self.state.load(Acquire) == FREE }

    /// Nav, after `take`: is it a BeiDou recheck capture?
    pub fn is_recheck(&self) -> bool { self.recheck.load(Acquire) != 0 }

    /// Nav: done with it.
    pub fn release(&self) {
        self.state.store(FREE, Release);
    }
}

pub static CAPTURE: CaptureBuf = CaptureBuf::new();
