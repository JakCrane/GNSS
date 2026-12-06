//! What the tracking task (high priority) and the nav task (background) hand each other.
//!
//!   tracking -> nav:  NAV_MSG   channel started / stopped, 20 ms data bits
//!                     MEAS      one measurement-latch tick (10 Hz)
//!                     CAPTURE   a raw sample capture to run acquisition on
//!   nav -> tracking:  ACQ_FOUND   each satellite as acquisition finds it
//!                     ACQ_DONE    that acquisition has finished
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
    Start { ch: u8, prn: u8, gen: u32 },
    Stop { ch: u8 },
    Bit { ch: u8, gen: u32, k: u64, soft: i32 },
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

/// The capture buffer, passed between the tasks by an ownership flag:
/// FREE -> (tracking) FILLING -> READY -> (nav) BUSY -> FREE.
pub struct CaptureBuf {
    state: AtomicU8,
    exclude: AtomicU32,                  // bit p-1 set: PRN p is already tracked, skip it
    buf: UnsafeCell<[u8; CAPTURE_BYTES]>,
}
unsafe impl Sync for CaptureBuf {}

const FREE: u8 = 0;
const FILLING: u8 = 1;
const READY: u8 = 2;
const BUSY: u8 = 3;

impl CaptureBuf {
    const fn new() -> Self {
        Self { state: AtomicU8::new(FREE), exclude: AtomicU32::new(0), buf: UnsafeCell::new([0; CAPTURE_BYTES]) }
    }

    /// Tracking: claim the buffer to fill it. None while nav still has the last one.
    #[allow(clippy::mut_from_ref)]
    pub fn begin_fill(&self) -> Option<&mut [u8; CAPTURE_BYTES]> {
        self.state.compare_exchange(FREE, FILLING, AcqRel, Acquire).ok()?;
        Some(unsafe { &mut *self.buf.get() })
    }

    /// Tracking: the buffer is full; hand it to nav.
    pub fn finish_fill(&self, exclude: u32) {
        self.exclude.store(exclude, Release);
        self.state.store(READY, Release);
    }

    /// Tracking: give up a fill (e.g. auto switched off).
    pub fn abandon_fill(&self) {
        let _ = self.state.compare_exchange(FILLING, FREE, AcqRel, Acquire);
    }

    /// Nav: take a filled buffer, with the PRNs to skip.
    pub fn take(&self) -> Option<(&[u8; CAPTURE_BYTES], u32)> {
        self.state.compare_exchange(READY, BUSY, AcqRel, Acquire).ok()?;
        Some((unsafe { &*self.buf.get() }, self.exclude.load(Acquire)))
    }

    /// Nav: done with it.
    pub fn release(&self) {
        self.state.store(FREE, Release);
    }
}

pub static CAPTURE: CaptureBuf = CaptureBuf::new();
