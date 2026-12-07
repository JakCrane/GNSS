//! The nav task: runs in thread mode (lowest priority) under the tracking task, so its
//! long computations only use time the 1 ms loops don't need.
//!
//!   - acquisition on each capture the tracking task hands over, one Doppler bin at a
//!     time with a yield in between (USB keeps going): GPS first (nav::acq), then - if the
//!     capture came with a Galileo reference channel - Galileo E1 (nav::galacq); results go
//!     back as candidates the moment each satellite is found
//!   - GPS bits -> subframes -> ephemerides; Galileo symbols -> I/NAV pages -> ephemerides
//!   - hot start: saved state (ephemerides, ionosphere, Galileo offset, position) loaded
//!     from the MCU's flash at power-up and re-saved every 30 s when something changed
//!   - aiding: after fixes, every visible satellite not tracked yet (GPS or Galileo, with
//!     an ephemeris) is predicted - Doppler and code position - for the tracking task
//!   - RTK raw data: at the tick nearest each whole GPS second, every tracked satellite's
//!     pseudorange, carrier phase, Doppler, C/N0 and lock time ($PGNSS,RAW / RAWS)
//!   - every 10th latch tick (1 Hz): a fix (GPS + Galileo), then the NMEA set
//!     ($GxGGA, $GPGSA [+$GAGSA], $GPGSV [+$GAGSV], $GxRMC, $PGNSS status) and every 10 s
//!     a $PGNSS,GAL line on Galileo decoding progress

use core::mem::ManuallyDrop;
use core::ptr::addr_of_mut;
use embassy_time::{Duration, Instant, Timer};
use nav::acq::{self, AcqBuffers, AcqResult, PrnSearch, CAPTURE_BYTES};
use nav::fft::{Fft, Fft8k};
use nav::galacq::{self, GalBuffers, GalSearch};
use nav::bdsacq::{self, BdsBuffers, BdsSearch, BdsWork, Fft16k};
use nav::bcnav::LdpcWork;
use nav::receiver::{GalStatus, Receiver, GAL_MAX_PRN};
use nav::store::{self, Saved};
use embassy_stm32::flash::{Blocking, Flash};
use embassy_stm32::{peripherals::FLASH, Peri};

use crate::shared::*;
use crate::usb;

/// A fix older than this is not reported as valid.
const FIX_STALE: Duration = Duration::from_secs(3);
/// Hot-start data: the last 128 KB sector of the MCU flash's bank 2 (the firmware is all
/// in bank 1, so erasing it doesn't stall the running code), as 8 slots of 16 KB written
/// in turn; the valid one with the highest sequence number wins.
const STORE_SECTOR: u32 = 0x1E_0000;
const STORE_SECTOR_SIZE: u32 = 128 * 1024;
const SLOT: u32 = 16 * 1024;
const SLOTS: u32 = STORE_SECTOR_SIZE / SLOT;
const SAVE_EVERY: Duration = Duration::from_secs(30);
const PREDICT_EVERY: u32 = 5;            // fixes between aiding predictions


/// The hot-start store in flash (see STORE_SECTOR).
struct Store {
    flash: Flash<'static, Blocking>,
    next: u32,           // next slot to write; SLOTS = erase first
    seq: u32,
}

impl Store {
    /// Find the newest valid record. Returns the store and what it held.
    fn open(flash: Flash<'static, Blocking>, buf: &mut [u8; SLOT as usize]) -> (Self, Option<Saved>) {
        let mut st = Store { flash, next: SLOTS, seq: 0 };
        let mut best: Option<(u32, u32)> = None;          // (seq, slot)
        let mut first_free = None;
        for k in 0..SLOTS {
            let mut h = [0u8; 16];
            if st.flash.blocking_read(STORE_SECTOR + k * SLOT, &mut h).is_err() { continue; }
            let w = |i: usize| u32::from_le_bytes([h[i], h[i + 1], h[i + 2], h[i + 3]]);
            if w(0) == 0xFFFF_FFFF { if first_free.is_none() { first_free = Some(k); } continue; }
            if w(0) == store::MAGIC && w(8) as usize <= store::MAX_BYTES && best.is_none_or(|b| w(4) > b.0) {
                best = Some((w(4), k));
            }
        }
        let mut saved = None;
        if let Some((seq, k)) = best {
            st.seq = seq;
            if st.flash.blocking_read(STORE_SECTOR + k * SLOT, &mut buf[..]).is_ok() {
                let len = u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]) as usize;
                let crc = u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]);
                if store::crc32(&buf[32..32 + len]) == crc { saved = Saved::decode(&buf[32..32 + len]); }
            }
            // write after the newest record if that slot is still empty, else start over
            st.next = first_free.filter(|&f| f > k).unwrap_or(SLOTS);
        } else if let Some(f) = first_free {
            st.next = f;
        }
        (st, saved)
    }

    fn save(&mut self, s: &Saved, buf: &mut [u8; SLOT as usize]) -> bool {
        buf.iter_mut().for_each(|b| *b = 0xFF);
        let Some(len) = s.encode(&mut buf[32..32 + store::MAX_BYTES]) else { return false };
        let crc = store::crc32(&buf[32..32 + len]);
        self.seq = self.seq.wrapping_add(1);
        for (i, v) in [store::MAGIC, self.seq, len as u32, crc].iter().enumerate() {
            buf[4 * i..4 * i + 4].copy_from_slice(&v.to_le_bytes());
        }
        if self.next >= SLOTS {
            // full: erase the sector (~1-2 s; bank 2, so the code in bank 1 keeps running)
            if self.flash.blocking_erase(STORE_SECTOR, STORE_SECTOR + STORE_SECTOR_SIZE).is_err() { return false; }
            self.next = 0;
        }
        let n = (32 + len).div_ceil(32) * 32;              // whole 32-byte flash words
        let ok = self.flash.blocking_write(STORE_SECTOR + self.next * SLOT, &buf[..n]).is_ok();
        self.next += 1;
        ok
    }
}

/// GPS and Galileo acquisition never run at the same time, so they share one buffer.
#[repr(C)]
union AcqMem {
    gps: ManuallyDrop<AcqBuffers>,
    gal: ManuallyDrop<GalBuffers>,
    bds: ManuallyDrop<BdsBuffers>,
}
const _: () = assert!(core::mem::size_of::<BdsBuffers>() <= core::mem::size_of::<GalBuffers>());

/// BeiDou memory outside the AXI RAM (which the rest fills): the B1C search's work row +
/// accumulator and the 16k FFT's twiddles in the D2 SRAM (SRAM1-3, 288 KB from
/// 0x3000_0000, CPU use only here), and the B-CNAV1 LDPC decoder's workspace in the DTCM
/// (128 KB from 0x2000_0000). Neither region is used by anything else in this firmware.
const D2_SRAM: usize = 0x3000_0000;
const DTCM: usize = 0x2000_0000;
const _: () = assert!(core::mem::size_of::<BdsWork>() + core::mem::size_of::<Fft16k>() <= 288 * 1024);
const STORE_MEM: usize = DTCM + core::mem::size_of::<LdpcWork>().next_multiple_of(32);
const _: () = assert!(core::mem::size_of::<LdpcWork>().next_multiple_of(32) + 16 * 1024 <= 128 * 1024);
// (the union is the size of the larger of the two)

static mut ACQ_MEM: AcqMem = AcqMem { gps: ManuallyDrop::new(AcqBuffers::new()) };
static mut FFT: Fft = Fft::empty();
/// The navigation state, ~100 KB: a static built in place (Receiver::init_at), since
/// building it as a local needed more stack than the firmware has.
static mut RX: core::mem::MaybeUninit<Receiver> = core::mem::MaybeUninit::uninit();

enum Stage {
    Gps { prepared: usize, prn: u8, search: Option<PrnSearch> },
    Gal { prepared: usize, prn: u8, search: Option<GalSearch> },
    Bds { prepared: usize, prn: u8, search: Option<BdsSearch> },
    /// A recheck capture: only the hinted BeiDou satellites, each near its Doppler.
    BdsCheck { prepared: usize, i: usize, search: Option<BdsSearch> },
    Done,
}

struct AcqJob {
    cap: &'static [u8; CAPTURE_BYTES],
    exclude: u32,
    gal_exclude: u64,
    gal_id: u32,
    bds_exclude: u64,
    bds_id: u32,
    mean: f32,
    stage: Stage,
    found: Candidates,
    gal_found: u32,
    bds_found: u32,
    t0: Instant,                                    // when the capture was handed over
    hints: heapless::Vec<BdsHint, 8>,               // recheck: the satellites to look for
}

/// What a slice of work finished.
enum Done { Nothing, Gps, Gal, Bds, BdsCheck, All }

/// Recheck Doppler band: +- this many 100 Hz bins at least, plus the drift a hint's age
/// allows (a MEO satellite's Doppler changes by up to ~1 Hz/s), at most BDS_CHECK_MAX_BINS.
const BDS_CHECK_MIN_BINS: i32 = 2;
const BDS_CHECK_MAX_BINS: i32 = 8;
const BDS_DRIFT_HZ_PER_S: f32 = 1.0;

struct BdsMem { wk: &'static mut BdsWork, fft: &'static Fft16k }

impl AcqJob {
    /// One slice of work (a few ms).
    /// After GPS / Galileo: BeiDou, if this capture is time-stamped and BeiDou is on.
    fn next_after_gal(&self) -> Stage {
        if self.bds_id != 0 && BDS_ENABLE.load(core::sync::atomic::Ordering::Relaxed) {
            Stage::Bds { prepared: 0, prn: nav::bds::MIN_PRN, search: None }
        } else { Stage::Done }
    }

    fn step(&mut self, mem: &mut AcqMem, fft: &Fft, fft8k: &Fft8k, bm: &mut BdsMem) -> Done {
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
                        } else { self.next_after_gal() };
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
                        self.stage = self.next_after_gal();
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
            Stage::Bds { prepared, prn, search } => {
                let buf = unsafe { &mut mem.bds };
                if *prepared < bdsacq::NB {
                    bdsacq::prepare_block(buf, bm.wk, bm.fft, self.cap, self.mean, *prepared);
                    *prepared += 1;
                    return Done::Nothing;
                }
                if search.is_none() {
                    while *prn <= 46 && self.bds_exclude & (1 << *prn) != 0 { *prn += 1; }
                    if *prn > 46 {                     // BeiDou-3 MEO / IGSO: C19..C46
                        self.stage = Stage::Done;
                        return Done::Bds;
                    }
                    *search = Some(BdsSearch::new(buf, bm.wk, bm.fft, *prn));
                    return Done::Nothing;
                }
                if let Some(r) = search.as_mut().unwrap().step(buf, bm.wk, bm.fft) {
                    *search = None;
                    *prn += 1;
                    if r.ratio > bdsacq::THRESHOLD {
                        let refined = bdsacq::refine_doppler(self.cap, self.mean, &r);
                        let doppler = if (refined - r.doppler).abs() <= 70.0 { refined } else { r.doppler };
                        // minutes old by the end of this search: recheck in a fresh capture
                        let _ = BDS_HINT.try_send(BdsHint { prn: r.prn, doppler, at: self.t0 });
                        self.bds_found += 1;
                    }
                }
                Done::Nothing
            }
            Stage::BdsCheck { prepared, i, search } => {
                let buf = unsafe { &mut mem.bds };
                if *prepared < bdsacq::NB {
                    if *prepared == 0 { self.mean = acq::capture_mean(self.cap); }
                    bdsacq::prepare_block(buf, bm.wk, bm.fft, self.cap, self.mean, *prepared);
                    *prepared += 1;
                    return Done::Nothing;
                }
                if search.is_none() {
                    let Some(h) = self.hints.get(*i) else {
                        self.stage = Stage::Done;
                        return Done::BdsCheck;
                    };
                    let age = (self.t0 - h.at).as_millis() as f32 / 1000.0;
                    let half = (libm::ceilf((age * BDS_DRIFT_HZ_PER_S + 50.0) / bdsacq::DOP_STEP) as i32)
                        .clamp(BDS_CHECK_MIN_BINS, BDS_CHECK_MAX_BINS);
                    let center = libm::roundf(h.doppler / bdsacq::DOP_STEP) as i32;
                    *search = Some(BdsSearch::around(buf, bm.wk, bm.fft, h.prn, center, half));
                    return Done::Nothing;
                }
                if let Some(r) = search.as_mut().unwrap().step(buf, bm.wk, bm.fft) {
                    *search = None;
                    *i += 1;
                    let ok = r.ratio > bdsacq::THRESHOLD;
                    if ok {
                        let refined = bdsacq::refine_doppler(self.cap, self.mean, &r);
                        let doppler = if (refined - r.doppler).abs() <= 70.0 { refined } else { r.doppler };
                        let _ = BDS_FOUND.try_send(BdsCandidate {
                            prn: r.prn, doppler, code_phase: r.code_phase, ratio: r.ratio, capture: self.bds_id,
                        });
                        self.bds_found += 1;
                    }
                    // $PGNSS,BCHK,<prn>,<ratio>,<Doppler Hz>,<OK|MISS>
                    usb::send(&nav::nmea::sentence(format_args!("PGNSS,BCHK,{},{:.1},{:.0},{}",
                        r.prn, r.ratio, r.doppler, if ok { "OK" } else { "MISS" })));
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

pub async fn run(flash: Peri<'static, FLASH>) -> ! {
    // Safety: these statics are only ever touched here, by this one task.
    let mem: &'static mut AcqMem = unsafe { &mut *addr_of_mut!(ACQ_MEM) };
    let fft: &'static mut Fft = unsafe { &mut *addr_of_mut!(FFT) };
    fft.init();
    let fft: &'static Fft = fft;
    let fft8k: &'static mut Fft8k = unsafe { &mut *(FFT8K_MEM as *mut Fft8k) };
    fft8k.init();
    let fft8k: &'static Fft8k = fft8k;

    // Safety: RX is only touched here, once; init_at writes every field.
    let rx: &'static mut Receiver = unsafe {
        let p = addr_of_mut!(RX) as *mut Receiver;
        Receiver::init_at(p);
        &mut *p
    };
    rx.doppler_sign = 1.0;            // measured on a recorded run (nav/tests/replay.rs)

    // hot start: whatever was saved last time
    // (the hot-start buffer sits in the DTCM after the LDPC workspace)
    let sbuf: &'static mut [u8; SLOT as usize] = unsafe { &mut *(STORE_MEM as *mut [u8; SLOT as usize]) };
    let (mut store, saved) = Store::open(Flash::new_blocking(flash), sbuf);
    let hot = saved.as_ref().map(|sv| {
        rx.restore(sv);
        let (g, e) = rx.eph_held();
        (g, e, sv.week, sv.tow, sv.pos.is_some())
    });
    let mut last_save = Instant::now();
    let mut fixes_since_pred: u32 = 0;
    let mut hot_reported = false;
    let mut raw: heapless::Vec<nav::receiver::RawObs, { nav::consts::NCH }> = heapless::Vec::new();
    // BeiDou memory (see D2_SRAM): switch the D2 SRAMs' clocks on, then lay the buffers out
    embassy_stm32::pac::RCC.ahb2enr().modify(|w| { w.set_sram1en(true); w.set_sram2en(true); w.set_sram3en(true); });
    cortex_m::asm::dsb();
    let mut bm = unsafe {
        let wk = &mut *(D2_SRAM as *mut BdsWork);
        let fft = &mut *((D2_SRAM + core::mem::size_of::<BdsWork>()) as *mut Fft16k);
        fft.init();
        BdsMem { wk, fft: &*fft }
    };
    let ldpc: &'static mut LdpcWork = unsafe { &mut *(DTCM as *mut LdpcWork) };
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
                NavMsg::Start { ch, prn, gen, gal, bds } => rx.start_channel(ch as usize, prn, gen, gal, bds),
                NavMsg::Stop { ch } => rx.stop_channel(ch as usize),
                NavMsg::Bit { ch, gen, k, soft } => rx.on_bit(ch as usize, gen, k, soft),
                NavMsg::Sym { ch, gen, k, soft } => rx.on_symbol(ch as usize, gen, k, soft),
                NavMsg::BSym { ch, gen, k, soft } => rx.on_bsym(ch as usize, gen, k, soft, ldpc),
            }
        }
        while let Ok(ep) = MEAS.try_receive() {
            for (i, mc) in ep.ch.iter().enumerate() {
                if let Some(mc) = mc { rx.set_cn0(i, mc.cn0); }
            }
            epochs += 1;
            // RTK raw data, once a GPS second (at the tick nearest it)
            if let Some((week, tow)) = rx.raw_epoch(&ep, &mut raw) {
                usb::send(&nav::nmea::sentence(format_args!("PGNSS,RAW,{},{:.0},{}", week, tow, raw.len())));
                for o in raw.iter() {
                    usb::send(&nav::nmea::sentence(format_args!("PGNSS,RAWS,{}{:02},{:.3},{:.4},{:.3},{:.1},{}",
                        if o.bds { 'C' } else if o.gal { 'E' } else { 'G' }, o.prn, o.pr_m, o.carr_cyc, o.doppler, o.cn0, o.lock_ticks)));
                }
            }
            if epochs % 10 == 0 {
                rx.use_galileo = GAL_ENABLE.load(core::sync::atomic::Ordering::Relaxed);
                rx.use_beidou = BDS_ENABLE.load(core::sync::atomic::Ordering::Relaxed);
                if rx.on_meas(&ep).is_some() {
                    last_fix = Some(Instant::now());
                    fixes_since_pred += 1;
                    if fixes_since_pred >= PREDICT_EVERY {
                        fixes_since_pred = 0;
                        send_predictions(&rx, ep.tick_id);
                    }
                }
                emit(&rx, last_fix);
                last_out = Instant::now();
            }
        }
        // 1 Hz NMEA even with nothing tracked (no ticks then; with ticks, every 10th sends)
        if last_out.elapsed() >= Duration::from_millis(1000) {
            emit(&rx, last_fix);
            last_out = Instant::now();
        }
        if !hot_reported && usb::connected() {
            // $PGNSS,HOT,<GPS ephemerides>,<Galileo ephemerides>,<saved GPS week>,<TOW>,<position 0/1>
            hot_reported = true;
            let (g, e, w, tow, p) = hot.unwrap_or((0, 0, 0, 0.0, false));
            usb::send(&nav::nmea::sentence(format_args!("PGNSS,HOT,{},{},{},{:.0},{},{}", g, e, w, tow, p as u8, rx.bds_eph_held())));
        }
        if !usb::connected() { hot_reported = false; }
        // hot-start save: every 30 s, when something changed (an ephemeris, a move > 100 m)
        if last_save.elapsed() >= SAVE_EVERY && rx.needs_save() {
            last_save = Instant::now();
            let sv = rx.snapshot();
            let ok = store.save(&sv, sbuf);
            let (g, e) = rx.eph_held();
            usb::send(&nav::nmea::sentence(format_args!("PGNSS,SAVE,{},{},{}", g, e, if ok { "OK" } else { "FAIL" })));
        }
        if last_gal_report.elapsed() >= Duration::from_secs(10) {
            last_gal_report = Instant::now();
            gal_report(&rx);
            bds_report(&rx);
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
            if let Some((cap, exclude, gal_exclude, gal_id, bds_exclude, bds_id)) = CAPTURE.take() {
                let recheck = CAPTURE.is_recheck();
                let mut hints = heapless::Vec::new();
                while let Ok(h) = BDS_RECHECK.try_receive() { let _ = hints.push(h); }
                let stage = if recheck { Stage::BdsCheck { prepared: 0, i: 0, search: None } }
                            else { Stage::Gps { prepared: 0, prn: 1, search: None } };
                job = Some(AcqJob {
                    cap, exclude, gal_exclude, gal_id, bds_exclude, bds_id, mean: 0.0, stage,
                    found: Candidates::new(), gal_found: 0, bds_found: 0, t0: Instant::now(), hints,
                });
                acq_t0 = Instant::now();
            }
        }
        if let Some(j) = job.as_mut() {
            match j.step(mem, fft, fft8k, &mut bm) {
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
                Done::Bds => {
                    // $PGNSS,BACQ,<seconds since the capture>,<found>
                    usb::send(&nav::nmea::sentence(format_args!("PGNSS,BACQ,{:.1},{}",
                        acq_t0.elapsed().as_millis() as f32 / 1000.0, j.bds_found)));
                }
                Done::BdsCheck => {
                    // $PGNSS,BCHKD,<seconds>,<rechecked>,<confirmed>
                    usb::send(&nav::nmea::sentence(format_args!("PGNSS,BCHKD,{:.1},{},{}",
                        acq_t0.elapsed().as_millis() as f32 / 1000.0, j.hints.len(), j.bds_found)));
                    ACQ_DONE.signal(());                  // the tracking task's capture is free again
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

/// Aiding: every visible satellite (above 10 deg) with an ephemeris that isn't tracked.
fn send_predictions(rx: &Receiver, tick_id: u32) {
    let gal_on = GAL_ENABLE.load(core::sync::atomic::Ordering::Relaxed);
    let bds_on = BDS_ENABLE.load(core::sync::atomic::Ordering::Relaxed);
    rx.predictions(tick_id, 10.0, |p| {
        let tracked = if p.bds { rx.is_tracked_bds(p.prn) } else { rx.is_tracked(p.gal, p.prn) };
        if !tracked && (!p.gal || gal_on) && (!p.bds || bds_on) { let _ = PRED.try_send(p); }
    });
}

/// $PGNSS,BDS,<prn>:<C/N0>:<frames ok>/<failed>:<eph 0/1>,...,OFF<m>   every 10 s
fn bds_report(rx: &Receiver) {
    let mut l: heapless::String<160> = heapless::String::new();
    let _ = core::fmt::Write::write_str(&mut l, "PGNSS,BDS");
    rx.bds_status(|prn, cn0, ok, bad, eph| {
        let _ = core::fmt::Write::write_fmt(&mut l, format_args!(",{}:{:.0}:{}/{}:{}", prn, cn0, ok, bad, eph as u8));
    });
    match rx.bds_offset() {
        Some(o) => { let _ = core::fmt::Write::write_fmt(&mut l, format_args!(",OFF{:.1}", o)); }
        None => { let _ = core::fmt::Write::write_str(&mut l, ",OFF"); }
    }
    usb::send(&nav::nmea::sentence(format_args!("{}", l)));
}

fn emit(rx: &Receiver, last_fix: Option<Instant>) {
    let valid = last_fix.is_some_and(|t| t.elapsed() < FIX_STALE);
    rx.nmea(state_name(), valid, |l| usb::send(l));
}

/// $PGNSS,GAL,<prn>:<C/N0>:<pages ok>/<pages failed>:<Viterbi order or ->:<ephemeris 0/1>,...,PG<ok>/<bad>,OFF<m>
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
    // page timing checked against position timing: PG<agreed>/<disagreed>@<page phase ms>
    // (the phase: where in each 2 s of GST the E1-B pages start, measured from fixes)
    let (pg_ok, pg_bad, phase) = rx.page_check();
    let _ = match phase {
        Some(p) => core::fmt::Write::write_fmt(&mut l, format_args!(",PG{}/{}@{:.3}", pg_ok, pg_bad, p * 1e3)),
        None => core::fmt::Write::write_fmt(&mut l, format_args!(",PG{}/{}@", pg_ok, pg_bad)),
    };
    // last field: the learned Galileo-GPS offset, m (blank until measured)
    let _ = match rx.gal_offset() {
        Some(o) => core::fmt::Write::write_fmt(&mut l, format_args!(",OFF{:.1}", o)),
        None => core::fmt::Write::write_str(&mut l, ",OFF"),
    };
    usb::send(&nav::nmea::sentence(format_args!("{}", l)));
}
