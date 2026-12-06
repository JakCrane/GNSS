#![no_std]
#![no_main]

mod commands;
mod config;
mod flash;
mod fpga;
mod usb;

use embassy_executor::Spawner;
use embassy_stm32::Config;
use core::fmt::Write as _;
use embassy_time::{Duration, Instant, Timer};
use heapless::String;
use embassy_futures::select::{select, Either};
use commands::{Cmd, CMDS};


#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    cortex_m::peripheral::SCB::sys_reset(); // reset rather than hang silently
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // Must be first, before any clock or peripheral is touched.
    commands::dfu::jump_if_requested();

    // The Cortex-M7's caches are off after reset and nothing else turns them on. Without
    // the instruction cache every fetch waits on flash, which made everything several
    // times slower. Nothing in this firmware uses DMA, so the data cache is safe too
    // (DMA + data cache would need cache cleaning/invalidating around each transfer).
    {
        let mut cp = cortex_m::Peripherals::take().unwrap();
        cp.SCB.enable_icache();
        cp.SCB.enable_dcache(&mut cp.CPUID);
    }

    let mut chip_config = Config::default();
    {
        use embassy_stm32::rcc::*;
        // Core 128 MHz from PLL1: HSI 64 MHz / 4 = 16 MHz ref, x16 = 256 MHz VCO, /2 = 128 MHz.
        // AHB 128 MHz, APBs 64 MHz. Scale2 allows 300/150/75 MHz (Scale3 caps AHB at 100).
        // USB runs on HSI48, trimmed from the USB start-of-frame by the CRS. SPI stays on
        // the 64 MHz HSI (spi123sel = PER), so SPI rates don't change with the core clock.
        chip_config.rcc.hsi = Some(HSIPrescaler::DIV1);
        chip_config.rcc.hsi48 = Some(Hsi48Config { sync_from_usb: true });
        chip_config.rcc.pll1 = Some(Pll {
            source: PllSource::HSI,
            prediv: PllPreDiv::DIV4,
            mul: PllMul::MUL16,
            fracn: None,
            divp: Some(PllDiv::DIV2),
            divq: None,
            divr: None,
        });
        chip_config.rcc.sys = Sysclk::PLL1_P;
        chip_config.rcc.ahb_pre = AHBPrescaler::DIV1;
        chip_config.rcc.apb1_pre = APBPrescaler::DIV2;
        chip_config.rcc.apb2_pre = APBPrescaler::DIV2;
        chip_config.rcc.apb3_pre = APBPrescaler::DIV2;
        chip_config.rcc.apb4_pre = APBPrescaler::DIV2;
        chip_config.rcc.voltage_scale = VoltageScale::Scale2;
        chip_config.rcc.mux.usbsel = mux::Usbsel::HSI48;
        chip_config.rcc.mux.spi123sel = mux::Saisel::PER;
    }
    let board = config::Board::new(embassy_stm32::init(chip_config));

    let mut fpga = fpga::Fpga::new(board.fpga);
    let mut flash = flash::Flash::new(board.flash);
    let usb::Usb { device, tx, rx } = usb::init(board.usb);
    
    spawner.spawn(usb::run(device).unwrap());
    spawner.spawn(usb::writer(tx).unwrap());
    spawner.spawn(commands::run(rx).unwrap());

    // Once at power-up: make sure the NOR holds our bitstream, then boot the FPGA from it.
    let written = {
        let held = fpga.hold_in_reset();
        let mut bus = flash.bus(&held);
        bus.ensure_image(fpga::BITSTREAM).await
    };
    let boot = fpga.hold_in_reset().boot_from_flash().await;

    // One of these per FPGA channel. All channels start held in reset until `ch`.
    let mut chans: [Chan; NCH] = core::array::from_fn(|_| Chan::new());
    let mut csign: f64 = 1.0;
    let mut tm = Timing::default();                                     // loop timing report
    let mut next_meas = Instant::now();          // when to next poll the measurement latch
    let mut last_tick: Option<u8> = None;        // tick count of the last snapshot sent
    let mut next_pass = Instant::now();          // earliest start of the next tracking pass
    let mut search: Option<Search> = None;       // code-phase search in progress (one channel)

    loop {
        // holds the main loop up until the terminal opens the port
        while !usb::connected() {
            Timer::after_millis(50).await;
        }
        Timer::after_millis(100).await;

        report_boot(&written, &boot).await;
        
        if let Ok(n) = fpga.num_channels().await {
            let mut l: String<32> = String::new();
            let _ = write!(l, "nch: {}\r\n", n);
            usb::send_wait(&l).await;
        }

        while usb::connected() {
            // A running search needs the per-dump passes too.
            let tracking = chans.iter().any(|c| c.trk.is_some()) || search.is_some();
            // Tracking: wake on the FPGA's IRQ line (some channel has an unread dump).
            // Otherwise: a status line from channel 0 every 100 ms, as before.
            // Passes are paced to at most one per PASS_MIN_US: each pass reads every channel,
            // and with 8 channels dumping at different moments the IRQ would otherwise start a
            // new pass the moment the last one ended, leaving no time for the USB writer task.
            let wait = async {
                if tracking { fpga.wait_irq().await; Timer::at(next_pass).await; }
                else        { Timer::after_millis(100).await; }
            };

            let ev = select(CMDS.receive(), wait).await;

            match ev {
                Either::First(Cmd::SetChannel { ch, prn, doppler }) => {
                    let Some(c) = chans.get_mut(ch as usize) else { continue };
                    c.trk = None;                                 // back to open loop
                    if search.as_ref().map(|s| s.ch) == Some(ch) { search = None; }   // re-pointed mid-search
                    c.prn = prn;
                    c.doppler = doppler;
                    let _ = fpga.select(ch).await;
                    let _ = fpga.set_channel(prn, doppler, false).await;
                    let mut l: String<64> = String::new();
                    let _ = write!(l, "ch: n={} prn {} doppler {}\r\n", ch, prn, doppler);
                    usb::send_wait(&l).await;
                }
                Either::First(Cmd::Capture) => dump_capture(&mut fpga).await,
                Either::First(Cmd::Track { ch, pll }) => {
                    let Some(c) = chans.get_mut(ch as usize) else { continue };
                    if search.as_ref().map(|s| s.ch) == Some(ch) { search = None; }   // tracking takes over
                    let mut t = fpga::Tracker::new(c.doppler, pll);
                    t.csign = csign;
                    c.trk = Some(t);
                    c.stream.clear();
                    c.tick = 0;
                    c.last_dump = None;
                    let mut l: String<48> = String::new();
                    let _ = write!(l, "trk: n={} on ({})\r\n", ch, if pll { "dll+pll" } else { "dll" });
                    usb::send_wait(&l).await;
                }
                Either::First(Cmd::Search { ch }) => {
                    let Some(c) = chans.get_mut(ch as usize) else { continue };
                    c.trk = None;
                    // Doesn't block: the tracking pass steps the search one dump at a time
                    // (see Search), so the other channels keep tracking meanwhile. The
                    // "search:" line goes out when it finishes (~12 s).
                    if let Some(old) = search.take() {
                        let mut l: String<48> = String::new();
                        let _ = write!(l, "search: n={} aborted\r\n", old.ch);
                        usb::send_wait(&l).await;
                    }
                    search = Some(Search::new(ch));
                }
                Either::First(Cmd::FlipCarrierSign) => {
                    csign = -csign;
                    for c in chans.iter_mut() {
                        if let Some(t) = c.trk.as_mut() { t.csign = csign; }
                    }
                    let mut l: String<32> = String::new();
                    let _ = write!(l, "csign: {:+}\r\n", csign);
                    usb::send_wait(&l).await;
                }
                Either::First(Cmd::SpiSpeed { mhz }) => {
                    let ok = fpga.set_spi_hz(mhz * 1_000_000).is_ok();
                    let mut l: String<48> = String::new();
                    let _ = write!(l, "spi: {} MHz {}\r\n", mhz, if ok { "ok" } else { "rejected" });
                    usb::send_wait(&l).await;
                }
                Either::First(Cmd::SpiTest { n }) => {
                    let t = Instant::now();
                    let (bad_id, bad_sel) = fpga.spi_test(n).await;
                    let us = t.elapsed().as_micros();
                    let mut l: String<96> = String::new();
                    let _ = write!(l, "spitest: n={} bad_id={} bad_sel={} ({} us/round)\r\n",
                                   n, bad_id, bad_sel, us / n.max(1) as u64);
                    usb::send_wait(&l).await;
                }
                Either::Second(()) if !tracking => {
                    // Not tracking: one status line from channel 0 (the per-channel path).
                    let _ = fpga.select(0).await;
                    if let Ok(cor) = fpga.read_correlators().await {
                        send_status_line(0, &cor, None);
                    }
                }
                Either::Second(()) => {
                    // One pass: every channel's results in one burst, every tracked channel
                    // with a new dump goes through its loops, and all the new NCO words go back
                    // in one burst (applied on the same FPGA clock at the end of that frame).
                    let pass_t = Instant::now();
                    next_pass = pass_t + Duration::from_micros(PASS_MIN_US);
                    let t = Instant::now();
                    let mut all = [0u8; fpga::RESULTS_BYTES * NCH];
                    if fpga.read_all_results(&mut all).await.is_err() { continue; }
                    tm.rd = tm.rd.max(t.elapsed().as_micros());

                    // Advance the code-phase search (if any) by this pass's dump.
                    let mut search_done = None;
                    if let Some(s) = search.as_mut() {
                        let i = s.ch as usize;
                        let cor = fpga::Correlators::parse(&all[i * fpga::RESULTS_BYTES..(i + 1) * fpga::RESULTS_BYTES]);
                        if let Some((samples, done)) = s.step(&cor) {
                            let _ = fpga.select(s.ch).await;
                            let _ = fpga.slew(samples).await;
                            if done {
                                search_done = Some(s.result());
                            } else if let Ok(n) = fpga.dump_count().await {
                                s.slewed_at = n;                  // dump n+1 straddles the slew
                            }
                        }
                    }
                    if let Some((ch, k, peak, mean)) = search_done {
                        search = None;
                        let mut l: String<96> = String::new();
                        let _ = write!(l, "search: n={} step {} peak {} mean {} ratio {:.1}\r\n",
                                       ch, k, peak, mean, peak as f64 / mean.max(1) as f64);
                        usb::send_wait(&l).await;
                    }

                    let mut nco = [0u8; 1 + 8 * NCH];        // [mask, code/carr words per channel]
                    for (i, c) in chans.iter_mut().enumerate() {
                        let Some(trk) = c.trk.as_mut() else { continue };
                        let raw: &[u8; fpga::RESULTS_BYTES] = all
                            [i * fpga::RESULTS_BYTES..(i + 1) * fpga::RESULTS_BYTES]
                            .try_into().unwrap();
                        let cor = fpga::Correlators::parse(raw);
                        // Channels dump at different moments: only feed a dump to the loops
                        // once. (A dump count that jumped by 2+ is a missed dump; the FLL
                        // notices from the count and skips that pair.)
                        if c.last_dump == Some(cor.dumps) { continue; }
                        c.last_dump = Some(cor.dumps);

                        let t = Instant::now();
                        trk.update(&cor);
                        tm.upd = tm.upd.max(t.elapsed().as_micros());
                        nco[0] |= 1 << i;
                        nco[1 + 8 * i..5 + 8 * i].copy_from_slice(&fpga::fword(trk.code_hz()).to_le_bytes());
                        nco[5 + 8 * i..9 + 8 * i].copy_from_slice(&fpga::fword(trk.carr_hz()).to_le_bytes());

                        let t = Instant::now();
                        push_stream(i as u8, &mut c.stream, raw);
                        tm.out = tm.out.max(t.elapsed().as_micros());
                        c.tick += 1;
                        if c.tick % 100 == 0 {
                            send_status_line(i as u8, &cor, Some(trk));
                        }
                    }
                    if nco[0] != 0 {
                        // only send up to the highest channel that changed
                        let last = 7 - nco[0].leading_zeros() as usize;
                        let t = Instant::now();
                        let _ = fpga.write_all_nco(&nco[..1 + 8 * (last + 1)]).await;
                        tm.wr = tm.wr.max(t.elapsed().as_micros());
                    }

                    // Timing report every 1000 passes: worst whole pass, worst burst read and
                    // NCO burst write, worst single tracker update and stream queueing.
                    {
                        tm.pass = tm.pass.max(pass_t.elapsed().as_micros());
                        tm.passes += 1;
                        if tm.passes % 1000 == 0 {
                            let (errs, cleared) = usb::take_errors();
                            let mut l: String<160> = String::new();
                            let _ = write!(l, "loop: pass max {} us | read all {} nco all {} | per ch: upd {} out {} us | dropped {} usb_err {} cleared {}\r\n",
                                           tm.pass, tm.rd, tm.wr, tm.upd, tm.out,
                                           usb::take_dropped(), errs, cleared);
                            usb::send_wait(&l).await;
                            tm = Timing { passes: tm.passes, ..Timing::default() };
                        }
                    }
                    if Instant::now() >= next_meas {
                        next_meas = Instant::now() + Duration::from_millis(50);
                        let mut m = [0u8; MEAS_BYTES];
                        if fpga.read_meas(&mut m).await.is_ok() && last_tick != Some(m[0]) {
                            last_tick = Some(m[0]);
                            send_meas_line(&m);
                        }
                    }
                    // Let the USB tasks run every pass, even when the next dump is already waiting.
                    embassy_futures::yield_now().await;
                }
            }
        }
    }
}

const NCH: usize = 8;      // must match the bitstream ("nch:" on connect)
const _: () = assert!(NCH <= fpga::MAX_CH, "regs.sv addresses at most 8 channels");
const MEAS_BYTES: usize = 1 + 5 * NCH;   // must match regs.sv
/// Shortest time between tracking passes. Every channel dumps once per ms, so passes just
/// under 1 ms apart see each dump once (at most one new dump per channel per pass, even with
/// the MCU's HSI clock ~1% off), and the gap leaves the USB writer task time to run.
const PASS_MIN_US: u64 = 900;

/// Worst-case times (us) since the last report.
#[derive(Default)]
struct Timing {
    pass: u64,     // a whole pass: burst read, loops, burst write
    rd: u64,       // burst read of every channel's results
    upd: u64,      // one tracker update (DLL/PLL maths)
    wr: u64,       // burst write of the NCO words
    out: u64,      // queueing one stream line
    passes: u32,
}
/// Streamed per dump: I_P (3 bytes), Q_P (3), dump count (1) - all the offline decoding uses.
/// (E and L still go out in the 10 Hz status lines.) 7 bytes instead of 19 keeps 8 channels
/// of 1 ms stream at ~115 kB/s of hex, which the USB link carries without dropping lines.
const STREAM_REC: usize = 7;
const STREAM_BYTES: usize = 10 * STREAM_REC;

/// Code-phase search on one channel, stepped by the tracking pass one dump at a time so the
/// other channels keep tracking. Same search as Fpga::code_search: slew the code half a chip,
/// skip the dump that straddled the slew, add up |P|^2 over SEARCH_DWELL dumps; 2046 steps
/// go once round the code period, then slew forward to the strongest step.
const SEARCH_STEP: u16 = 8;                      // samples: half a chip
const SEARCH_N: u16 = 16368 / SEARCH_STEP;       // 2046 steps = one full code period
const SEARCH_DWELL: u8 = 5;                      // dumps summed per step: 2046 x 6 ms = ~12 s a search

struct Search {
    ch: u8,
    k: u16,              // current step (0 = not started)
    slewed_at: u8,       // channel's dump count just after the last slew
    last: Option<u8>,    // dump count last looked at
    n: u8,               // dumps summed so far in this step
    p: u64,              // |P|^2 summed in this step
    best: (u16, u64),    // strongest step and its power
    total: u64,          // sum over all steps (for the mean)
}

impl Search {
    fn new(ch: u8) -> Self {
        Self { ch, k: 0, slewed_at: 0, last: None, n: 0, p: 0, best: (0, 0), total: 0 }
    }

    /// Feed the channel's latest results. Returns Some((samples, done)) when the caller must
    /// slew the code by `samples` (and, unless done, set `slewed_at` from the dump count).
    fn step(&mut self, c: &fpga::Correlators) -> Option<(u16, bool)> {
        if self.k == 0 {
            self.k = 1;
            return Some((SEARCH_STEP, false));
        }
        if self.last == Some(c.dumps) { return None; }        // no new dump on this channel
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
            // N steps took us a full period round, back to the start: slew on to the best one
            return Some((self.best.0 * SEARCH_STEP, true));
        }
        self.k += 1;
        Some((SEARCH_STEP, false))
    }

    /// (channel, best step, peak power, mean power)
    fn result(&self) -> (u8, u16, u64, u64) {
        (self.ch, self.best.0, self.best.1, self.total / SEARCH_N as u64)
    }
}

/// Everything the main loop keeps per FPGA channel.
struct Chan {
    prn: u8,
    doppler: f64,
    trk: Option<fpga::Tracker>,
    stream: heapless::Vec<u8, STREAM_BYTES>,
    tick: u32,
    last_dump: Option<u8>,      // dump count last fed to the tracker
}

impl Chan {
    fn new() -> Self {
        Self { prn: 0, doppler: 0.0, trk: None, stream: heapless::Vec::new(), tick: 0, last_dump: None }
    }
}

async fn dump_capture(fpga: &mut fpga::Fpga) {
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
/// channel's stream buffer; every 10 dumps, send them as one "P<ch> <hex>" line. Built
/// straight into a byte array: much faster than formatting character by character.
fn push_stream(ch: u8, stream: &mut heapless::Vec<u8, STREAM_BYTES>,
               raw: &[u8; fpga::RESULTS_BYTES]) {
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
fn send_status_line(ch: u8, c: &fpga::Correlators, trk: Option<&fpga::Tracker>) {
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
/// chip = 0..1022 (early replica), phase = fraction of that chip × 65536,
/// dumps = the channel's dump count at the tick.
fn send_meas_line(m: &[u8; MEAS_BYTES]) {
    let mut l: String<160> = String::new();
    let _ = write!(l, "meas: {}", m[0]);
    for ch in 0..NCH {
        let b = &m[1 + 5 * ch..6 + 5 * ch];
        let chip  = u16::from_le_bytes([b[0], b[1]]);
        let phase = u16::from_le_bytes([b[2], b[3]]);
        let _ = write!(l, " {} {} {}", chip, phase, b[4]);
    }
    let _ = l.push_str("\r\n");
    usb::send(&l);
}

async fn report_boot(written: &Result<bool, flash::FlashErr>,
                     boot: &Result<(), fpga::BootErr>) {
    let msg = match written {
        Ok(true) => "flash: rewritten\r\n",
        Ok(false) => "flash: already up to date\r\n",
        Err(flash::FlashErr::Spi) => "flash: SPI error\r\n",
        Err(flash::FlashErr::Timeout) => "flash: timeout\r\n",
        Err(flash::FlashErr::Verify) => "flash: verify failed\r\n",
    };
    usb::send_wait(msg).await;

    let msg = match boot {
        Ok(()) => "boot: DONE=1\r\n",
        Err(fpga::BootErr::InitTimeout) => "boot: INITN never went high\r\n",
        Err(fpga::BootErr::DoneTimeout) => "boot: DONE never went high\r\n",
    };
    usb::send_wait(msg).await;
}