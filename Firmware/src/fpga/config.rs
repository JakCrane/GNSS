use embassy_stm32::gpio::{Input, Level, Output, OutputOpenDrain, Pull, Speed};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::mode::Async;
use embassy_stm32::{bind_interrupts, interrupt};
use embassy_time::{Duration, Instant, Timer};
use embassy_stm32::mode::Blocking;
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use crate::config::FpgaPins;

// FPGA register map (must match Gateware/regs.sv)
const REG_ID:        u8 = 0x00;   // always reads ID_VALUE
const REG_STATUS:    u8 = 0x01;   // bit 0 = PLL lock, bit 1 = capture busy
const REG_CAP_CTRL:  u8 = 0x02;   // write bit 0 = 1: start a capture
const REG_CAP_DATA:  u8 = 0x03;   // each read = next captured byte
const REG_DUMPFLAGS: u8 = 0x04;   // bit i = channel i dumped since last read; reading clears
const REG_NCH:       u8 = 0x05;   // number of channels in this bitstream
const REG_ALLRES:    u8 = 0x06;   // streaming read: every channel's 25 result bytes, ch0 first (clears dump flags)
const REG_NCO_ALL:   u8 = 0x07;
const REG_RFCFG:     u8 = 0x08;   // write 4 bytes LE: one MAX2769 word {data[27:0], addr[3:0]}
const REG_CODEMEM:   u8 = 0x0C;   // write (streaming): selected channel's Galileo code memory   // streaming write: [mask] then code(4) carr(4) per channel
const REG_CH_SEL:    u8 = 0x0F;   // which channel 0x10..0x32 refer to
const REG_CH_CTRL:   u8 = 0x10;   // then PRN (0x11), code fword (0x12..15), carrier fword (0x16..19)
const REG_CODE:      u8 = 0x12;   // code fword, then carrier fword
const REG_SLEW:      u8 = 0x1A;   // u16 LE: delay the code by N samples
const REG_RESULTS:   u8 = 0x20;   // 6 x int24 LE (ie qe ip qp il ql) + dump count
const REG_DUMPCNT:   u8 = 0x32;   // 8-bit count of 1 ms dumps
const REG_CARRMEAS:  u8 = 0x0D;   // streaming read: carrier latch, tick count then per channel cycles (u24) + fraction (u16)
const REG_CAPTIME:   u8 = 0x0E;   // streaming read: last capture's start (tick count u8, samples after it u24)
const REG_MEAS:      u8 = 0x40;   // tick count, then per channel: chip (u16 LE), phase (u16 LE), dumps (u8)

const ID_VALUE:        u8 = 0x5A;
const STATUS_CAP_BUSY: u8 = 0x02;
const STATUS_RF_BUSY: u8 = 0x04;

/// MAX2769B register values (datasheet Table 6 / Table 7).
pub mod max2769 {
    /// CONF1 power-on default: LNAMODE = 00, "LNA selection gated by the antenna bias
    /// circuit": LNA1 unless an active antenna draws current (ANTFLAG), then LNA2.
    pub const CONF1_DEFAULT: u32 = 0xA2919A3;
    /// The same with LNAMODE (bits 14:13) = 01: LNA2 always. This board wires the antenna
    /// connector to LNA2 only (LNA1 is unconnected), so a passive antenna - which draws no
    /// bias current - otherwise gets the unconnected LNA1 and the receiver sees only noise.
    pub const CONF1_LNA2: u32 = (CONF1_DEFAULT & !(3 << 13)) | (1 << 13);
    const CHIPEN: u32 = 1 << 27;
    const IDLE: u32 = 1 << 26;

    /// Writes allowed from the command line. The FPGA's own clock comes from the MAX2769,
    /// so anything that could stop it (chip disable, idle, or the PLL / clock registers
    /// 3..9) is refused: it would take the FPGA - and this write path - down until a power
    /// cycle. CONF1..CONF3 (RF, IF filter, AGC, output format) only.
    pub fn safe(reg: u8, data: u32) -> bool {
        match reg {
            0 => data & CHIPEN != 0 && data & IDLE == 0 && data >> 28 == 0,
            1 | 2 => data >> 28 == 0,
            _ => false,
        }
    }
}
const CAP_START:       u8 = 0x01;

const SPI_READ_MASK: u8 = 0x7F;  // header bit 7 = 0: read
const SPI_WRITE_BIT: u8 = 0x80;  // header bit 7 = 1: write

/// Bytes in one correlator snapshot (REG_RESULTS..=REG_DUMPCNT).
/// 6 x int24 (E, P, L as I, Q) + dump count + 2 x int24 (Galileo data prompt I, Q; 0 for GPS).
pub const RESULTS_BYTES: usize = 25;

/// Most channels a bitstream can have (regs.sv: sel is 4 bits).
pub const MAX_CH: usize = 16;
/// Longest SPI frame: header + every channel's results (152 bytes at 8 channels).
const MAX_FRAME: usize = 1 + MAX_CH * RESULTS_BYTES;
/// SPI clock: the FPGA's SPI slave runs on SCK itself (Gateware/mcu_spi.sv, mode 1), so
/// 16 MHz = the 64 MHz kernel clock / 4. Between bytes the MCU leaves SPI_GAP SCK periods
/// idle (CFG2.MIDI) for the FPGA's register block to prepare the next byte: simulated
/// (Gateware/sim/spi) good at 4 and up, so 8 leaves a 2x margin. 1 us per byte, twice the
/// old 4 MHz link (which needed no gap) - room for 16 channels.
const SPI_MAX_HZ: u32 = 16_000_000;
const SPI_GAP: u8 = 8;

bind_interrupts!(struct Irqs {
    EXTI15_10 => exti::InterruptHandler<interrupt::typelevel::EXTI15_10>;
});

pub struct Fpga {
    programn: OutputOpenDrain<'static>, // PB13, has a 4.7k pull-up
    initn: Input<'static>,              // PB12
    done: Input<'static>,               // PB14
    cfg: [Output<'static>; 3],          // PB15, PD8, PD9
    irq: ExtiInput<'static, Async>,     // PC10: FPGA mcu_irq, high while any channel has an unread dump
    // Blocking SPI: for 2-20 byte transfers DMA setup cost more than it saved (tested).
    // The functions using it stay `async`, which costs nothing and leaves the door open.
    spi: Spi<'static, Blocking, spi::mode::Master>,
    cs: Output<'static>,
}

impl Fpga {
    /// Take the pins. Hold PROGRAMN low from the start, so the FPGA stays
    /// off the flash bus until we deliberately boot it.
    pub fn new(pins: FpgaPins) -> Self {
        let mut spi_cfg = spi::Config::default();
        spi_cfg.frequency = Hertz(SPI_MAX_HZ);
        spi_cfg.mode = spi::MODE_1;
        spi_cfg.miso_pull = Pull::Down;

        Self {
            programn: OutputOpenDrain::new(pins.programn, Level::Low, Speed::Low),
            initn: Input::new(pins.initn, Pull::None),
            done: Input::new(pins.done, Pull::None),
            cfg: [
                Output::new(pins.cfg0, Level::Low, Speed::Low),
                Output::new(pins.cfg1, Level::Low, Speed::Low),
                Output::new(pins.cfg2, Level::Low, Speed::Low)
            ],
            irq: ExtiInput::new(pins.irq, pins.irq_exti, Pull::Down, Irqs),
            spi: {
                let mut s = Spi::new_blocking(pins.spi, pins.sck, pins.mosi, pins.miso, spi_cfg);
                // An empty embassy transfer sets 8-bit frames and enables the SPI, which
                // `fifo_transfer` then relies on.
                let _ = s.blocking_transfer_in_place::<u8>(&mut []);
                set_gap();
                s
            },
            cs: Output::new(pins.cs, Level::High, Speed::Low),
        
        }
    }

    /// The guard from before: PROGRAMN low while it lives.
    pub fn hold_in_reset(&mut self) -> HeldInReset<'_> {
        self.programn.set_low();
        cortex_m::asm::delay(64_000); // busy-wait of 1ms
        HeldInReset { fpga: self }
    }


    /// For a `status` command: (INITN, DONE, IRQ) levels.
    pub fn status(&self) -> (bool, bool, bool) {
        let initn: bool = self.initn.is_high();
        let done: bool = self.done.is_high();
        let irq: bool = self.irq.is_high();
        (initn, done, irq)
    }

    /// Wait for the IRQ pin to change, for the blink test.
    pub async fn wait_irq_change(&mut self) -> bool {
        let previous_value = self.irq.is_high();
        while previous_value == self.irq.is_high() {
            Timer::after_millis(10).await;
        }
        !previous_value
    }

    /// One SPI frame: CS low, `buf` out and replaced by what came back, CS high.
    async fn command(&mut self, buf: &mut [u8]) -> Result<(), spi::Error> {
        self.cs.set_low();
        let r = fifo_transfer(buf);
        // Fallback if fifo_transfer ever misbehaves: embassy's byte-at-a-time version.
        // let r = self.spi.blocking_transfer_in_place(buf);
        self.cs.set_high();
        r
    }

    pub async fn read_regs(&mut self, addr: u8, out: &mut [u8]) -> Result<(), spi::Error> {
        let mut buf = [0u8; MAX_FRAME];
        let n = out.len() + 1;
        buf[0] = addr & SPI_READ_MASK; // msb 0 = read (safeguard)
        self.command(&mut buf[..n]).await?;
        out.copy_from_slice(&buf[1..n]);       // keep everything after the header
        Ok(())
    }

    pub async fn write_regs(&mut self, addr: u8, data: &[u8]) -> Result<(), spi::Error> {
        let mut buf = [0u8; MAX_FRAME];
        let n = data.len() + 1;
        buf[0] = addr | SPI_WRITE_BIT;
        buf[1..n].copy_from_slice(data);
        self.command(&mut buf[..n]).await
    }

    pub async fn capture(&mut self) -> Result<(), CaptureErr> {
        self.write_regs(REG_CAP_CTRL, &[CAP_START]).await?;
        let start = Instant::now();
        loop {
            let mut status = [0u8; 1];
            self.read_regs(REG_STATUS, &mut status).await?;
            if status[0] & STATUS_CAP_BUSY == 0 {
                return Ok(());
            }
            if start.elapsed() > Duration::from_millis(100) {
                return Err(CaptureErr::Timeout);
            }
            Timer::after_millis(1).await;
        }
    }

    /// Write one MAX2769 register (`reg` 0..9, 28-bit `data`) through the FPGA's 3-wire
    /// master. Waits for any previous word to finish (each takes ~36 us).
    pub async fn rf_write(&mut self, reg: u8, data: u32) -> Result<(), spi::Error> {
        let start = Instant::now();
        loop {
            let mut st = [0u8; 1];
            self.read_regs(REG_STATUS, &mut st).await?;
            if st[0] & STATUS_RF_BUSY == 0 { break; }
            if start.elapsed() > Duration::from_millis(5) { return Err(spi::Error::Overrun); }
            Timer::after_micros(20).await;
        }
        let word = (data << 4) | (reg as u32 & 0xF);
        self.write_regs(REG_RFCFG, &word.to_le_bytes()).await
    }

    /// Part of the selected channel's Galileo code memory: `bytes` = (E1-C, E1-B) byte pairs
    /// starting at word `word` (see nav::galileo::code_image). Hold the channel in reset.
    pub async fn load_code(&mut self, word: u16, bytes: &[u8]) -> Result<(), spi::Error> {
        let mut b = [0u8; MAX_FRAME - 1];
        let n = bytes.len().min(MAX_FRAME - 3) & !1;
        b[0] = word as u8;
        b[1] = (word >> 8) as u8;
        b[2..2 + n].copy_from_slice(&bytes[..n]);
        self.write_regs(REG_CODEMEM, &b[..2 + n]).await
    }

    /// Bytes of code memory `load_code` takes per frame.
    pub const CODE_CHUNK: usize = (MAX_FRAME - 3) & !1;

    /// Release channel `ch` from reset and start a capture straight after, timing the gap
    /// with the CPU cycle counter (interrupts off for the ~15 us). Returns the gap in
    /// seconds: the capture started that long after the channel's code started at chip 0.
    /// (Both events also lag their CS edge by a few FPGA clocks; those constant parts
    /// cancel to within a fraction of a chip.) The channel must already be configured and
    /// held in reset with `set_channel(.., hold_reset = true, ..)`.
    pub fn release_then_capture(&mut self, ch: u8, prn: u8, gal: bool) -> Result<f64, spi::Error> {
        cortex_m::interrupt::free(|_| {
            // frame 1: select + CTRL (reset off) + PRN, same code/carrier words as before
            let mut b1 = [0u8; 4];
            b1[0] = REG_CH_SEL | SPI_WRITE_BIT;
            b1[1] = ch;
            b1[2] = (gal as u8) << 1;
            b1[3] = prn;
            self.cs.set_low();
            let r1 = fifo_transfer(&mut b1);
            self.cs.set_high();
            let t1 = cortex_m::peripheral::DWT::cycle_count();
            // frame 2: capture start
            let mut b2 = [REG_CAP_CTRL | SPI_WRITE_BIT, CAP_START];
            self.cs.set_low();
            let r2 = fifo_transfer(&mut b2);
            self.cs.set_high();
            let t2 = cortex_m::peripheral::DWT::cycle_count();
            r1?;
            r2?;
            Ok(t2.wrapping_sub(t1) as f64 / crate::CPU_HZ as f64)
        })
    }

    /// Start a capture without waiting for it (see `capture_busy`).
    pub async fn capture_start(&mut self) -> Result<(), spi::Error> {
        self.write_regs(REG_CAP_CTRL, &[CAP_START]).await
    }

    /// Is a capture still being recorded?
    pub async fn capture_busy(&mut self) -> Result<bool, spi::Error> {
        let mut status = [0u8; 1];
        self.read_regs(REG_STATUS, &mut status).await?;
        Ok(status[0] & STATUS_CAP_BUSY != 0)
    }

    pub async fn capture_read(&mut self, out: &mut [u8]) -> Result<(), spi::Error> {
        self.read_regs(REG_CAP_DATA, out).await
    }

    /// Configure the selected channel for a PRN at a given Doppler (Hz). `gal`: Galileo E1
    /// mode (codes from the channel's code memory, BOC, 4 ms dumps); else GPS L1 C/A.
    /// All registers land together when CS goes high.
    pub async fn set_channel(&mut self, prn: u8, doppler_hz: f64, hold_reset: bool, gal: bool) -> Result<(), spi::Error> {
        self.set_channel_b(prn, doppler_hz, hold_reset, gal, false).await
    }

    /// As `set_channel`, with BeiDou B1C mode (`bds`: 10230-chip codes from the memory).
    pub async fn set_channel_b(&mut self, prn: u8, doppler_hz: f64, hold_reset: bool, gal: bool, bds: bool) -> Result<(), spi::Error> {
        let carr = fword(F_IF + doppler_hz).to_le_bytes();
        let code = fword(CHIP_RATE * (1.0 + doppler_hz / F_L1)).to_le_bytes();

        let mut b = [0u8; 10];
        b[0] = hold_reset as u8 | (gal as u8) << 1 | (bds as u8) << 2;   // 0x10 CTRL: reset, Galileo, BeiDou
        b[1] = prn;                         // 0x11 PRN
        b[2..6].copy_from_slice(&code);     // 0x12..0x15
        b[6..10].copy_from_slice(&carr);    // 0x16..0x19
        self.write_regs(REG_CH_CTRL, &b).await
    }

    pub async fn dump_count(&mut self) -> Result<u8, spi::Error> {
        let mut c = [0u8; 1];
        self.read_regs(REG_DUMPCNT, &mut c).await?;
        Ok(c[0])
    }

    pub async fn num_channels(&mut self) -> Result<u8, spi::Error> {
        let mut b = [0u8; 1];
        self.read_regs(REG_NCH, &mut b).await?;
        Ok(b[0])
    }

    /// Point the 0x10..0x32 window at channel `ch`.
    pub async fn select(&mut self, ch: u8) -> Result<(), spi::Error> {
        self.write_regs(REG_CH_SEL, &[ch]).await
    }

    /// Which channels have dumped since the last call (bit i = channel i).
    pub async fn dump_flags(&mut self) -> Result<u8, spi::Error> {
        let mut b = [0u8; 1];
        self.read_regs(REG_DUMPFLAGS, &mut b).await?;
        Ok(b[0])
    }

    /// Change the MCU<->FPGA SPI clock (the H7 divides its 64 MHz kernel clock by a
    /// power of two, so 1, 2 or 4 MHz are exact). Above 4 MHz the FPGA can't keep up.
    pub fn set_spi_hz(&mut self, hz: u32) -> Result<(), ()> {
        if hz > SPI_MAX_HZ {
            return Err(());
        }
        let mut cfg = self.spi.get_current_config();
        cfg.frequency = Hertz(hz);
        let r = self.spi.set_config(&cfg);
        set_gap();
        r
    }

    /// Bus integrity test, `n` rounds. Each round reads the ID register (checks MISO)
    /// and writes then reads back CH_SEL (checks MOSI and MISO). Returns the number of
    /// (bad ID reads, bad CH_SEL read-backs). Leaves channel 0 selected.
    pub async fn spi_test(&mut self, n: u32) -> (u32, u32) {
        let (mut bad_id, mut bad_sel) = (0, 0);
        for k in 0..n {
            let mut b = [0u8; 1];
            if self.read_regs(REG_ID, &mut b).await.is_err() || b[0] != ID_VALUE {
                bad_id += 1;
            }
            let v = (k % 8) as u8;
            let _ = self.write_regs(REG_CH_SEL, &[v]).await;
            if self.read_regs(REG_CH_SEL, &mut b).await.is_err() || b[0] != v {
                bad_sel += 1;
            }
        }
        let _ = self.select(0).await;
        (bad_id, bad_sel)
    }

    /// Wait until at least one channel has an unread dump (the FPGA's mcu_irq line).
    /// Returns at once if one is already waiting.
    pub async fn wait_irq(&mut self) {
        self.irq.wait_for_high().await;
    }

    /// Every channel's correlators in one SPI frame (out.len() = RESULTS_BYTES * channels),
    /// channel 0 first, each in the 0x20..0x38 layout. Also clears the dump flags / IRQ.
    pub async fn read_all_results(&mut self, out: &mut [u8]) -> Result<(), spi::Error> {
        self.read_regs(REG_ALLRES, out).await
    }

    /// New NCO words for several channels in one SPI frame. buf = [mask, then for each
    /// channel 0..n: code fword (4, LE), carrier fword (4, LE)]; only channels whose mask
    /// bit is set change, all on the same FPGA clock at the end of the frame.
    pub async fn write_all_nco(&mut self, buf: &[u8]) -> Result<(), spi::Error> {
        self.write_regs(REG_NCO_ALL, buf).await
    }

    /// Poll until at least one channel has dumped; returns which ones.
    pub async fn wait_dump_flags(&mut self) -> Result<u8, spi::Error> {
        loop {
            let f = self.dump_flags().await?;
            if f != 0 {
                return Ok(f);
            }
            Timer::after_micros(20).await;
        }
    }
    
    /// Delay the local code by `samples` (1 sample = 1/16 chip).
    pub async fn slew(&mut self, samples: u32) -> Result<(), spi::Error> {
        self.write_regs(REG_SLEW, &samples.to_le_bytes()[..3]).await
    }

    pub async fn wait_dumps(&mut self, n: u8) -> Result<(), spi::Error> {
        let start = self.dump_count().await?;
        while self.dump_count().await?.wrapping_sub(start) < n {
            Timer::after_micros(100).await;
        }
        Ok(())
    }
    
    pub async fn wait_new_dump(&mut self, last: u8) -> Result<(), spi::Error> {
        while self.dump_count().await? == last {
            Timer::after_micros(20).await;
        }
        Ok(())
    }

    /// Step through the whole code in half-chip steps, measuring prompt power
    /// at each. Leaves the channel at the best position.
    /// Returns (best step, best power, mean power).
    pub async fn code_search(&mut self, dwell: u8) -> Result<(u16, u64, u64), spi::Error> {
        const STEP: u16 = 8;                   // half a chip
        const N: u16 = 16368 / STEP;           // 2046 steps = one full code period
        let mut best = (0u16, 0u64);
        let mut total = 0u64;

        for k in 1..=N {
            self.slew(STEP as u32).await?;
            self.wait_dumps(1).await?;         // this dump straddled the slew: skip it
            let mut p = 0u64;
            for _ in 0..dwell {
                self.wait_dumps(1).await?;
                let c = self.read_correlators().await?;
                p += (c.ip as i64 * c.ip as i64 + c.qp as i64 * c.qp as i64) as u64;
            }
            total += p;
            if p > best.1 { best = (k, p); }
        }

        // N steps took us a full period round, back to the start; slew forward to the best one
        self.slew((best.0 * STEP) as u32).await?;
        self.wait_dumps(2).await?;
        Ok((best.0, best.1, total / N as u64))
    }
        
    /// Set absolute code rate (chips/s) and carrier frequency (Hz at IF).
    pub async fn set_nco(&mut self, code_hz: f64, carr_hz: f64) -> Result<(), spi::Error> {
        let mut b = [0u8; 8];
        b[0..4].copy_from_slice(&fword(code_hz).to_le_bytes());   // 0x12..0x15
        b[4..8].copy_from_slice(&fword(carr_hz).to_le_bytes());   // 0x16..0x19
        self.write_regs(REG_CODE, &b).await
    }

    pub async fn read_correlators_raw(&mut self, s: &mut [u8; RESULTS_BYTES]) -> Result<Correlators, spi::Error> {
        self.read_regs(REG_RESULTS, s).await?;
        Ok(Correlators::parse(s))
    }

    pub async fn read_correlators(&mut self) -> Result<Correlators, spi::Error> {
        let mut s = [0u8; RESULTS_BYTES];
        self.read_correlators_raw(&mut s).await
    }

    pub async fn read_meas(&mut self, out: &mut [u8]) -> Result<(), spi::Error> {
        self.read_regs(REG_MEAS, out).await
    }

    /// When the last capture started: (tick count, samples after that tick).
    pub async fn read_captime(&mut self) -> Result<(u8, u32), spi::Error> {
        let mut b = [0u8; 4];
        self.read_regs(REG_CAPTIME, &mut b).await?;
        Ok((b[0], u32::from_le_bytes([b[1], b[2], b[3], 0])))
    }

    /// The carrier-phase latch taken at the same tick as `read_meas` (RTK).
    pub async fn read_carr(&mut self, out: &mut [u8]) -> Result<(), spi::Error> {
        self.read_regs(REG_CARRMEAS, out).await
    }
}

/// Full-duplex transfer on SPI1 that keeps the TX FIFO topped up, so bytes go out back
/// to back. embassy's blocking driver sends one byte, waits for it to come all the way
/// back, then sends the next; that left a ~4 us gap after every 4 us byte at 2 MHz.
///
/// Uses the SPI1 registers directly (the `Spi` object still owns the pins and did the
/// configuration). At most `AHEAD` bytes are in flight, well inside the 16-byte RX FIFO,
/// so it can't overrun even if an interrupt delays us.
/// The inter-byte gap (see SPI_GAP): CFG2 can only change while the SPI is disabled.
fn set_gap() {
    use embassy_stm32::pac;
    let r = pac::SPI1;
    let on = r.cr1().read().spe();
    r.cr1().modify(|w| w.set_spe(false));
    r.cfg2().modify(|w| w.set_midi(SPI_GAP));
    if on { r.cr1().modify(|w| w.set_spe(true)); }
}

fn fifo_transfer(buf: &mut [u8]) -> Result<(), spi::Error> {
    use embassy_stm32::pac;
    const AHEAD: usize = 8;
    let r = pac::SPI1;

    if !r.cr1().read().spe() {
        r.cr1().modify(|w| w.set_spe(true));      // set_spi_hz may have turned it off
    }
    while r.sr().read().rxp() {
        let _ = r.rxdr32().read();                 // nothing stale left from before
    }

    let n = buf.len();
    let (mut tx, mut rx) = (0usize, 0usize);
    // Safety net: a 33-byte frame takes ~130 us at 2 MHz. If the peripheral ever stops
    // answering, give up after ~5 ms instead of hanging the whole firmware.
    let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_millis(5);
    while rx < n {
        if embassy_time::Instant::now() > deadline {
            return Err(spi::Error::ModeFault);
        }
        let sr = r.sr().read();
        if sr.ovr() {
            r.ifcr().write(|w| w.set_ovrc(true));
            return Err(spi::Error::Overrun);
        }
        if tx < n && tx - rx < AHEAD && sr.txp() {
            // 8-bit write: one byte into the FIFO, not four
            unsafe { core::ptr::write_volatile(r.txdr32().as_ptr() as *mut u8, buf[tx]) };
            r.cr1().modify(|w| w.set_cstart(true));
            tx += 1;
        }
        if sr.rxp() {
            buf[rx] = unsafe { core::ptr::read_volatile(r.rxdr32().as_ptr() as *const u8) };
            rx += 1;
        }
    }
    Ok(())
}

pub enum BootErr { InitTimeout, DoneTimeout }

pub const CAPTURE_BYTES: usize = 32768;

pub(crate) const FS: f64 = 16.368e6;
pub(crate) const F_IF: f64 = 4.092e6;
pub(crate) const CHIP_RATE: f64 = 1.023e6;
pub(crate) const F_L1: f64 = 1575.42e6;

/// Frequency (Hz) -> 32-bit NCO frequency word at the 16.368 MHz sample clock.
pub(crate) fn fword(f_hz: f64) -> u32 {
    (f_hz / FS * 4294967296.0 + 0.5) as u32
}

fn i24(b: &[u8]) -> i32 {
    let sign = if b[2] & 0x80 != 0 { 0xFF } else { 0x00 };
    i32::from_le_bytes([b[0], b[1], b[2], sign])
}

pub struct Correlators {
    pub ie: i32, pub qe: i32,
    pub ipd: i32, pub qpd: i32,     // Galileo data (E1-B) prompt; 0 for GPS channels
    pub ip: i32, pub qp: i32,
    pub il: i32, pub ql: i32,
    pub dumps: u8,
}

impl Correlators {
    /// One channel's result bytes (6 x int24 LE + dump count, then the Galileo data prompt), as read from
    /// 0x20..0x38 or one channel's slice of the 0x06 burst.
    pub fn parse(s: &[u8]) -> Self {
        Correlators {
            ie: i24(&s[0..]),  qe: i24(&s[3..]),
            ip: i24(&s[6..]),  qp: i24(&s[9..]),
            il: i24(&s[12..]), ql: i24(&s[15..]),
            dumps: s[18],
            ipd: if s.len() >= 25 { i24(&s[19..]) } else { 0 },
            qpd: if s.len() >= 25 { i24(&s[22..]) } else { 0 },
        }
    }
}

pub enum CaptureErr { Spi, Timeout }

impl From<spi::Error> for CaptureErr {
    fn from(_: spi::Error) -> Self { CaptureErr::Spi }
}

pub struct HeldInReset<'fpga_lifetime> {
    fpga: &'fpga_lifetime mut Fpga,
}

impl Drop for HeldInReset<'_> {
    fn drop(&mut self) {
        self.fpga.programn.set_high();
    }
}

impl HeldInReset<'_> {

    pub fn status(&self) -> (bool, bool, bool) { // forwarding of method for when borrowed to be held
        self.fpga.status()
    }
    /// Set CFG[2:0] to Master SPI, release PROGRAMN, then wait for
    /// INITN high and DONE high (each with a timeout). Returns which step failed.
    pub async fn boot_from_flash(self) -> Result<(), BootErr> {
        self.fpga.cfg[0].set_low();
        self.fpga.cfg[1].set_high();
        self.fpga.cfg[2].set_low();

        self.fpga.programn.set_high();

        let start = Instant::now();
        while self.fpga.initn.is_low() {
            if start.elapsed() > Duration::from_millis(50) {
                return Err(BootErr::InitTimeout);
            }
            Timer::after_micros(100).await;
        }
        let start = Instant::now();
        // Loading takes ~2.4 s for the 16-channel bitstream (720 KB compressed, at the ECP5's
        // default master SPI clock): the old 2 s limit gave up just before DONE.
        while self.fpga.done.is_low() {
            if start.elapsed() > Duration::from_secs(10) {
                return Err(BootErr::DoneTimeout);
            }
            Timer::after_micros(100).await;
        }
        Ok(())
    }

}
