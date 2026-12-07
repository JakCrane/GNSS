//! GPS L1 C/A receiver firmware (STM32H743 + ECP5 correlators + MAX2769).
//!
//! At power-up it runs on its own ("auto" mode): captures raw samples, finds GPS L1 C/A
//! and Galileo E1 satellites (FFT acquisition), lines up / code-searches and tracks up to
//! 8, decodes their navigation data and prints a position once a second over the USB
//! serial port as NMEA 0183 (talker GP while GPS-only, GN once Galileo is in the fix):
//!   $GxGGA  time, position, fix quality, satellites used, HDOP, altitude (ellipsoidal)
//!   $GPGSA / $GAGSA  each system's satellites used, PDOP / HDOP / VDOP
//!   $GPGSV / $GAGSV  satellites tracked: PRN, elevation, azimuth, C/N0
//!   $GxRMC  time, date, position, speed, course
//!   $PGNSS,STAT,<ACQ|SRCH|TRK|MAN>,<GPS tracked>,<with eph>,<used>,<GAL tracked>,<with eph>,<used>
//!   $PGNSS,ACQ,<seconds>,<found>,<prn:ratio>...   after each GPS acquisition
//!   $PGNSS,GACQ,<seconds>,<found>                  after each Galileo acquisition
//!   $PGNSS,GSRCH,<prn>,<ratio>,<TRK|FAIL>          a Galileo channel's window search
//!   $PGNSS,GFL,<prn>,<try>,<Hz>                    Galileo false lock (125 Hz off) seen,
//!                                                  carrier moved (try 1: +125 Hz, 2: -125 Hz)
//!   $PGNSS,GAL,<prn>:<C/N0>:<pages ok>/<failed>:<Viterbi order>:<eph>,...,OFF<m>   every 10 s
//!                                                  PG<ok>/<bad>@<ms>: Galileo page timing (used
//!                                                  for fixes before any position) agreeing with
//!                                                  position timing, and where in each 2 s the
//!                                                  E1-B pages start (measured) - <bad> should
//!                                                  stop growing once <ms> is measured
//!   $PGNSS,HOT,<GPS eph>,<Galileo eph>,<saved week>,<saved TOW>,<position 0/1>   at connect:
//!                                                  what the hot-start store held at power-up
//!   $PGNSS,SAVE,<GPS eph>,<Galileo eph>,<OK|FAIL>  hot-start state saved (every 30 s if changed)
//!   $PGNSS,ASRCH,<prn>,<ratio>,<TRK|FAIL>          a GPS satellite lined up by aiding
//!   $PGNSS,BACQ,<seconds>,<found>                  BeiDou B1C search of a capture finished
//!   $PGNSS,BCHK,<prn>,<ratio>,<Doppler>,<OK|MISS>  a BeiDou satellite seen by a (minutes-long)
//!                                                  full search, looked for again in a fresh
//!                                                  capture near its Doppler; OK -> lined up
//!   $PGNSS,BCHKD,<seconds>,<rechecked>,<confirmed> that recheck capture finished
//!   $PGNSS,BFL,<prn>,<try>,<Hz>,<C/N0>             a BeiDou channel read weak after locking:
//!                                                  carrier moved (tries 1-4: +25, -25, +50,
//!                                                  -50 Hz from where it locked; 5: back,
//!                                                  given up) - a false lock / start error
//!   $PGNSS,BTRK,<prn>,<F|P>,<|P|>,<|E|>,<|L|>,<lock>,<Doppler>,<E-L>,<C/N0>   BeiDou loop
//!                                                  diagnostics, 2 per second per channel:
//!                                                  F = FLL pull-in, P = PLL; lock ~1 = phase
//!                                                  locked; |E| ~ |L| < |P| = on the code peak
//!   $PGNSS,BSRCH,<prn>,<ratio>,<TRK|FAIL>          a BeiDou satellite's code window search
//!   $PGNSS,BDS,<prn>:<C/N0>:<frames ok>/<failed>:<eph>,...,OFF<m>   every 10 s (B-CNAV1 decoding)
//!   ($PGNSS,HOT gains a last field: BeiDou ephemerides; $GBGSV / $GBGSA: BeiDou satellites)
//!   $PGNSS,RAW,<GPS week>,<second of week>,<n>     RTK raw epoch (1 Hz, at a whole GPS second),
//!   $PGNSS,RAWS,<G|E><prn>,<pseudorange m>,<carrier cycles>,<Doppler Hz>,<C/N0>,<lock 0.1 s>
//!                                                  then n of these; Sims/rinex.py makes RINEX
//!   $PGNSS,LOOP,<worst pass us>,<burst read us>,<NCO write us>,<dropped lines>,<stack never used, bytes>
//!                                                  every 10 s
//! At connect: "flash:", "boot:", "rf:", "stack: <free> of <size> bytes never used", and after a
//! crash "crash: ..." (panic location, or HardFault PC: look it up with addr2line on the ELF).
//! Any terminal works (USB CDC: baud rate is ignored). The navigation maths lives in the
//! `nav` crate (host-tested against recorded runs: nav/tests/).
//!
//! Commands (type them, Enter):
//!   auto on | auto off     receiver on its own / channels driven by hand (track.py sends
//!                          auto off; ch, srch, trk, cap do too; closing the port: auto on)
//!   ch <n> <prn> <doppler>, srch <n>, trk <n> [pll], cap, csign, spi <MHz>, spitest [n]
//!   gal on | gal off       Galileo E1 search / tracking / use in the fix (on at power-up)
//!   cand <prn> <doppler> [force]   (testing) hand the auto channel manager a satellite
//!   gcand <prn> <doppler> <code phase>   (testing) the same for Galileo
//!   lna 2 | lna auto       MAX2769 LNA: always LNA2 (set at boot; the only input wired to
//!                          the antenna) / the chip default (LNA1 unless an active antenna)
//!   rf <reg> <hex>         write a MAX2769 register (CONF1..CONF3 only)
//!   dfu                    reboot into the USB bootloader (flash.sh does this)

#![no_std]
#![no_main]

mod commands;
mod config;
mod diag;
mod flash;
mod fpga;
mod navtask;
mod shared;
mod tracking;
mod usb;

use embassy_executor::{InterruptExecutor, Spawner};
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::Config;

/// Core clock (main's RCC setup: PLL1 400 MHz).
pub const CPU_HZ: u32 = 400_000_000;

/// The tracking task's executor: runs from the (otherwise unused) UART4 interrupt, so it
/// pre-empts everything in thread mode (the nav task's acquisition and fixes, USB).
static EXECUTOR_HIGH: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
unsafe fn UART4() {
    unsafe { EXECUTOR_HIGH.on_interrupt() }
}


#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    diag::on_panic(info) // record where (reported at the next connect), then reset
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // Must be first, before any clock or peripheral is touched.
    commands::dfu::jump_if_requested();
    diag::paint_stack();
    let crash = diag::take_crash();

    // The Cortex-M7's caches are off after reset and nothing else turns them on. Without
    // the instruction cache every fetch waits on flash, which made everything several
    // times slower. Nothing in this firmware uses DMA, so the data cache is safe too
    // (DMA + data cache would need cache cleaning/invalidating around each transfer).
    {
        let mut cp = cortex_m::Peripherals::take().unwrap();
        cp.SCB.enable_icache();
        cp.SCB.enable_dcache(&mut cp.CPUID);
        // CPU cycle counter: times the Galileo reference-channel / capture sequence
        cp.DCB.enable_trace();
        cp.DWT.enable_cycle_counter();
    }

    let mut chip_config = Config::default();
    {
        use embassy_stm32::rcc::*;
        // Core 400 MHz from PLL1: HSI 64 MHz / 4 = 16 MHz ref, x50 = 800 MHz VCO, /2 = 400 MHz.
        // AHB 200 MHz, APBs 100 MHz: the limits at VOS1 (Scale1), valid on every H743
        // revision. Acquisition and the nav maths are CPU-bound: ~3x faster than at 128 MHz,
        // for roughly 100-150 mA more. USB runs on HSI48, trimmed from the USB start-of-frame
        // by the CRS. SPI stays on the 64 MHz HSI (spi123sel = PER), so SPI rates don't
        // change with the core clock.
        chip_config.rcc.hsi = Some(HSIPrescaler::DIV1);
        chip_config.rcc.hsi48 = Some(Hsi48Config { sync_from_usb: true });
        chip_config.rcc.pll1 = Some(Pll {
            source: PllSource::HSI,
            prediv: PllPreDiv::DIV4,
            mul: PllMul::MUL50,
            fracn: None,
            divp: Some(PllDiv::DIV2),
            divq: None,
            divr: None,
        });
        chip_config.rcc.sys = Sysclk::PLL1_P;
        chip_config.rcc.ahb_pre = AHBPrescaler::DIV2;
        chip_config.rcc.apb1_pre = APBPrescaler::DIV2;
        chip_config.rcc.apb2_pre = APBPrescaler::DIV2;
        chip_config.rcc.apb3_pre = APBPrescaler::DIV2;
        chip_config.rcc.apb4_pre = APBPrescaler::DIV2;
        chip_config.rcc.voltage_scale = VoltageScale::Scale1;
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
    // The antenna connector goes to the MAX2769's LNA2 only: force LNA2, so passive
    // antennas work too (by default the chip uses LNA1 unless an active antenna draws
    // bias current). Only LNAMODE differs from the power-on default.
    let rf = match boot {
        Ok(()) => match fpga.rf_write(0, fpga::max2769::CONF1_LNA2).await {
            Ok(()) => "rf: LNA2 forced (CONF1 = A2939A3)\r\n",
            Err(_) => "rf: CONF1 write FAILED (chip on defaults)\r\n",
        },
        Err(_) => "rf: not configured (FPGA not booted)\r\n",
    };
    let banner = tracking::Banner {
        flash: match written {
            Ok(true) => "flash: rewritten\r\n",
            Ok(false) => "flash: already up to date\r\n",
            Err(flash::FlashErr::Spi) => "flash: SPI error\r\n",
            Err(flash::FlashErr::Timeout) => "flash: timeout\r\n",
            Err(flash::FlashErr::Verify) => "flash: verify failed\r\n",
        },
        boot: match boot {
            Ok(()) => "boot: DONE=1\r\n",
            Err(fpga::BootErr::InitTimeout) => "boot: INITN never went high\r\n",
            Err(fpga::BootErr::DoneTimeout) => "boot: DONE never went high\r\n",
        },
        rf,
        crash,
    };

    // Tracking on the high-priority executor; this (thread-mode) task becomes the nav task.
    interrupt::UART4.set_priority(Priority::P6);
    let high = EXECUTOR_HIGH.start(interrupt::UART4);
    high.spawn(tracking::run(tracking::SendFpga(fpga), banner).unwrap());

    navtask::run(board.mcu_flash).await
}
