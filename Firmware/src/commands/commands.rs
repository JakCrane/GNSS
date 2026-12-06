use embassy_time::Timer;
use embassy_usb::class::cdc_acm::Receiver;
use heapless::String;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

use crate::usb::UsbDriver;

/// Background task: read text lines from the serial port and act on them.
#[embassy_executor::task]
pub async fn run(mut rx: Receiver<'static, UsbDriver>) -> ! {
    let mut buf = [0u8; 64];
    let mut line: String<32> = String::new();
    loop {
        rx.wait_connection().await;
        while let Ok(n) = rx.read_packet(&mut buf).await {
            for &b in &buf[..n] {
                if b == b'\r' || b == b'\n' {
                    handle(line.trim()).await;
                    line.clear();
                } else if line.push(b as char).is_err() {
                    line.clear(); // too long: not a command, throw it away
                }
            }
        }
    }
}

pub enum Cmd {
    SetChannel { ch: u8, prn: u8, doppler: f64 },
    Capture,
    Search { ch: u8 },
    Track { ch: u8, pll: bool },
    FlipCarrierSign,
    SpiSpeed { mhz: u32 },
    SpiTest { n: u32 },
    /// auto on: the board finds, tracks and fixes on its own and prints NMEA (the default
    /// at power-up). auto off: channels only move on ch / srch / trk (track.py), and the
    /// raw 1 ms stream, status and meas lines come back. ch, srch, trk and cap switch
    /// auto off by themselves.
    Auto { on: bool },
    /// cand <prn> <doppler> [force]: (auto mode, for testing) offer the channel manager a
    /// satellite as if acquisition had found it; with "force" it is tracked whatever the
    /// code search finds (on noise: exercises tracking, nav and loss handling).
    Cand { prn: u8, doppler: f32, force: bool },
    /// rf <reg> <hex>: write a MAX2769 register (CONF1..CONF3 only, see max2769::safe).
    /// lna 2 / lna auto: CONF1 with LNA2 forced (the boot setting) / the chip's default.
    RfWrite { reg: u8, data: u32 },
    /// gal on / gal off: Galileo E1 search, tracking and use in the fix (on at power-up).
    Gal { on: bool },
    Bds { on: bool },
    /// gcand <prn> <doppler> <code phase>: (testing) a Galileo candidate for the latest
    /// capture's reference channel, as if acquisition had found it.
    GCand { prn: u8, doppler: f32, code_phase: f32 },
}

pub static CMDS: Channel<CriticalSectionRawMutex, Cmd, 4> = Channel::new();

async fn handle(line: &str) {
    let mut words = line.split_whitespace();
    match words.next() {
        Some(w) if w.eq_ignore_ascii_case("dfu") => {
            Timer::after_millis(20).await;
            super::dfu::reboot();
        }
        Some("ch") => {
            let ch = words.next().and_then(|s| s.parse::<u8>().ok());
            let prn = words.next().and_then(|s| s.parse::<u8>().ok());
            let dop = words.next().and_then(|s| s.parse::<f64>().ok());
            if let (Some(ch), Some(prn), Some(doppler)) = (ch, prn, dop) {
                CMDS.send(Cmd::SetChannel { ch, prn, doppler }).await;
            }
        }
        Some("cap") => CMDS.send(Cmd::Capture).await,
        Some("cand") => {
            let prn = words.next().and_then(|s| s.parse::<u8>().ok());
            let dop = words.next().and_then(|s| s.parse::<f32>().ok());
            let force = words.next() == Some("force");
            if let (Some(prn @ 1..=32), Some(doppler)) = (prn, dop) {
                CMDS.send(Cmd::Cand { prn, doppler, force }).await;
            }
        }
        Some("rf") => {
            let reg = words.next().and_then(|s| s.parse::<u8>().ok());
            let data = words.next().and_then(|s| u32::from_str_radix(s.trim_start_matches("0x"), 16).ok());
            if let (Some(reg), Some(data)) = (reg, data) {
                CMDS.send(Cmd::RfWrite { reg, data }).await;
            }
        }
        Some("lna") => {
            use crate::fpga::max2769::{CONF1_DEFAULT, CONF1_LNA2};
            match words.next() {
                Some("2") => CMDS.send(Cmd::RfWrite { reg: 0, data: CONF1_LNA2 }).await,
                Some("auto") => CMDS.send(Cmd::RfWrite { reg: 0, data: CONF1_DEFAULT }).await,
                _ => {}
            }
        }
        Some("gcand") => {
            let prn = words.next().and_then(|s| s.parse::<u8>().ok());
            let dop = words.next().and_then(|s| s.parse::<f32>().ok());
            let ph = words.next().and_then(|s| s.parse::<f32>().ok());
            if let (Some(prn @ 1..=36), Some(doppler), Some(code_phase)) = (prn, dop, ph) {
                CMDS.send(Cmd::GCand { prn, doppler, code_phase }).await;
            }
        }
        Some("bds") => match words.next() {
            Some("on") => CMDS.send(Cmd::Bds { on: true }).await,
            Some("off") => CMDS.send(Cmd::Bds { on: false }).await,
            _ => {}
        },
        Some("gal") => match words.next() {
            Some("on") => CMDS.send(Cmd::Gal { on: true }).await,
            Some("off") => CMDS.send(Cmd::Gal { on: false }).await,
            _ => {}
        },
        Some("auto") => match words.next() {
            Some("on") => CMDS.send(Cmd::Auto { on: true }).await,
            Some("off") => CMDS.send(Cmd::Auto { on: false }).await,
            _ => {}
        },
        Some("srch") => {
            if let Some(ch) = words.next().and_then(|s| s.parse::<u8>().ok()) {
                CMDS.send(Cmd::Search { ch }).await;
            }
        }
        Some("trk") => {
            if let Some(ch) = words.next().and_then(|s| s.parse::<u8>().ok()) {
                let pll = words.next() == Some("pll");
                CMDS.send(Cmd::Track { ch, pll }).await;
            }
        }
        Some("csign") => CMDS.send(Cmd::FlipCarrierSign).await,
        // spi <MHz>: change the FPGA SPI clock (1, 2 or 4; the FPGA can't follow faster)
        Some("spi") => {
            if let Some(mhz) = words.next().and_then(|s| s.parse::<u32>().ok()) {
                CMDS.send(Cmd::SpiSpeed { mhz }).await;
            }
        }
        // spitest <n>: n rounds of read/write checks on the FPGA SPI bus
        Some("spitest") => {
            let n = words.next().and_then(|s| s.parse::<u32>().ok()).unwrap_or(10_000);
            CMDS.send(Cmd::SpiTest { n }).await;
        }
        _ => {}
    }
}