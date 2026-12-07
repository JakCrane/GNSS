//! GPS L1 C/A navigation for the receiver: everything after the FPGA's correlators that
//! doesn't touch hardware. `no_std` (the firmware's), and host-testable (tests/).
//!
//! Data flow, per tracked channel:
//!   1 ms prompts -> [front] bit sync, C/N0, false-lock check -> 20 ms bits
//!   bits -> [frame] preamble + parity -> subframes -> [eph] ephemeris, iono, UTC
//!   measurement latch (10 Hz) + subframe timing -> [solve] pseudoranges -> fix
//!   fix -> [nmea] GGA / RMC / GSA / GSV
//! [receiver] ties these together; [acq] finds satellites in a raw sample capture.
#![cfg_attr(not(test), no_std)]

pub mod acq;
pub mod bcnav;
pub mod bds;
pub mod bdsacq;
pub mod ca;
pub mod eph;
pub mod fft;
pub mod galacq;
pub mod galileo;
pub mod frame;
pub mod front;
pub mod nmea;
pub mod receiver;
pub mod solve;
pub mod store;
pub mod time;

/// Signal constants shared by the modules.
pub mod consts {
    pub const C: f64 = 299_792_458.0;          // m/s
    pub const F_L1: f64 = 1_575.42e6;          // Hz
    pub const LAMBDA_L1: f64 = C / F_L1;       // m
    pub const CHIP_RATE: f64 = 1.023e6;        // chips/s
    pub const CODE_LEN: usize = 1023;
    pub const FS: f64 = 16.368e6;              // sample rate (MAX2769 clock)
    pub const F_IF: f64 = 4.092e6;             // nominal IF = fs/4
    pub const SAMPLES_PER_MS: usize = 16368;
    pub const MS_PER_BIT: u64 = 20;
    pub const MS_PER_SUBFRAME: u64 = 6000;
    pub const NCH: usize = 16;                 // FPGA channels
}
