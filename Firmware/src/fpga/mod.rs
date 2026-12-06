mod config;
mod bitstream;
mod track;

pub use config::{max2769, BootErr, Correlators, Fpga, HeldInReset, CAPTURE_BYTES, MAX_CH, RESULTS_BYTES};
pub(crate) use config::fword;
pub use bitstream::BITSTREAM;
pub use track::Tracker;