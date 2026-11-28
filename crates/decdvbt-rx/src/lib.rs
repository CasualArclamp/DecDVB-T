// made by CasualArclamp
//! The DVB-T receiver's front end and channel sounder.
//!
//! - [`acquire`]: find the mode, timing, carrier offset and pilot phase.
//! - [`lock`]: lock on to a signal in a stretch of samples.
//! - [`interp`]: a sinc interpolator, reading the radio's samples at the
//!   signal's rate and at fractional positions.
//! - [`delay_doppler`]: the delay–Doppler map from the channel estimates.
//! - [`sounder`]: acquisition, tracking, and the channel estimate rows.
//! - [`symbol`]: reading OFDM symbols, with the timing and carrier tracking.
//! - [`t2`]: the DVB-T2 receiver.
//! - [`auto`]: DVB-T or DVB-T2, whichever the signal is.
//! - [`dvbc`]: the DVB-C receiver (single-carrier QAM, EN 300 429).

pub mod acquire;
pub mod auto;
pub mod capacity;
pub mod chest;
pub mod delay_doppler;
pub mod demap;
pub mod dvbc;
pub mod interp;
pub mod lock;
pub mod mobile;
pub mod notch;
pub mod outer;
pub mod radar;
pub mod receiver;
pub mod scope;
pub mod sounder;
pub mod symbol;
pub mod t2;
pub mod tone;
pub mod tps_rx;
pub mod window;
