//! The crate's error type.
//!
//! Kept in its own module so every layer can `use crate::{Error, Result}`
//! without the root module accumulating unrelated concerns.

use thiserror::Error as ThisError;

/// Everything that can go wrong in the device layer.
///
/// The variants are deliberately coarse but *distinguishable by cause*, so a
/// caller (CLI or UI) can react differently to "you asked for something
/// impossible" ([`Error::BadConfig`]) than to "the cable fell out"
/// ([`Error::Io`]) or "the device said something unexpected"
/// ([`Error::Protocol`]).
#[derive(Debug, ThisError)]
pub enum Error {
    /// Opening or configuring the serial port failed.
    #[cfg(feature = "hardware")]
    #[error("serial transport error: {0}")]
    Serial(#[from] serialport::Error),

    /// Reading or writing the byte channel failed.
    #[error("i/o error: {0}")]
    Io(#[from] std::io::Error),

    /// The device did not respond to the identify handshake, or responded with
    /// an ID banner this crate cannot parse.
    #[error("device not recognised (id response: {0:?})")]
    UnknownDevice(String),

    /// The device spoke the VM protocol but not as expected: a command echo
    /// that did not match, an unparseable reply, an out-of-range status code.
    #[error("device protocol error: {0}")]
    Protocol(String),

    /// The device did not produce an expected reply within the time budget.
    #[error("timed out waiting for device")]
    Timeout,

    /// The requested configuration is not achievable. The message says why and,
    /// where possible, which knob to turn.
    #[error("invalid configuration: {0}")]
    BadConfig(String),
}

/// Convenience alias used throughout the crate.
pub type Result<T> = std::result::Result<T, Error>;
