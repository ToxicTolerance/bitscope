//! # bitscope-core
//!
//! Clean-room Rust reimplementation of the **BitScope Micro** (BS05) serial
//! "virtual machine" protocol — the open equivalent of the proprietary BitLib.
//!
//! ## Why this exists
//!
//! BitLib is a closed shared library that encodes the BitScope VM's on-wire
//! register protocol. This crate reimplements that protocol from scratch so a
//! modern UI can drive the device without the abandoned proprietary blob. The
//! protocol itself is open: see [`vm`] for provenance.
//!
//! ## Architecture
//!
//! The crate is layered so that each piece has one responsibility and the
//! interesting logic is testable without hardware:
//!
//! ```text
//!   capture     hardware-independent capture config and sample frames
//!      |
//!     vm        the register protocol: planning, encoding, framing
//!      |
//!   channel     ByteChannel trait  <-- the seam
//!      |
//!  transport    SerialTransport (the only part that knows about USB)
//! ```
//!
//! - [`capture`] — what to capture and what came back. No device dependency,
//!   so decoders and UI code can be built and tested against it directly.
//! - [`vm`] — the VM protocol. Depends on [`channel::ByteChannel`], *not* on
//!   the serial port, so the whole protocol can be exercised against a
//!   scripted fake device.
//! - [`channel`] — the byte-stream abstraction that makes the above true.
//! - [`transport`] — the serial implementation plus port enumeration. The only
//!   module that needs the `hardware` feature.
//!
//! The protocol decoders (UART, and SPI/I²C/CAN later) live in the sibling
//! `bitscope-decode` crate and operate purely on [`capture::LogicCapture`], so
//! they are correct and testable with no hardware at all.
//!
//! ## Capabilities
//!
//! Implemented and validated against a real Micro: reset and identify, logic
//! capture (free-running or edge-triggered), the clock generator, and the
//! analog arbitrary waveform generator.
//!
//! Not yet implemented: the **analog capture** path. Until that lands the Micro
//! works here as a logic analyzer and a signal generator, but not as a scope.
//!
//! ## Example
//!
//! ```no_run
//! use bitscope_core::capture::CaptureConfig;
//! use bitscope_core::vm::BitScope;
//!
//! let mut scope = BitScope::connect("COM4")?;
//! let capture = scope.capture_logic(&CaptureConfig {
//!     sample_rate_hz: 1e6,
//!     samples: 4096,
//!     logic_channels: vec![],  // all eight
//!     trigger: None,           // free-run
//! })?;
//! println!("{} samples at {} Hz", capture.samples.len(), capture.sample_rate_hz);
//! # Ok::<(), bitscope_core::Error>(())
//! ```

pub mod capture;
pub mod channel;
pub mod error;
pub mod vm;

#[cfg(feature = "hardware")]
pub mod transport;

pub use error::{Error, Result};
