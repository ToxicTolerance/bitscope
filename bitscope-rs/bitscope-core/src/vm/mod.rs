//! The BitScope virtual-machine protocol.
//!
//! ## Provenance
//!
//! The register map, command bytes, wire encoding and capture sequences here
//! are a faithful Rust port of **`jonathanhogg/scopething`** (pure Python,
//! reverse-engineered from BitScope's published VM specification VM01B). No
//! register values are guessed: every address, format, enum value and command
//! character corresponds one-to-one to a line in scopething's `vm.py` /
//! `scope.py`, so the byte sequences this module puts on the wire are what the
//! proven Python stack sends. The shipped BitLib binary is neither needed nor
//! touched — the protocol is already open in scopething.
//!
//! ## Protocol in outline
//!
//! 1. Reset with `!`. The VM auto-bauds off this byte and echoes it.
//! 2. Identify with `?` and parse the revision banner (`BS000501` = Micro).
//! 3. Stage configuration by streaming register writes, then commit them.
//! 4. Program the capture engine, apply the hardware config, arm a trace.
//! 5. Poll status replies until the trace completes, read the buffer write
//!    address, then dump the samples.
//!
//! Every command is echoed back verbatim and must match; replies are
//! carriage-return-terminated ASCII; buffer dumps are raw binary.
//!
//! ## How this module is organised
//!
//! The layering runs bottom-up, each piece with one job:
//!
//! | Module          | Responsibility                                      |
//! |-----------------|-----------------------------------------------------|
//! | [`register`]    | the register type and value ↔ bytes encoding        |
//! | [`map`]         | register addresses (reference data, no behaviour)   |
//! | [`protocol`]    | command bytes, mode enums, register bit fields      |
//! | [`codec`]       | register writes → the ASCII command string          |
//! | [`connection`]  | framing: echoes, replies, binary blocks             |
//! | [`device`]      | model identification and per-model constants        |
//! | [`logic`]       | logic capture: planning + execution                 |
//! | [`analog`]      | analog capture: calibration, planning + execution   |
//! | [`generator`]   | clock generator and AWG: planning + execution       |
//! | [`scope`]       | the [`BitScope`] facade tying it together           |
//!
//! Two consequences worth knowing:
//!
//! - Nothing here depends on the serial port, only on
//!   [`crate::channel::ByteChannel`]. The whole protocol is therefore testable
//!   against a scripted fake device, which is how the planners below are
//!   verified without hardware.
//! - The *decisions* (which trace mode, which clock divider, which trigger
//!   bits, which AWG solution) are pure functions — [`logic::LogicPlan`],
//!   [`generator::AwgPlan`], [`generator::ClockPlan`] — separate from the I/O
//!   that applies them. Capture arithmetic can be checked exhaustively in unit
//!   tests rather than by poking a device and squinting at the result.

pub mod analog;
pub mod codec;
pub mod connection;
pub mod device;
pub mod generator;
pub mod logic;
pub mod map;
pub mod protocol;
pub mod register;
pub mod scope;

// The names a caller normally wants, re-exported so `vm::BitScope` works
// without knowing the internal file layout.
pub use analog::{AnalogParams, AnalogPlan};
pub use device::{DeviceParams, Model};
pub use generator::{AwgConfig, AwgPlan, ClockPlan, Waveform};
pub use logic::{LogicPlan, LOGIC_CHANNEL_COUNT};
pub use protocol::{Command, TraceMode, TraceStatus};
pub use register::Register;
pub use scope::BitScope;
