//! The VM register address map.
//!
//! Pure reference data: *what lives where*, with no behaviour. The encoding
//! mechanism is in [`super::register`].
//!
//! Ported verbatim from scopething's `Registers` table (names and descriptions
//! © BitScope, VM specification VM01B). Addresses are grouped by the subsystem
//! that uses them, and each carries the spec's own description.
//!
//! The map is intentionally more complete than the code that drives it: having
//! the full, correctly-typed table here is the valuable part of the port, and
//! it means adding a feature (analog capture, EEPROM) is a matter of using an
//! existing constant rather than re-deriving an address. Constants that nothing
//! currently references are therefore expected, not dead weight.
#![allow(dead_code)]

use super::register::{Register, Sign::S, Sign::U};

// --- Triggering ------------------------------------------------------------

/// Trigger Logic, one bit per channel (0 => Low, 1 => High).
pub const TRIGGER_LOGIC: Register = Register::new(0x05, U, 8, 0);
/// Trigger Mask, one bit per channel (0 => Don't Care, 1 => Active).
pub const TRIGGER_MASK: Register = Register::new(0x06, U, 8, 0);
/// Spock Option Register — see [`super::protocol::spock_option`].
pub const SPOCK_OPTION: Register = Register::new(0x07, U, 8, 0);
/// Edge trigger intro filter counter (samples/2).
pub const TRIGGER_INTRO: Register = Register::new(0x32, U, 16, 0);
/// Edge trigger outro filter counter (samples/2).
pub const TRIGGER_OUTRO: Register = Register::new(0x34, U, 16, 0);
/// Digital (comparator) trigger, signed.
pub const TRIGGER_VALUE: Register = Register::new(0x44, S, 0, 16);
/// Trigger Level (comparator, unsigned).
pub const TRIGGER_LEVEL: Register = Register::new(0x68, U, 0, 16);
/// Stopwatch trigger time (ticks).
pub const TRIGGER_TIME: Register = Register::new(0x40, U, 32, 0);

// --- Sample addressing and clocking ---------------------------------------

/// Sample address (write), 24 bit.
pub const SAMPLE_ADDRESS: Register = Register::new(0x08, U, 24, 0);
/// Sample address (read), 24 bit.
pub const SAMPLE_COUNTER: Register = Register::new(0x0b, U, 24, 0);
/// Sample period (ticks).
pub const CLOCK_TICKS: Register = Register::new(0x2e, U, 16, 0);
/// Sample clock divider.
pub const CLOCK_SCALE: Register = Register::new(0x14, U, 16, 0);

// --- Trace setup -----------------------------------------------------------

/// Trace Mode Option bits.
pub const TRACE_OPTION: Register = Register::new(0x20, U, 8, 0);
/// Trace Mode — see [`super::protocol::TraceMode`].
pub const TRACE_MODE: Register = Register::new(0x21, U, 8, 0);
/// Pre-trigger capture count (samples).
pub const TRACE_INTRO: Register = Register::new(0x26, U, 16, 0);
/// Delay period (microseconds).
pub const TRACE_DELAY: Register = Register::new(0x22, U, 32, 0);
/// Post-trigger capture count (samples).
pub const TRACE_OUTRO: Register = Register::new(0x2a, U, 16, 0);
/// Auto trace timeout (auto-ticks).
pub const TIMEOUT: Register = Register::new(0x2c, U, 16, 0);
/// Buffer prefill value.
pub const PRELUDE: Register = Register::new(0x3a, U, 16, 0);
/// Buffer mode — see [`super::protocol::BufferMode`].
pub const BUFFER_MODE: Register = Register::new(0x31, U, 8, 0);

// --- Buffer dump -----------------------------------------------------------

/// Dump mode — see [`super::protocol::DumpMode`].
pub const DUMP_MODE: Register = Register::new(0x1e, U, 8, 0);
/// Dump (buffer) channel (0..127, 128..254, 255).
pub const DUMP_CHAN: Register = Register::new(0x30, U, 8, 0);
/// Dump send (samples).
pub const DUMP_SEND: Register = Register::new(0x18, U, 16, 0);
/// Dump skip (samples).
pub const DUMP_SKIP: Register = Register::new(0x1a, U, 16, 0);
/// Dump size (samples).
pub const DUMP_COUNT: Register = Register::new(0x1c, U, 16, 0);
/// Dump repeat (iterations).
pub const DUMP_REPEAT: Register = Register::new(0x16, U, 16, 0);

// --- Channel enables and analog front end ---------------------------------

/// Analog channel enable (bitmap).
pub const ANALOG_ENABLE: Register = Register::new(0x37, U, 8, 0);
/// Digital channel enable (bitmap).
pub const DIGITAL_ENABLE: Register = Register::new(0x38, U, 8, 0);
/// VRB ADC range bottom (D trace mode).
pub const CONVERTER_LO: Register = Register::new(0x64, U, 0, 16);
/// VRB ADC range top (D trace mode).
pub const CONVERTER_HI: Register = Register::new(0x66, U, 0, 16);
/// Kitchen Sink Register A — see [`super::protocol::kitchen_sink_a`].
pub const KITCHEN_SINK_A: Register = Register::new(0x7b, U, 8, 0);
/// Kitchen Sink Register B — see [`super::protocol::kitchen_sink_b`].
pub const KITCHEN_SINK_B: Register = Register::new(0x7c, U, 8, 0);

// --- Command vector (clock generator / AWG / EEPROM) ----------------------

/// Command Vector — see [`super::protocol::generator_cmd`].
pub const CMD: Register = Register::new(0x46, U, 8, 0);
/// Operation Mode (per command).
pub const MODE: Register = Register::new(0x47, U, 8, 0);
/// Command Option (bit fields per command).
pub const OPTION: Register = Register::new(0x48, U, 16, 0);
/// Operation (unit/block) size.
pub const SIZE: Register = Register::new(0x4a, U, 16, 0);
/// Operation index (e.g. P Memory Page).
pub const INDEX: Register = Register::new(0x4c, U, 16, 0);
/// General purpose address.
pub const ADDRESS: Register = Register::new(0x4e, U, 16, 0);
/// Sample (clock) period (ticks).
pub const CLOCK: Register = Register::new(0x50, U, 16, 0);
/// Modulo size (generic).
pub const MODULO: Register = Register::new(0x52, U, 16, 0);

// --- Waveform shaping -----------------------------------------------------

/// Output (analog) attenuation, unsigned.
pub const LEVEL: Register = Register::new(0x54, U, 0, 16);
/// Output (analog) offset, signed.
pub const OFFSET: Register = Register::new(0x56, S, 0, 16);
/// Translate source modulo mask.
pub const MASK: Register = Register::new(0x58, U, 16, 0);
/// Translate command ratio (phase step).
pub const RATIO: Register = Register::new(0x5a, U, 16, 16);
/// Mark count/phase (ticks/step).
pub const MARK: Register = Register::new(0x5e, U, 16, 0);
/// Space count/phase (ticks/step).
pub const SPACE: Register = Register::new(0x60, U, 16, 0);
/// DAC (rest) level.
pub const REST: Register = Register::new(0x78, U, 16, 0);

// --- Clock generator pins -------------------------------------------------

/// Rising edge clock (channel 1) phase (ticks).
pub const RISE: Register = Register::new(0x82, U, 16, 0);
/// Falling edge clock (channel 1) phase (ticks).
pub const FALL: Register = Register::new(0x84, U, 16, 0);
/// Clock Control Register (channel 1).
pub const CONTROL: Register = Register::new(0x86, U, 8, 0);

// --- Peripheral pin select ------------------------------------------------

/// Peripheral Pin Select Channel 5 — routes the clock generator to that pin.
pub const MAP5: Register = Register::new(0x99, U, 8, 0);

// --- Logic / misc ---------------------------------------------------------

/// Logic Control.
pub const LOGIC_CONTROL: Register = Register::new(0x74, U, 8, 0);
/// Stream data token.
pub const STREAM_IDENT: Register = Register::new(0x36, U, 8, 0);
/// Timestamp token.
pub const STAMP_IDENT: Register = Register::new(0x3c, U, 8, 0);
/// EE Data Register.
pub const EEPROM_DATA: Register = Register::new(0x10, U, 8, 0);
/// EE Address Register.
pub const EEPROM_ADDRESS: Register = Register::new(0x11, U, 8, 0);
/// PLL prescale (DIV N).
pub const PRIMARY_CLOCK_N: Register = Register::new(0xf7, U, 8, 0);
/// PLL multiplier (MUL M).
pub const PRIMARY_CLOCK_M: Register = Register::new(0xf8, U, 16, 0);
