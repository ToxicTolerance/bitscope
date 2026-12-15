//! The VM's protocol vocabulary: command bytes, mode enumerations and register
//! bit fields.
//!
//! Everything the protocol calls a "magic value" is named here exactly once, so
//! the code that drives the device reads as intent (`Command::TriggeredTrace`)
//! rather than as a bare literal (`"D"`). Values come from scopething's
//! `vm.py`; the spec is BitScope's VM01B.

/// A single-byte VM command.
///
/// Each variant is one ASCII character the host writes; the device echoes it
/// back verbatim (see [`super::connection::Connection::issue`]). Naming them
/// removes a whole class of typo bug and makes a command sequence
/// self-documenting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// `!` — reset the VM. It auto-bauds off this byte and echoes `!`.
    Reset,
    /// `?` — report the firmware revision banner.
    GetRevision,
    /// `<` — capture the capture-engine ("spock") registers.
    CaptureSpockRegisters,
    /// `>` — program the capture-engine registers from the staged values.
    ProgramSpockRegisters,
    /// `U` — apply the staged hardware configuration.
    ConfigureDeviceHardware,
    /// `T` — begin a streaming (untriggered) trace.
    StreamingTrace,
    /// `D` — arm a triggered trace.
    TriggeredTrace,
    /// `K` — cancel a trace in progress.
    CancelTrace,
    /// `A` — dump the sample buffer as raw binary.
    DumpBinary,
    /// `S` — dump the sample buffer as CSV text.
    DumpCsv,
    /// `Y` — synthesize a built-in shape into the wavetable.
    SynthesizeWavetable,
    /// `X` — translate the wavetable into the output sample buffer.
    TranslateWavetable,
    /// `Z` — control the clock generator (start/stop per `Cmd`).
    ControlClockGenerator,
}

impl Command {
    /// The ASCII byte written for this command.
    pub const fn byte(self) -> u8 {
        match self {
            Command::Reset => b'!',
            Command::GetRevision => b'?',
            Command::CaptureSpockRegisters => b'<',
            Command::ProgramSpockRegisters => b'>',
            Command::ConfigureDeviceHardware => b'U',
            Command::StreamingTrace => b'T',
            Command::TriggeredTrace => b'D',
            Command::CancelTrace => b'K',
            Command::DumpBinary => b'A',
            Command::DumpCsv => b'S',
            Command::SynthesizeWavetable => b'Y',
            Command::TranslateWavetable => b'X',
            Command::ControlClockGenerator => b'Z',
        }
    }
}

/// Trace modes (`TraceMode` register).
///
/// "Chop" modes interleave two analog channels into one buffer; "Macro" modes
/// use two bytes per sample for extra resolution; "Shot" modes are the fastest
/// single-shot captures. The mixed analog+logic modes are not ported yet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TraceMode {
    // Analog.
    Analog = 0,
    AnalogChop = 2,
    AnalogFast = 4,
    AnalogFastChop = 6,
    AnalogShot = 11,
    AnalogShotChop = 16,
    Macro = 18,
    MacroChop = 19,
    // Logic.
    /// Slowest logic mode: 5..=16384 ticks per sample.
    Logic = 14,
    /// 4 ticks per sample.
    LogicFast = 15,
    /// Fastest, single-shot: 1..=3 ticks per sample.
    LogicShot = 13,
}

/// Capture buffer layout (`BufferMode` register).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BufferMode {
    /// One channel's worth of samples, no interleaving.
    Single = 0,
    /// Two analog channels interleaved sample-by-sample.
    Chop = 1,
    /// Analog and logic side by side.
    Dual = 2,
    /// Chopped analog plus logic.
    ChopDual = 3,
    /// Single channel, two bytes per sample.
    Macro = 4,
    /// Chopped channels, two bytes per sample.
    MacroChop = 5,
}

/// Buffer dump format (`DumpMode` register).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DumpMode {
    /// Raw bytes, one per sample.
    Raw = 0,
    /// Native sample width (two bytes per sample) — for analog captures.
    Native = 5,
}

/// Trace completion status, from the first reply after a trace command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TraceStatus {
    /// The trigger fired.
    Done,
    /// The auto timeout expired; the buffer holds whatever was captured.
    Auto,
    /// Still waiting for the trigger — keep polling.
    Wait,
    /// The trace was cancelled.
    Stop,
}

impl TraceStatus {
    /// Map a raw status code from the device, or `None` if unrecognised.
    pub fn from_code(code: i64) -> Option<Self> {
        match code {
            0x00 => Some(TraceStatus::Done),
            0x01 => Some(TraceStatus::Auto),
            0x02 => Some(TraceStatus::Wait),
            0x03 => Some(TraceStatus::Stop),
            _ => None,
        }
    }

    /// Whether this status means the capture finished with usable samples.
    pub fn is_complete(self) -> bool {
        matches!(self, TraceStatus::Done | TraceStatus::Auto)
    }
}

/// `SpockOption` register bit fields.
pub mod spock_option {
    /// Trigger on the sampled (digital) value — the logic-trigger type.
    pub const TRIGGER_TYPE_SAMPLED: u8 = 0x00;
    /// Trigger on the hardware comparator — the analog-trigger type.
    pub const TRIGGER_TYPE_COMPARATOR: u8 = 0x01;
    /// Take the analog trigger from channel A.
    pub const TRIGGER_SOURCE_A: u8 = 0x00;
    /// Take the analog trigger from channel B.
    pub const TRIGGER_SOURCE_B: u8 = 0x04;
    /// Swap the trigger source.
    pub const TRIGGER_SWAP: u8 = 0x02;
    /// Invert the trigger sense: rising becomes falling, above becomes below.
    pub const TRIGGER_INVERT: u8 = 0x40;
}

/// `TriggerLogic` values that select an analog comparator as the trigger.
pub mod analog_trigger_logic {
    /// Trigger on channel A's comparator.
    pub const CHANNEL_A: u8 = 0x80;
    /// Trigger on channel B's comparator.
    pub const CHANNEL_B: u8 = 0x40;
}

/// `KitchenSinkA` register bit fields.
pub mod kitchen_sink_a {
    pub const CHANNEL_A_COMPARATOR_ENABLE: u8 = 0x80;
    pub const CHANNEL_B_COMPARATOR_ENABLE: u8 = 0x40;
}

/// `KitchenSinkB` register bit fields.
pub mod kitchen_sink_b {
    pub const ANALOG_FILTER_ENABLE: u8 = 0x80;
    /// Route the AWG output to the waveform pin.
    pub const WAVEFORM_GENERATOR_ENABLE: u8 = 0x40;
}

/// `Cmd` register values for the [`Command::ControlClockGenerator`] vector.
pub mod generator_cmd {
    /// Stage wavetable synthesize/translate parameters.
    pub const SETUP: f64 = 0.0;
    /// Stop the generator.
    pub const STOP: f64 = 1.0;
    /// Start the sample clock over the output buffer (AWG).
    pub const START_WAVEFORM: f64 = 2.0;
    /// Start the square-wave clock generator.
    pub const START_CLOCK: f64 = 3.0;
}

/// The [`map::DUMP_CHAN`](super::map::DUMP_CHAN) selector that means "the
/// packed logic buffer" rather than an analog channel index.
pub const DUMP_CHANNEL_LOGIC: f64 = 128.0;

/// `Map5` value that routes the peripheral clock output to the channel-5 pin.
pub const MAP5_CLOCK_OUTPUT: f64 = 0x12 as f64;

/// `Control` value that enables the clock generator channel.
pub const CLOCK_CONTROL_ENABLE: f64 = 0x80 as f64;

/// Fixed `Rest` (DAC idle level) used while the AWG runs.
pub const AWG_REST_LEVEL: f64 = 0x7f00 as f64;

/// Fixed `Option` bits used while the AWG runs.
pub const AWG_OPTION: f64 = 0x8004 as f64;

/// Fixed `Mark`/`Space` phase counts used while the AWG runs.
pub const AWG_MARK: f64 = 10.0;
pub const AWG_SPACE: f64 = 1.0;

/// Replies from the device are terminated with a carriage return.
pub const REPLY_TERMINATOR: u8 = b'\r';

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_bytes_match_the_spec() {
        assert_eq!(Command::Reset.byte(), b'!');
        assert_eq!(Command::GetRevision.byte(), b'?');
        assert_eq!(Command::ProgramSpockRegisters.byte(), b'>');
        assert_eq!(Command::TriggeredTrace.byte(), b'D');
        assert_eq!(Command::DumpBinary.byte(), b'A');
        assert_eq!(Command::SynthesizeWavetable.byte(), b'Y');
        assert_eq!(Command::TranslateWavetable.byte(), b'X');
        assert_eq!(Command::ControlClockGenerator.byte(), b'Z');
    }

    #[test]
    fn trace_status_round_trips_known_codes() {
        assert_eq!(TraceStatus::from_code(0), Some(TraceStatus::Done));
        assert_eq!(TraceStatus::from_code(1), Some(TraceStatus::Auto));
        assert_eq!(TraceStatus::from_code(2), Some(TraceStatus::Wait));
        assert_eq!(TraceStatus::from_code(3), Some(TraceStatus::Stop));
        assert_eq!(TraceStatus::from_code(9), None);
    }

    #[test]
    fn only_done_and_auto_yield_samples() {
        assert!(TraceStatus::Done.is_complete());
        assert!(TraceStatus::Auto.is_complete());
        assert!(!TraceStatus::Wait.is_complete());
        assert!(!TraceStatus::Stop.is_complete());
    }

    #[test]
    fn mode_discriminants_match_the_spec() {
        assert_eq!(TraceMode::Logic as u8, 14);
        assert_eq!(TraceMode::LogicFast as u8, 15);
        assert_eq!(TraceMode::LogicShot as u8, 13);
        assert_eq!(BufferMode::Single as u8, 0);
        assert_eq!(DumpMode::Raw as u8, 0);
    }
}
