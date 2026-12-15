//! Analog (oscilloscope) capture: calibration, planning and execution.
//!
//! Structured like [`super::logic`]: [`AnalogPlan`] resolves a request into
//! device settings as a pure function, and [`BitScope::capture_analog`] is the
//! short I/O sequence that applies it.
//!
//! ## What makes analog harder than logic
//!
//! A logic sample is a bit; an analog sample is a voltage, which means two
//! extra problems:
//!
//! 1. **Range.** The ADC digitises a window, not the whole input range. The
//!    window is programmed as a pair of DAC values, and mapping the voltages a
//!    caller asks for onto those DAC values needs per-device calibration
//!    constants — see [`AnalogParams`].
//! 2. **Mode choice.** Analog capture has eight modes trading sample width,
//!    channel count and speed. The Micro can also interleave ("chop") two
//!    channels into one buffer. [`AnalogPlan`] ports scopething's mode table
//!    and selection order so the fastest suitable mode is picked.
//!
//! Sample values arrive as a fraction of the programmed window and are scaled
//! back to volts on the way out.

use crate::capture::{
    AnalogCapture, AnalogChannel, AnalogConfig, AnalogSeries, AnalogTrigger, Edge,
};
use crate::{Error, Result};

use super::connection::{DUMP_TIMEOUT, REPLY_TIMEOUT};
use super::device::DeviceParams;
use super::logic::TRIGGER_FILTER_SAMPLES;
use super::map as reg;
use super::protocol::{
    analog_trigger_logic, kitchen_sink_a, kitchen_sink_b, spock_option, BufferMode, Command,
    DumpMode, TraceMode,
};
use super::register::Register;
use super::scope::BitScope;

/// Per-probe analog calibration.
///
/// The ADC window is set by two DAC values. Converting a wanted voltage range
/// into those values is an affine fit whose coefficients depend on the probe
/// and the individual device:
///
/// ```text
/// lo = (low  - offset) / scale      hi = (high - offset) / scale
/// dac_low  = la*lo + lb*hi + lc
/// dac_high = ha*hi + hb*lo + hc
/// ```
///
/// [`AnalogParams::x1`] holds scopething's defaults for an x1 probe on a Micro.
/// They are good enough to capture a recognisable waveform, but absolute
/// voltage accuracy needs a per-device calibration run (scopething derives the
/// coefficients by measuring its own 3.3 V clock); that is not ported yet, so
/// treat the voltage axis as approximate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnalogParams {
    /// Low-DAC fit coefficients.
    pub la: f64,
    pub lb: f64,
    pub lc: f64,
    /// High-DAC fit coefficients.
    pub ha: f64,
    pub hb: f64,
    pub hc: f64,
    /// Full analog span, volts.
    pub scale: f64,
    /// Zero offset, volts.
    pub offset: f64,
    /// Lowest safely measurable voltage.
    pub safe_low: f64,
    /// Highest safely measurable voltage.
    pub safe_high: f64,
    /// Measured offset between channels A and B, volts.
    pub ab_offset: f64,
}

impl AnalogParams {
    /// Defaults for an x1 probe on a BitScope Micro (scopething's `'x1'` entry).
    pub const fn x1() -> Self {
        Self {
            la: 1.1,
            lb: -0.05,
            lc: 0.0,
            ha: 1.1,
            hb: -0.05,
            hc: -0.05,
            scale: 18.333,
            offset: -7.517,
            safe_low: -5.5,
            safe_high: 8.0,
            ab_offset: 0.0,
        }
    }

    /// The DAC pair that programs an ADC window covering `low..high` volts.
    pub fn converter_range(&self, low: f64, high: f64) -> (f64, f64) {
        let lo = (low - self.offset) / self.scale;
        let hi = (high - self.offset) / self.scale;
        (
            self.la * lo + self.lb * hi + self.lc,
            self.ha * hi + self.hb * lo + self.hc,
        )
    }

    /// Map a trigger threshold in volts onto the comparator's 0..1 scale.
    pub fn trigger_level(&self, volts: f64) -> f64 {
        (volts - self.offset) / self.scale
    }

    /// The per-channel DC correction applied when converting samples to volts.
    fn channel_offset(&self, channel: AnalogChannel) -> f64 {
        let sign = match channel {
            AnalogChannel::A => 1.0,
            AnalogChannel::B => -1.0,
        };
        self.ab_offset / 2.0 * sign
    }
}

/// One row of the analog capture-mode table.
///
/// Ported from scopething's `CaptureModes`; only the analog-only rows are here
/// (the mixed analog+logic modes are not supported yet). `clock_low`/
/// `clock_high` bound the primary-clock ticks per sample, and `clock_divide`
/// is how far the mode can additionally divide the clock to reach slower rates.
#[derive(Debug, Clone, Copy, PartialEq)]
struct AnalogMode {
    trace_mode: TraceMode,
    buffer_mode: BufferMode,
    clock_low: i64,
    clock_high: i64,
    clock_divide: i64,
    channels: usize,
    /// Bytes per sample: 2 for the higher-resolution "macro" modes.
    sample_width: usize,
}

/// The analog modes, in scopething's selection order. The first row that both
/// matches the channel count and can hit the requested rate wins, so the
/// higher-resolution macro modes are preferred where they fit.
const ANALOG_MODES: &[AnalogMode] = &[
    AnalogMode {
        trace_mode: TraceMode::Macro,
        buffer_mode: BufferMode::Macro,
        clock_low: 40,
        clock_high: 16384,
        clock_divide: 1,
        channels: 1,
        sample_width: 2,
    },
    AnalogMode {
        trace_mode: TraceMode::MacroChop,
        buffer_mode: BufferMode::MacroChop,
        clock_low: 40,
        clock_high: 16384,
        clock_divide: 1,
        channels: 2,
        sample_width: 2,
    },
    AnalogMode {
        trace_mode: TraceMode::Analog,
        buffer_mode: BufferMode::Single,
        clock_low: 15,
        clock_high: 40,
        clock_divide: 16383,
        channels: 1,
        sample_width: 1,
    },
    AnalogMode {
        trace_mode: TraceMode::AnalogChop,
        buffer_mode: BufferMode::Chop,
        clock_low: 13,
        clock_high: 40,
        clock_divide: 16383,
        channels: 2,
        sample_width: 1,
    },
    AnalogMode {
        trace_mode: TraceMode::AnalogFast,
        buffer_mode: BufferMode::Single,
        clock_low: 8,
        clock_high: 14,
        clock_divide: 1,
        channels: 1,
        sample_width: 1,
    },
    AnalogMode {
        trace_mode: TraceMode::AnalogFastChop,
        buffer_mode: BufferMode::Chop,
        clock_low: 8,
        clock_high: 40,
        clock_divide: 1,
        channels: 2,
        sample_width: 1,
    },
    AnalogMode {
        trace_mode: TraceMode::AnalogShot,
        buffer_mode: BufferMode::Single,
        clock_low: 2,
        clock_high: 5,
        clock_divide: 1,
        channels: 1,
        sample_width: 1,
    },
    AnalogMode {
        trace_mode: TraceMode::AnalogShotChop,
        buffer_mode: BufferMode::Chop,
        clock_low: 4,
        clock_high: 5,
        clock_divide: 1,
        channels: 2,
        sample_width: 1,
    },
];

/// A fully resolved analog capture.
#[derive(Debug, Clone, PartialEq)]
pub struct AnalogPlan {
    pub trace_mode: TraceMode,
    pub buffer_mode: BufferMode,
    /// Primary-clock ticks per sample.
    pub ticks: u32,
    /// Additional clock division.
    pub clock_scale: u32,
    /// Bytes per sample on the wire.
    pub sample_width: usize,
    /// Total samples across all channels.
    pub samples: usize,
    /// Capture buffer depth in samples for this mode.
    pub buffer_width: usize,
    /// Channels to capture, ascending.
    pub channels: Vec<AnalogChannel>,
    /// `AnalogEnable` bitmap.
    pub channel_mask: u8,
    /// Programmed ADC window, volts.
    pub low: f64,
    pub high: f64,
    /// The DAC pair for that window.
    pub converter_lo: f64,
    pub converter_hi: f64,
    /// Comparator threshold on the 0..1 scale.
    pub trigger_level: f64,
    pub trigger_logic: u8,
    pub trigger_mask: u8,
    pub spock_option: u8,
    pub kitchen_sink_a: u8,
    pub kitchen_sink_b: u8,
    pub trace_intro: u32,
    pub trace_outro: u32,
    pub trigger_intro: u32,
    pub trigger_outro: u32,
    pub timeout_ticks: f64,
    /// Realised capture sample rate (shared across channels).
    pub sample_rate_hz: f64,
    /// Calibration in use, kept so sample conversion matches the window.
    pub params: AnalogParams,
}

impl AnalogPlan {
    /// Resolve `config` against a device, using `params` for calibration.
    ///
    /// # Errors
    /// [`Error::BadConfig`] for an unsatisfiable request: zero samples, a
    /// non-positive rate, more than two channels, an inverted voltage range, no
    /// mode able to serve the rate with that many channels and samples, or a
    /// capture too long for the auto timeout.
    pub fn new(
        config: &AnalogConfig,
        params: &AnalogParams,
        device: &DeviceParams,
    ) -> Result<Self> {
        if config.samples == 0 {
            return Err(Error::BadConfig("samples must be > 0".into()));
        }
        if config.sample_rate_hz <= 0.0 {
            return Err(Error::BadConfig("sample_rate_hz must be > 0".into()));
        }

        // Channels: empty means A alone.
        let mut channels = config.channels.clone();
        if channels.is_empty() {
            channels.push(AnalogChannel::A);
        }
        channels.sort_unstable();
        channels.dedup();
        if channels.len() > 2 {
            return Err(Error::BadConfig(
                "the Micro has two analog channels (A and B)".into(),
            ));
        }
        let channel_mask = channels
            .iter()
            .fold(0u8, |mask, channel| mask | (1u8 << channel.index()));

        // Voltage window: the probe's safe range unless asked otherwise.
        let (low, high) = config
            .voltage_range
            .unwrap_or((params.safe_low, params.safe_high));
        if high <= low {
            return Err(Error::BadConfig(format!(
                "voltage range high ({high}) must exceed low ({low})"
            )));
        }

        let selection = Self::select_mode(config, device, channels.len())?;
        let ModeSelection {
            mode,
            ticks,
            clock_scale,
            samples,
            buffer_width,
        } = selection;

        let (converter_lo, converter_hi) = params.converter_range(low, high);

        // Trigger. The analog path triggers off a hardware comparator, so the
        // spock option selects comparator type plus the source channel, and the
        // matching comparator must be enabled in KitchenSinkA.
        let mut spock = spock_option::TRIGGER_TYPE_COMPARATOR;
        let mut sink_a = 0u8;
        // The analog filter is enabled whenever analog channels are in use.
        let sink_b = kitchen_sink_b::ANALOG_FILTER_ENABLE;
        let (trigger_logic, trigger_mask, trigger_level) = match &config.trigger {
            Some(AnalogTrigger {
                channel,
                level,
                edge,
            }) => {
                if !channels.contains(channel) {
                    return Err(Error::BadConfig(format!(
                        "cannot trigger on channel {channel:?}: it is not being captured"
                    )));
                }
                let logic = match channel {
                    AnalogChannel::A => {
                        spock |= spock_option::TRIGGER_SOURCE_A;
                        sink_a |= kitchen_sink_a::CHANNEL_A_COMPARATOR_ENABLE;
                        analog_trigger_logic::CHANNEL_A
                    }
                    AnalogChannel::B => {
                        spock |= spock_option::TRIGGER_SOURCE_B;
                        sink_a |= kitchen_sink_a::CHANNEL_B_COMPARATOR_ENABLE;
                        analog_trigger_logic::CHANNEL_B
                    }
                };
                if *edge == Edge::Falling {
                    spock |= spock_option::TRIGGER_INVERT;
                }
                (logic, 0xff ^ logic, params.trigger_level(*level))
            }
            // Free-run: no active trigger channel, ended by the auto timeout.
            // The level still gets a sane mid-window value.
            None => (0x00, 0xff, params.trigger_level((low + high) / 2.0)),
        };

        let trigger_outro = TRIGGER_FILTER_SAMPLES;
        let trigger_intro = if config.trigger.is_some() {
            TRIGGER_FILTER_SAMPLES
        } else {
            0
        };

        let fill_seconds = device.fill_seconds(samples, ticks, clock_scale);
        let timeout_ticks = device.auto_timeout_ticks(fill_seconds).ok_or_else(|| {
            Error::BadConfig(format!(
                "capture of {samples} samples at {:.0} Hz needs a longer auto \
                 timeout than the VM supports; use fewer samples or a higher rate",
                device.primary_clock_rate / (ticks as f64 * clock_scale as f64)
            ))
        })?;

        Ok(Self {
            trace_mode: mode.trace_mode,
            buffer_mode: mode.buffer_mode,
            ticks,
            clock_scale,
            sample_width: mode.sample_width,
            samples,
            buffer_width,
            channels,
            channel_mask,
            low,
            high,
            converter_lo,
            converter_hi,
            trigger_level,
            trigger_logic,
            trigger_mask,
            spock_option: spock,
            kitchen_sink_a: sink_a,
            kitchen_sink_b: sink_b,
            trace_intro: 0,
            trace_outro: samples as u32,
            trigger_intro,
            trigger_outro,
            timeout_ticks,
            sample_rate_hz: device.primary_clock_rate / (ticks as f64 * clock_scale as f64),
            params: *params,
        })
    }

    /// Walk the mode table in order and take the first row that can serve the
    /// request, exactly as scopething's capture loop does.
    fn select_mode(
        config: &AnalogConfig,
        device: &DeviceParams,
        channel_count: usize,
    ) -> Result<ModeSelection> {
        let requested_ticks = (device.primary_clock_rate / config.sample_rate_hz).round() as i64;
        if requested_ticks < 1 {
            return Err(Error::BadConfig(format!(
                "sample rate {:.0} Hz exceeds the {:.0} Hz analog ceiling",
                config.sample_rate_hz, device.primary_clock_rate
            )));
        }

        for mode in ANALOG_MODES.iter().filter(|m| m.channels == channel_count) {
            let mut clock_scale = 1i64;
            let mut ticks = requested_ticks;

            if ticks > mode.clock_high && mode.clock_divide > 1 {
                // This mode can divide the clock further to reach slower rates.
                let needed = (requested_ticks as f64 / mode.clock_high as f64).ceil() as i64;
                clock_scale = mode.clock_divide.min(needed);
                ticks = (requested_ticks as f64 / clock_scale as f64).round() as i64;
                if ticks <= mode.clock_low {
                    continue;
                }
                ticks = ticks.min(mode.clock_high);
            } else if ticks >= mode.clock_low {
                ticks = ticks.min(mode.clock_high);
            } else {
                // Too fast for this mode; try the next.
                continue;
            }

            // How many samples this mode's buffer holds, and how many the
            // requested rate actually yields over the same window.
            let buffer_width = device.capture_buffer_size / mode.sample_width;
            let mut samples = config.samples;
            if channel_count == 2 {
                // Chopped captures interleave, so keep the count even.
                samples -= samples % 2;
            }
            if samples == 0 {
                return Err(Error::BadConfig(
                    "a two-channel capture needs at least 2 samples".into(),
                ));
            }
            if samples <= buffer_width {
                return Ok(ModeSelection {
                    mode: *mode,
                    ticks: ticks as u32,
                    clock_scale: clock_scale as u32,
                    samples,
                    buffer_width,
                });
            }
            // Otherwise this mode's buffer is too small — a wider-sample mode
            // halves capacity, so fall through to a narrower one.
        }

        Err(Error::BadConfig(format!(
            "no analog mode can capture {} samples on {channel_count} channel(s) \
             at {:.0} Hz; try a different rate or fewer samples",
            config.samples, config.sample_rate_hz
        )))
    }

    /// Samples captured per channel.
    pub fn samples_per_channel(&self) -> usize {
        self.samples / self.channels.len()
    }

    /// The dump mode this plan's sample width requires.
    fn dump_mode(&self) -> DumpMode {
        if self.sample_width == 2 {
            DumpMode::Native
        } else {
            DumpMode::Raw
        }
    }

    /// The register writes that arm this capture.
    pub fn arm_writes(&self) -> Vec<(Register, f64)> {
        vec![
            (reg::TRACE_MODE, self.trace_mode as u8 as f64),
            (reg::BUFFER_MODE, self.buffer_mode as u8 as f64),
            (reg::SAMPLE_ADDRESS, 0.0),
            (reg::CLOCK_TICKS, self.ticks as f64),
            (reg::CLOCK_SCALE, self.clock_scale as f64),
            (reg::TRIGGER_LEVEL, self.trigger_level),
            (reg::TRIGGER_LOGIC, self.trigger_logic as f64),
            (reg::TRIGGER_MASK, self.trigger_mask as f64),
            (reg::TRACE_INTRO, self.trace_intro as f64),
            (reg::TRACE_OUTRO, self.trace_outro as f64),
            (reg::TRACE_DELAY, 0.0),
            (reg::TIMEOUT, self.timeout_ticks),
            (reg::TRIGGER_INTRO, (self.trigger_intro / 2) as f64),
            (reg::TRIGGER_OUTRO, (self.trigger_outro / 2) as f64),
            (reg::PRELUDE, 0.0),
            (reg::SPOCK_OPTION, self.spock_option as f64),
            (reg::CONVERTER_LO, self.converter_lo),
            (reg::CONVERTER_HI, self.converter_hi),
            (reg::KITCHEN_SINK_A, self.kitchen_sink_a as f64),
            (reg::KITCHEN_SINK_B, self.kitchen_sink_b as f64),
            (reg::ANALOG_ENABLE, self.channel_mask as f64),
            (reg::DIGITAL_ENABLE, 0.0),
        ]
    }

    /// The register writes that dump one channel's samples.
    ///
    /// `dump_index` is the channel's position in the capture (0 or 1), which is
    /// what the VM's `DumpChan` selects for analog data.
    pub fn dump_writes(&self, end_address: i64, dump_index: u8) -> Vec<(Register, f64)> {
        let start =
            (end_address - self.samples as i64).rem_euclid(self.buffer_width as i64) as f64;
        vec![
            (reg::SAMPLE_ADDRESS, start),
            (reg::DUMP_MODE, self.dump_mode() as u8 as f64),
            (reg::DUMP_CHAN, dump_index as f64),
            (reg::DUMP_COUNT, self.samples_per_channel() as f64),
            (reg::DUMP_REPEAT, 1.0),
            (reg::DUMP_SEND, 1.0),
            (reg::DUMP_SKIP, 0.0),
        ]
    }

    /// Convert one channel's raw dump bytes into volts.
    ///
    /// Samples arrive as a fraction of the programmed ADC window: a single byte
    /// scaled by 256, or a **big-endian** signed 16-bit value biased to
    /// mid-scale. (Note the endianness differs from the little-endian register
    /// encoding — this is the sample path, not the register path.)
    pub fn samples_to_volts(&self, raw: &[u8], channel: AnalogChannel) -> Vec<f32> {
        let span = self.high - self.low;
        let zero = self.low - self.params.channel_offset(channel);
        let to_volts = |fraction: f64| (fraction * span + zero) as f32;

        match self.sample_width {
            2 => raw
                .chunks_exact(2)
                .map(|pair| {
                    let value = i16::from_be_bytes([pair[0], pair[1]]);
                    to_volts((value as f64 + 32768.0) / 65536.0)
                })
                .collect(),
            _ => raw
                .iter()
                .map(|&byte| to_volts(byte as f64 / 256.0))
                .collect(),
        }
    }
}

/// The outcome of walking the mode table.
#[derive(Debug, Clone, Copy)]
struct ModeSelection {
    mode: AnalogMode,
    ticks: u32,
    clock_scale: u32,
    samples: usize,
    buffer_width: usize,
}

impl BitScope {
    /// Capture one analog trace using the default x1 probe calibration.
    pub fn capture_analog(&mut self, config: &AnalogConfig) -> Result<AnalogCapture> {
        self.capture_analog_with(config, &AnalogParams::x1())
    }

    /// Capture one analog trace with explicit calibration.
    ///
    /// Arms the trace, waits for completion, then dumps each channel in turn —
    /// analog channels are dumped separately, unlike the single packed logic
    /// buffer.
    pub fn capture_analog_with(
        &mut self,
        config: &AnalogConfig,
        params: &AnalogParams,
    ) -> Result<AnalogCapture> {
        let plan = AnalogPlan::new(config, params, self.params())?;

        self.write_registers(&plan.arm_writes())?;
        self.connection().issue(Command::ProgramSpockRegisters)?;
        self.connection().issue(Command::ConfigureDeviceHardware)?;
        self.connection().issue(Command::TriggeredTrace)?;

        let status = self.await_trace_completion()?;
        debug_assert!(status.is_complete());
        let end_address = self.connection().read_hex_replies(1, REPLY_TIMEOUT)?[0];

        let per_channel = plan.samples_per_channel();
        let byte_count = per_channel * plan.sample_width;
        let mut series = Vec::with_capacity(plan.channels.len());
        for (dump_index, &channel) in plan.channels.iter().enumerate() {
            self.write_registers(&plan.dump_writes(end_address, dump_index as u8))?;
            self.connection().issue(Command::ProgramSpockRegisters)?;
            self.connection().issue(Command::DumpBinary)?;
            let raw = self.connection().read_exact(byte_count, DUMP_TIMEOUT)?;
            series.push(AnalogSeries {
                channel,
                volts: plan.samples_to_volts(&raw, channel),
            });
        }

        Ok(AnalogCapture {
            sample_rate_hz: plan.sample_rate_hz,
            series,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn micro() -> DeviceParams {
        DeviceParams::micro()
    }

    fn config(rate: f64, samples: usize) -> AnalogConfig {
        AnalogConfig {
            sample_rate_hz: rate,
            samples,
            channels: vec![],
            voltage_range: None,
            trigger: None,
        }
    }

    fn plan(config: &AnalogConfig) -> Result<AnalogPlan> {
        AnalogPlan::new(config, &AnalogParams::x1(), &micro())
    }

    // --- calibration -------------------------------------------------------

    /// The DAC fit is constrained to pass through the "neutral" points where no
    /// current flows in the DACs: lo=1/3 maps to 1/3 and hi=2/3 to 2/3.
    #[test]
    fn the_calibration_fit_passes_through_its_neutral_points() {
        let params = AnalogParams::x1();
        // Work backwards from the normalised neutral points to volts.
        let low = 1.0 / 3.0 * params.scale + params.offset;
        let high = 2.0 / 3.0 * params.scale + params.offset;
        let (dac_low, dac_high) = params.converter_range(low, high);
        assert!(
            (dac_low - 1.0 / 3.0).abs() < 0.02,
            "dac_low was {dac_low}"
        );
        assert!(
            (dac_high - 2.0 / 3.0).abs() < 0.02,
            "dac_high was {dac_high}"
        );
    }

    #[test]
    fn a_wider_window_spans_a_wider_dac_range() {
        let params = AnalogParams::x1();
        let (narrow_lo, narrow_hi) = params.converter_range(0.0, 3.3);
        let (wide_lo, wide_hi) = params.converter_range(-5.0, 7.0);
        assert!(wide_hi - wide_lo > narrow_hi - narrow_lo);
    }

    #[test]
    fn the_trigger_level_is_normalised_by_the_analog_span() {
        let params = AnalogParams::x1();
        // The zero offset maps to 0.0 on the comparator scale.
        assert!(params.trigger_level(params.offset).abs() < 1e-12);
        // Mid-span maps to roughly 0.5.
        let mid = params.offset + params.scale / 2.0;
        assert!((params.trigger_level(mid) - 0.5).abs() < 1e-9);
    }

    // --- mode selection ----------------------------------------------------

    /// A slow single-channel capture should take the 2-byte Macro mode, which
    /// comes first in the table and gives the best resolution.
    #[test]
    fn slow_single_channel_captures_use_the_macro_mode() {
        let p = plan(&config(100_000.0, 1024)).unwrap();
        assert_eq!(p.trace_mode, TraceMode::Macro);
        assert_eq!(p.buffer_mode, BufferMode::Macro);
        assert_eq!(p.sample_width, 2);
        assert_eq!(p.ticks, 400); // 40 MHz / 100 kHz
    }

    /// Macro's buffer is half as deep (2 bytes/sample), so asking for more
    /// samples than it holds must fall through to a 1-byte mode.
    #[test]
    fn large_captures_fall_through_to_a_narrower_mode() {
        let params = micro();
        let macro_capacity = params.capture_buffer_size / 2;
        // Within Macro's capacity.
        let p = plan(&config(1e6, macro_capacity)).unwrap();
        assert_eq!(p.sample_width, 2);
        // Beyond it: must pick a 1-byte mode instead of failing.
        let p = plan(&config(1e6, macro_capacity + 1)).unwrap();
        assert_eq!(p.sample_width, 1);
        assert_eq!(p.buffer_width, params.capture_buffer_size);
    }

    /// Faster than Macro's floor of 40 ticks drops to the 1-byte Analog mode.
    #[test]
    fn faster_rates_use_the_single_byte_modes() {
        // 40 MHz / 20 ticks = 2 MHz, inside Analog's 15..40.
        let p = plan(&config(2e6, 1024)).unwrap();
        assert_eq!(p.trace_mode, TraceMode::Analog);
        assert_eq!(p.sample_width, 1);
        assert_eq!(p.ticks, 20);

        // 40 MHz / 10 = 4 MHz, inside AnalogFast's 8..14.
        let p = plan(&config(4e6, 1024)).unwrap();
        assert_eq!(p.trace_mode, TraceMode::AnalogFast);

        // 40 MHz / 4 = 10 MHz, inside AnalogShot's 2..5.
        let p = plan(&config(10e6, 1024)).unwrap();
        assert_eq!(p.trace_mode, TraceMode::AnalogShot);
    }

    #[test]
    fn two_channels_select_a_chopped_mode() {
        let mut cfg = config(100_000.0, 1024);
        cfg.channels = vec![AnalogChannel::A, AnalogChannel::B];
        let p = plan(&cfg).unwrap();
        assert_eq!(p.trace_mode, TraceMode::MacroChop);
        assert_eq!(p.buffer_mode, BufferMode::MacroChop);
        assert_eq!(p.channel_mask, 0b11);
        // The two channels share the buffer, so each gets half the samples.
        assert_eq!(p.samples_per_channel(), 512);
    }

    #[test]
    fn a_chopped_capture_keeps_an_even_sample_count() {
        let mut cfg = config(100_000.0, 1001);
        cfg.channels = vec![AnalogChannel::A, AnalogChannel::B];
        let p = plan(&cfg).unwrap();
        assert_eq!(p.samples % 2, 0);
        assert_eq!(p.samples, 1000);
    }

    #[test]
    fn no_channels_requested_captures_channel_a() {
        let p = plan(&config(100_000.0, 64)).unwrap();
        assert_eq!(p.channels, vec![AnalogChannel::A]);
        assert_eq!(p.channel_mask, 0b01);
    }

    #[test]
    fn channel_lists_are_sorted_and_deduped() {
        let mut cfg = config(100_000.0, 64);
        cfg.channels = vec![AnalogChannel::B, AnalogChannel::A, AnalogChannel::B];
        let p = plan(&cfg).unwrap();
        assert_eq!(p.channels, vec![AnalogChannel::A, AnalogChannel::B]);
    }

    // --- validation --------------------------------------------------------

    #[test]
    fn invalid_requests_are_rejected() {
        assert!(plan(&config(1e6, 0)).is_err(), "zero samples");
        assert!(plan(&config(0.0, 64)).is_err(), "zero rate");
        assert!(plan(&config(-1.0, 64)).is_err(), "negative rate");
        assert!(plan(&config(1e9, 64)).is_err(), "absurd rate");
    }

    #[test]
    fn an_inverted_voltage_range_is_rejected() {
        let mut cfg = config(100_000.0, 64);
        cfg.voltage_range = Some((3.0, 1.0));
        assert!(plan(&cfg).is_err());
        cfg.voltage_range = Some((1.0, 1.0));
        assert!(plan(&cfg).is_err(), "a zero-width window is unusable");
    }

    #[test]
    fn the_default_window_is_the_probes_safe_range() {
        let params = AnalogParams::x1();
        let p = plan(&config(100_000.0, 64)).unwrap();
        assert_eq!(p.low, params.safe_low);
        assert_eq!(p.high, params.safe_high);
    }

    #[test]
    fn triggering_on_an_uncaptured_channel_is_rejected() {
        let mut cfg = config(100_000.0, 64);
        cfg.channels = vec![AnalogChannel::A];
        cfg.trigger = Some(AnalogTrigger {
            channel: AnalogChannel::B,
            level: 1.0,
            edge: Edge::Rising,
        });
        assert!(plan(&cfg).is_err());
    }

    // --- triggering --------------------------------------------------------

    #[test]
    fn free_running_captures_have_no_active_trigger_channel() {
        let p = plan(&config(100_000.0, 64)).unwrap();
        assert_eq!(p.trigger_logic, 0x00);
        assert_eq!(p.trigger_mask, 0xff);
        assert_eq!(p.trigger_intro, 0);
        // The comparator type is still selected, as scopething does.
        assert_ne!(p.spock_option & spock_option::TRIGGER_TYPE_COMPARATOR, 0);
    }

    #[test]
    fn a_channel_a_trigger_enables_its_comparator() {
        let mut cfg = config(100_000.0, 64);
        cfg.trigger = Some(AnalogTrigger {
            channel: AnalogChannel::A,
            level: 1.0,
            edge: Edge::Rising,
        });
        let p = plan(&cfg).unwrap();
        assert_eq!(p.trigger_logic, analog_trigger_logic::CHANNEL_A);
        assert_eq!(p.trigger_mask, 0xff ^ analog_trigger_logic::CHANNEL_A);
        assert_ne!(
            p.kitchen_sink_a & kitchen_sink_a::CHANNEL_A_COMPARATOR_ENABLE,
            0
        );
        assert_eq!(p.spock_option & spock_option::TRIGGER_INVERT, 0);
    }

    #[test]
    fn a_falling_trigger_inverts_the_sense() {
        let mut cfg = config(100_000.0, 64);
        cfg.channels = vec![AnalogChannel::B];
        cfg.trigger = Some(AnalogTrigger {
            channel: AnalogChannel::B,
            level: 1.0,
            edge: Edge::Falling,
        });
        let p = plan(&cfg).unwrap();
        assert_eq!(p.trigger_logic, analog_trigger_logic::CHANNEL_B);
        assert_ne!(p.spock_option & spock_option::TRIGGER_INVERT, 0);
        assert_ne!(
            p.kitchen_sink_a & kitchen_sink_a::CHANNEL_B_COMPARATOR_ENABLE,
            0
        );
    }

    #[test]
    fn the_analog_filter_is_always_enabled() {
        let p = plan(&config(100_000.0, 64)).unwrap();
        assert_ne!(p.kitchen_sink_b & kitchen_sink_b::ANALOG_FILTER_ENABLE, 0);
    }

    // --- register emission -------------------------------------------------

    fn value_at(writes: &[(Register, f64)], target: &Register) -> f64 {
        writes
            .iter()
            .find(|(r, _)| r.base() == target.base())
            .map(|(_, v)| *v)
            .unwrap_or_else(|| panic!("register 0x{:02x} not written", target.base()))
    }

    #[test]
    fn arm_writes_enable_analog_and_disable_logic() {
        let p = plan(&config(100_000.0, 1024)).unwrap();
        let writes = p.arm_writes();
        assert_eq!(value_at(&writes, &reg::ANALOG_ENABLE), 1.0);
        assert_eq!(value_at(&writes, &reg::DIGITAL_ENABLE), 0.0);
        assert_eq!(value_at(&writes, &reg::CLOCK_TICKS), 400.0);
        assert_eq!(
            value_at(&writes, &reg::TRACE_MODE),
            TraceMode::Macro as u8 as f64
        );
    }

    #[test]
    fn arm_writes_program_the_adc_window() {
        let p = plan(&config(100_000.0, 64)).unwrap();
        let writes = p.arm_writes();
        assert_eq!(value_at(&writes, &reg::CONVERTER_LO), p.converter_lo);
        assert_eq!(value_at(&writes, &reg::CONVERTER_HI), p.converter_hi);
    }

    /// Two-byte modes need the native dump format, one-byte modes raw.
    #[test]
    fn the_dump_format_follows_the_sample_width() {
        let wide = plan(&config(100_000.0, 64)).unwrap();
        assert_eq!(wide.sample_width, 2);
        let writes = wide.dump_writes(0, 0);
        assert_eq!(
            value_at(&writes, &reg::DUMP_MODE),
            DumpMode::Native as u8 as f64
        );

        let narrow = plan(&config(2e6, 64)).unwrap();
        assert_eq!(narrow.sample_width, 1);
        let writes = narrow.dump_writes(0, 0);
        assert_eq!(
            value_at(&writes, &reg::DUMP_MODE),
            DumpMode::Raw as u8 as f64
        );
    }

    #[test]
    fn each_channel_dumps_from_its_own_index() {
        let mut cfg = config(100_000.0, 1024);
        cfg.channels = vec![AnalogChannel::A, AnalogChannel::B];
        let p = plan(&cfg).unwrap();
        assert_eq!(value_at(&p.dump_writes(0, 0), &reg::DUMP_CHAN), 0.0);
        assert_eq!(value_at(&p.dump_writes(0, 1), &reg::DUMP_CHAN), 1.0);
        // Each dump asks for that channel's share of the samples.
        assert_eq!(value_at(&p.dump_writes(0, 0), &reg::DUMP_COUNT), 512.0);
    }

    // --- sample conversion -------------------------------------------------

    /// A single byte spans the window linearly: 0 at the bottom, 255 near the
    /// top.
    #[test]
    fn single_byte_samples_span_the_window() {
        let mut cfg = config(2e6, 64);
        cfg.voltage_range = Some((0.0, 3.3));
        let p = plan(&cfg).unwrap();
        assert_eq!(p.sample_width, 1);
        let volts = p.samples_to_volts(&[0x00, 0x80, 0xff], AnalogChannel::A);
        assert!((volts[0] - 0.0).abs() < 1e-5, "bottom was {}", volts[0]);
        assert!((volts[1] - 1.65).abs() < 0.02, "middle was {}", volts[1]);
        assert!((volts[2] - 3.3).abs() < 0.02, "top was {}", volts[2]);
    }

    /// Two-byte samples are **big-endian** and biased to mid-scale, unlike the
    /// little-endian register encoding.
    #[test]
    fn wide_samples_are_big_endian_and_mid_biased() {
        let mut cfg = config(100_000.0, 64);
        cfg.voltage_range = Some((0.0, 3.3));
        let p = plan(&cfg).unwrap();
        assert_eq!(p.sample_width, 2);
        // -32768 is the bottom of the window, 0 the middle, 32767 the top.
        let volts = p.samples_to_volts(
            &[0x80, 0x00, 0x00, 0x00, 0x7f, 0xff],
            AnalogChannel::A,
        );
        assert!((volts[0] - 0.0).abs() < 1e-4, "bottom was {}", volts[0]);
        assert!((volts[1] - 1.65).abs() < 0.01, "middle was {}", volts[1]);
        assert!((volts[2] - 3.3).abs() < 0.01, "top was {}", volts[2]);
    }

    /// A truncated wide dump must not panic; the trailing odd byte is dropped.
    #[test]
    fn an_odd_wide_dump_is_truncated_not_panicked() {
        let p = plan(&config(100_000.0, 64)).unwrap();
        let volts = p.samples_to_volts(&[0x00, 0x00, 0x7f], AnalogChannel::A);
        assert_eq!(volts.len(), 1);
    }

    #[test]
    fn conversion_respects_the_programmed_window() {
        let mut cfg = config(2e6, 64);
        cfg.voltage_range = Some((-5.0, 5.0));
        let p = plan(&cfg).unwrap();
        let volts = p.samples_to_volts(&[0x00, 0x80], AnalogChannel::A);
        assert!((volts[0] + 5.0).abs() < 1e-4, "bottom was {}", volts[0]);
        assert!(volts[1].abs() < 0.05, "middle was {}", volts[1]);
    }
}
