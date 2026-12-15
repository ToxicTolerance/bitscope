//! Logic-analyzer capture: planning and execution.
//!
//! The module is split in two deliberately:
//!
//! - [`LogicPlan`] is **pure**. Given a [`CaptureConfig`] and the device's
//!   [`DeviceParams`] it works out the trace mode, clock divider, buffer
//!   geometry, trigger encoding and timeout, and can emit the exact register
//!   writes that configure the device — all without touching hardware. That
//!   makes the tricky arithmetic (mode selection, tick clamping, timeout
//!   limits, trigger bit packing) exhaustively unit-testable.
//! - [`BitScope::capture_logic`] is the **I/O sequence**, and stays short
//!   because every decision was already made by the plan.

use std::time::{Duration, Instant};

use crate::capture::{CaptureConfig, Edge, LogicCapture};
use crate::{Error, Result};

use super::connection::{DUMP_TIMEOUT, REPLY_TIMEOUT};
use super::device::DeviceParams;
use super::map as reg;
use super::protocol::{
    spock_option, BufferMode, Command, DumpMode, TraceMode, TraceStatus, DUMP_CHANNEL_LOGIC,
};
use super::register::Register;
use super::scope::BitScope;

/// Number of logic channels the Micro exposes.
pub const LOGIC_CHANNEL_COUNT: u8 = 8;

/// Tick bounds per logic trace mode, from scopething's `CaptureModes` table.
/// `ticks` is primary-clock periods per sample, so fewer ticks is faster.
const LOGIC_TICKS_MIN: i64 = 5;
const LOGIC_TICKS_MAX: i64 = 16_384;
const LOGIC_FAST_TICKS: i64 = 4;
const LOGIC_SHOT_TICKS_MAX: i64 = 3;

/// Edge-trigger filter width, in samples. The VM counts intro/outro in halves.
pub(super) const TRIGGER_FILTER_SAMPLES: u32 = 8;

/// How long to wait for a trace to leave the `Wait` state before giving up.
pub(super) const TRACE_COMPLETION_TIMEOUT: Duration = Duration::from_secs(10);

/// A fully resolved logic capture, ready to be written to the device.
///
/// Construct with [`LogicPlan::new`]; every field is already validated and
/// clamped to what the hardware can do.
#[derive(Debug, Clone, PartialEq)]
pub struct LogicPlan {
    /// Trace mode chosen for the requested rate.
    pub trace_mode: TraceMode,
    /// Primary-clock periods per sample.
    pub ticks: u32,
    /// Clock divider. Always 1: the logic modes do not scale the clock.
    pub clock_scale: u32,
    /// Samples to capture.
    pub samples: usize,
    /// Capture buffer depth in samples (one byte per sample for pure logic).
    pub buffer_width: usize,
    /// `DigitalEnable` bitmap.
    pub channel_mask: u8,
    /// The channels present in the result, ascending.
    pub channels: Vec<u8>,
    /// `TriggerLogic`: the level each active channel must reach.
    pub trigger_logic: u8,
    /// `TriggerMask`: active channels have their bit **cleared** (scopething's
    /// encoding — see [`LogicPlan::new`]).
    pub trigger_mask: u8,
    /// `SpockOption` bits.
    pub spock_option: u8,
    /// Pre-trigger sample count.
    pub trace_intro: u32,
    /// Post-trigger sample count.
    pub trace_outro: u32,
    /// Edge-filter intro, in samples (halved when written).
    pub trigger_intro: u32,
    /// Edge-filter outro, in samples (halved when written).
    pub trigger_outro: u32,
    /// Auto-trace timeout, in timeout-clock ticks.
    pub timeout_ticks: f64,
    /// The sample rate actually achieved.
    pub sample_rate_hz: f64,
}

impl LogicPlan {
    /// Resolve `config` against a device's capabilities.
    ///
    /// # Errors
    /// [`Error::BadConfig`] when the request cannot be satisfied: zero samples,
    /// a non-positive or above-ceiling rate, more samples than the buffer
    /// holds, an out-of-range trigger channel, or a capture so long that the
    /// auto timeout register would overflow.
    pub fn new(config: &CaptureConfig, params: &DeviceParams) -> Result<Self> {
        if config.samples == 0 {
            return Err(Error::BadConfig("samples must be > 0".into()));
        }
        if config.sample_rate_hz <= 0.0 {
            return Err(Error::BadConfig("sample_rate_hz must be > 0".into()));
        }

        // Pick the slowest mode that can hit the requested rate; the logic
        // modes partition the tick range between them.
        let requested_ticks = (params.primary_clock_rate / config.sample_rate_hz).round() as i64;
        if requested_ticks < 1 {
            return Err(Error::BadConfig(format!(
                "sample rate {:.0} Hz exceeds the {:.0} Hz logic ceiling",
                config.sample_rate_hz, params.primary_clock_rate
            )));
        }
        // Rates are *clamped* to the achievable range at both ends rather than
        // rejected: too slow degrades to the slowest mode, and too fast to one
        // tick per sample (the full primary clock). Either way the realised
        // rate is reported in `sample_rate_hz`, which is what decoders use, so
        // a clamp is visible to the caller rather than silent. Only a request
        // so fast that it rounds below one tick is impossible to serve at all.
        let (trace_mode, ticks) = if requested_ticks >= LOGIC_TICKS_MIN {
            (TraceMode::Logic, requested_ticks.min(LOGIC_TICKS_MAX))
        } else if requested_ticks == LOGIC_FAST_TICKS {
            (TraceMode::LogicFast, LOGIC_FAST_TICKS)
        } else {
            debug_assert!((1..=LOGIC_SHOT_TICKS_MAX).contains(&requested_ticks));
            (TraceMode::LogicShot, requested_ticks)
        };
        let ticks = ticks as u32;
        let clock_scale = 1u32;

        // Pure logic packs one byte per sample, so the buffer depth in samples
        // is its depth in bytes.
        let buffer_width = params.capture_buffer_size;
        if config.samples > buffer_width {
            return Err(Error::BadConfig(format!(
                "{} samples exceeds the {buffer_width}-sample logic buffer",
                config.samples
            )));
        }

        // No channels requested means "capture everything".
        let (channel_mask, channels) = Self::resolve_channels(&config.logic_channels)?;

        // Trigger encoding. scopething clears the mask bit of each *active*
        // channel and sets its wanted level in TriggerLogic; untriggered
        // channels keep their mask bit set. Without a trigger, every bit stays
        // set (no active channel) and the auto timeout ends the trace.
        let mut spock = spock_option::TRIGGER_TYPE_SAMPLED;
        let (trigger_logic, trigger_mask) = match &config.trigger {
            Some(trigger) => {
                if trigger.channel >= LOGIC_CHANNEL_COUNT {
                    return Err(Error::BadConfig(format!(
                        "trigger channel {} is outside 0..={}",
                        trigger.channel,
                        LOGIC_CHANNEL_COUNT - 1
                    )));
                }
                if trigger.edge == Edge::Falling {
                    spock |= spock_option::TRIGGER_INVERT;
                }
                let bit = 1u8 << trigger.channel;
                (bit, !bit)
            }
            None => (0x00, 0xff),
        };

        // Buffer geometry: capture entirely post-trigger (no pre-trigger).
        //
        // The outro filter is left at its nominal width even when free-running
        // — it is inert without an active trigger channel, and this is the
        // exact register set validated against the hardware. The intro filter
        // only applies when actually waiting for an edge.
        let trigger_outro = TRIGGER_FILTER_SAMPLES;
        let trigger_intro = if config.trigger.is_some() {
            TRIGGER_FILTER_SAMPLES
        } else {
            0
        };
        let trace_intro = 0;
        let trace_outro = config.samples as u32;

        let timeout_ticks = Self::auto_timeout_ticks(config.samples, ticks, clock_scale, params)?;

        Ok(Self {
            trace_mode,
            ticks,
            clock_scale,
            samples: config.samples,
            buffer_width,
            channel_mask,
            channels,
            trigger_logic,
            trigger_mask,
            spock_option: spock,
            trace_intro,
            trace_outro,
            trigger_intro,
            trigger_outro,
            timeout_ticks,
            sample_rate_hz: params.primary_clock_rate / (ticks as f64 * clock_scale as f64),
        })
    }

    /// Turn a requested channel list into an enable mask and a sorted, deduped
    /// channel list. An empty request means all channels.
    fn resolve_channels(requested: &[u8]) -> Result<(u8, Vec<u8>)> {
        if requested.is_empty() {
            let all = (0..LOGIC_CHANNEL_COUNT).collect();
            return Ok((0xff, all));
        }
        let mut channels = requested.to_vec();
        channels.sort_unstable();
        channels.dedup();
        if let Some(&bad) = channels.iter().find(|&&c| c >= LOGIC_CHANNEL_COUNT) {
            return Err(Error::BadConfig(format!(
                "logic channel {bad} is outside 0..={}",
                LOGIC_CHANNEL_COUNT - 1
            )));
        }
        let mask = channels.iter().fold(0u8, |m, &c| m | (1u8 << c));
        Ok((mask, channels))
    }

    /// Auto-trace timeout in timeout-clock ticks; see
    /// [`DeviceParams::auto_timeout_ticks`] for the policy.
    fn auto_timeout_ticks(
        samples: usize,
        ticks: u32,
        clock_scale: u32,
        params: &DeviceParams,
    ) -> Result<f64> {
        let fill_seconds = params.fill_seconds(samples, ticks, clock_scale);
        params.auto_timeout_ticks(fill_seconds).ok_or_else(|| {
            Error::BadConfig(format!(
                "capture of {samples} samples at {:.0} Hz needs a longer auto \
                 timeout than the VM supports; use fewer samples or a higher rate",
                params.primary_clock_rate / (ticks as f64 * clock_scale as f64)
            ))
        })
    }

    /// The register writes that arm this capture.
    pub fn arm_writes(&self) -> Vec<(Register, f64)> {
        vec![
            (reg::TRACE_MODE, self.trace_mode as u8 as f64),
            (reg::BUFFER_MODE, BufferMode::Single as u8 as f64),
            (reg::SAMPLE_ADDRESS, 0.0),
            (reg::CLOCK_TICKS, self.ticks as f64),
            (reg::CLOCK_SCALE, self.clock_scale as f64),
            (reg::TRIGGER_LOGIC, self.trigger_logic as f64),
            (reg::TRIGGER_MASK, self.trigger_mask as f64),
            (reg::TRACE_INTRO, self.trace_intro as f64),
            (reg::TRACE_OUTRO, self.trace_outro as f64),
            (reg::TRACE_DELAY, 0.0),
            (reg::TIMEOUT, self.timeout_ticks),
            // The VM counts the edge filter in half-samples.
            (reg::TRIGGER_INTRO, (self.trigger_intro / 2) as f64),
            (reg::TRIGGER_OUTRO, (self.trigger_outro / 2) as f64),
            (reg::PRELUDE, 0.0),
            (reg::SPOCK_OPTION, self.spock_option as f64),
            (reg::KITCHEN_SINK_A, 0.0),
            (reg::KITCHEN_SINK_B, 0.0),
            (reg::ANALOG_ENABLE, 0.0),
            (reg::DIGITAL_ENABLE, self.channel_mask as f64),
        ]
    }

    /// The register writes that dump the captured samples, given the buffer
    /// write address the device reported when the trace finished.
    ///
    /// The device reports where it *stopped* writing, so we rewind by the
    /// sample count, wrapping around the circular buffer.
    pub fn dump_writes(&self, end_address: i64) -> Vec<(Register, f64)> {
        let start =
            (end_address - self.samples as i64).rem_euclid(self.buffer_width as i64) as f64;
        vec![
            (reg::SAMPLE_ADDRESS, start),
            (reg::DUMP_MODE, DumpMode::Raw as u8 as f64),
            (reg::DUMP_CHAN, DUMP_CHANNEL_LOGIC),
            (reg::DUMP_COUNT, self.samples as f64),
            (reg::DUMP_REPEAT, 1.0),
            (reg::DUMP_SEND, 1.0),
            (reg::DUMP_SKIP, 0.0),
        ]
    }
}

impl BitScope {
    /// Capture one logic trace.
    ///
    /// Plans the capture (see [`LogicPlan`]), arms the trace, waits for it to
    /// complete, then dumps the packed logic buffer into a [`LogicCapture`]
    /// holding one `u32` per sample where bit `c` is logic channel `c`.
    ///
    /// With `config.trigger` set, the capture waits for that edge; without one
    /// it free-runs and ends on the auto timeout. Either way it cannot block
    /// indefinitely.
    pub fn capture_logic(&mut self, config: &CaptureConfig) -> Result<LogicCapture> {
        let plan = LogicPlan::new(config, self.params())?;

        // Arm.
        self.write_registers(&plan.arm_writes())?;
        self.connection().issue(Command::ProgramSpockRegisters)?;
        self.connection().issue(Command::ConfigureDeviceHardware)?;
        self.connection().issue(Command::TriggeredTrace)?;

        let status = self.await_trace_completion()?;
        debug_assert!(status.is_complete());

        // The device reports the final buffer write address as one more reply.
        let end_address = self.connection().read_hex_replies(1, REPLY_TIMEOUT)?[0];

        // Dump.
        self.write_registers(&plan.dump_writes(end_address))?;
        self.connection().issue(Command::ProgramSpockRegisters)?;
        self.connection().issue(Command::DumpBinary)?;
        let raw = self.connection().read_exact(plan.samples, DUMP_TIMEOUT)?;

        Ok(LogicCapture {
            sample_rate_hz: plan.sample_rate_hz,
            channels: plan.channels,
            // One byte per sample, bit c = channel c.
            samples: raw.iter().map(|&byte| byte as u32).collect(),
        })
    }

    /// Poll trace status until it leaves [`TraceStatus::Wait`].
    ///
    /// Each poll yields two replies: the status code and a timestamp. On an
    /// overall timeout the trace is cancelled so the device is not left armed.
    ///
    /// Shared with the analog capture path, which arms traces the same way.
    pub(super) fn await_trace_completion(&mut self) -> Result<TraceStatus> {
        let deadline = Instant::now() + TRACE_COMPLETION_TIMEOUT;
        loop {
            if Instant::now() >= deadline {
                // Best effort: leaving the device armed would break the next
                // capture, so try to cancel even though we are already failing.
                let _ = self.connection().issue(Command::CancelTrace);
                return Err(Error::Timeout);
            }
            let replies = self.connection().read_hex_replies(2, REPLY_TIMEOUT)?;
            let code = replies[0];
            let status = TraceStatus::from_code(code).ok_or_else(|| {
                Error::Protocol(format!("unexpected trace status 0x{code:02x}"))
            })?;
            match status {
                TraceStatus::Wait => continue,
                TraceStatus::Stop => {
                    return Err(Error::Protocol("trace was cancelled".into()))
                }
                complete => return Ok(complete),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::capture::Trigger;

    fn micro() -> DeviceParams {
        DeviceParams::micro()
    }

    fn config(rate: f64, samples: usize) -> CaptureConfig {
        CaptureConfig {
            sample_rate_hz: rate,
            samples,
            logic_channels: vec![],
            trigger: None,
        }
    }

    // --- mode and clock selection -----------------------------------------

    #[test]
    fn one_megahertz_uses_logic_mode_with_forty_ticks() {
        let plan = LogicPlan::new(&config(1e6, 1024), &micro()).unwrap();
        assert_eq!(plan.trace_mode, TraceMode::Logic);
        assert_eq!(plan.ticks, 40); // 40 MHz / 1 MHz
        assert_eq!(plan.sample_rate_hz, 1e6);
    }

    #[test]
    fn eight_megahertz_is_the_fastest_plain_logic_rate() {
        // 40 MHz / 5 ticks = 8 MHz, the Logic mode floor.
        let plan = LogicPlan::new(&config(8e6, 1024), &micro()).unwrap();
        assert_eq!(plan.trace_mode, TraceMode::Logic);
        assert_eq!(plan.ticks, 5);
    }

    #[test]
    fn ten_megahertz_switches_to_logic_fast() {
        // 40 MHz / 4 = 10 MHz.
        let plan = LogicPlan::new(&config(10e6, 1024), &micro()).unwrap();
        assert_eq!(plan.trace_mode, TraceMode::LogicFast);
        assert_eq!(plan.ticks, 4);
    }

    #[test]
    fn very_fast_rates_use_logic_shot() {
        // 40 MHz / 2 = 20 MHz.
        let plan = LogicPlan::new(&config(20e6, 1024), &micro()).unwrap();
        assert_eq!(plan.trace_mode, TraceMode::LogicShot);
        assert_eq!(plan.ticks, 2);
        // The full 40 MHz is one tick per sample.
        let plan = LogicPlan::new(&config(40e6, 1024), &micro()).unwrap();
        assert_eq!(plan.ticks, 1);
    }

    /// Above 40 MHz the plan clamps to one tick per sample and says so in
    /// `sample_rate_hz`, rather than pretending to honour the request.
    #[test]
    fn rates_above_the_primary_clock_clamp_to_it() {
        let plan = LogicPlan::new(&config(80e6, 1024), &micro()).unwrap();
        assert_eq!(plan.ticks, 1);
        assert_eq!(plan.sample_rate_hz, 40e6);
    }

    /// A rate so high that it rounds below a single tick cannot be served.
    #[test]
    fn absurdly_fast_rates_are_rejected() {
        let err = LogicPlan::new(&config(1e9, 1024), &micro()).unwrap_err();
        assert!(matches!(err, Error::BadConfig(_)), "got {err}");
    }

    #[test]
    fn very_slow_rates_clamp_to_the_slowest_mode() {
        // 40 MHz / 16384 ≈ 2441 Hz is the floor; ask for far slower.
        let plan = LogicPlan::new(&config(100.0, 64), &micro()).unwrap();
        assert_eq!(plan.ticks, LOGIC_TICKS_MAX as u32);
        // The realised rate is reported honestly, not the requested one.
        assert!(plan.sample_rate_hz > 100.0);
    }

    // --- validation --------------------------------------------------------

    #[test]
    fn zero_samples_is_rejected() {
        let err = LogicPlan::new(&config(1e6, 0), &micro()).unwrap_err();
        assert!(matches!(err, Error::BadConfig(_)), "got {err}");
    }

    #[test]
    fn non_positive_rate_is_rejected() {
        assert!(LogicPlan::new(&config(0.0, 64), &micro()).is_err());
        assert!(LogicPlan::new(&config(-1.0, 64), &micro()).is_err());
    }

    #[test]
    fn more_samples_than_the_buffer_is_rejected() {
        let params = micro();
        let too_many = params.capture_buffer_size + 1;
        let err = LogicPlan::new(&config(1e6, too_many), &params).unwrap_err();
        assert!(matches!(err, Error::BadConfig(_)), "got {err}");
        // Exactly full is fine.
        assert!(LogicPlan::new(&config(8e6, params.capture_buffer_size), &params).is_ok());
    }

    #[test]
    fn a_capture_too_long_for_the_auto_timeout_is_rejected() {
        // Slow rate x many samples overflows the 16-bit timeout register.
        let err = LogicPlan::new(&config(2_500.0, 12_288), &micro()).unwrap_err();
        assert!(matches!(err, Error::BadConfig(_)), "got {err}");
    }

    #[test]
    fn the_timeout_always_fits_its_register() {
        let plan = LogicPlan::new(&config(1e6, 4096), &micro()).unwrap();
        assert!(plan.timeout_ticks > 0.0);
        assert!(plan.timeout_ticks <= reg::TIMEOUT.maximum_value());
    }

    // --- channels ----------------------------------------------------------

    #[test]
    fn no_channels_requested_captures_all_eight() {
        let plan = LogicPlan::new(&config(1e6, 64), &micro()).unwrap();
        assert_eq!(plan.channel_mask, 0xff);
        assert_eq!(plan.channels, vec![0, 1, 2, 3, 4, 5, 6, 7]);
    }

    #[test]
    fn requested_channels_become_a_bitmask() {
        let mut cfg = config(1e6, 64);
        cfg.logic_channels = vec![0, 3];
        let plan = LogicPlan::new(&cfg, &micro()).unwrap();
        assert_eq!(plan.channel_mask, 0b0000_1001);
        assert_eq!(plan.channels, vec![0, 3]);
    }

    #[test]
    fn channel_lists_are_sorted_and_deduped() {
        let mut cfg = config(1e6, 64);
        cfg.logic_channels = vec![5, 1, 5, 1, 2];
        let plan = LogicPlan::new(&cfg, &micro()).unwrap();
        assert_eq!(plan.channels, vec![1, 2, 5]);
        assert_eq!(plan.channel_mask, 0b0010_0110);
    }

    #[test]
    fn out_of_range_channels_are_rejected() {
        let mut cfg = config(1e6, 64);
        cfg.logic_channels = vec![0, 8];
        let err = LogicPlan::new(&cfg, &micro()).unwrap_err();
        assert!(matches!(err, Error::BadConfig(_)), "got {err}");
    }

    // --- triggering --------------------------------------------------------

    #[test]
    fn no_trigger_leaves_every_mask_bit_set() {
        let plan = LogicPlan::new(&config(1e6, 64), &micro()).unwrap();
        assert_eq!(plan.trigger_logic, 0x00);
        assert_eq!(plan.trigger_mask, 0xff);
        assert_eq!(plan.spock_option, spock_option::TRIGGER_TYPE_SAMPLED);
        // No intro filter when free-running; the outro keeps its nominal width
        // (inert without an active trigger channel).
        assert_eq!(plan.trigger_intro, 0);
        assert_eq!(plan.trigger_outro, TRIGGER_FILTER_SAMPLES);
    }

    #[test]
    fn a_rising_trigger_clears_its_mask_bit_and_sets_its_level() {
        let mut cfg = config(1e6, 64);
        cfg.trigger = Some(Trigger {
            channel: 3,
            edge: Edge::Rising,
        });
        let plan = LogicPlan::new(&cfg, &micro()).unwrap();
        assert_eq!(plan.trigger_logic, 0b0000_1000);
        assert_eq!(plan.trigger_mask, 0b1111_0111);
        // Rising is the un-inverted sense.
        assert_eq!(plan.spock_option & spock_option::TRIGGER_INVERT, 0);
        assert_eq!(plan.trigger_intro, TRIGGER_FILTER_SAMPLES);
    }

    #[test]
    fn a_falling_trigger_sets_the_invert_bit() {
        let mut cfg = config(1e6, 64);
        cfg.trigger = Some(Trigger {
            channel: 0,
            edge: Edge::Falling,
        });
        let plan = LogicPlan::new(&cfg, &micro()).unwrap();
        assert_ne!(plan.spock_option & spock_option::TRIGGER_INVERT, 0);
    }

    #[test]
    fn an_out_of_range_trigger_channel_is_rejected() {
        let mut cfg = config(1e6, 64);
        cfg.trigger = Some(Trigger {
            channel: 9,
            edge: Edge::Rising,
        });
        assert!(LogicPlan::new(&cfg, &micro()).is_err());
    }

    // --- register emission -------------------------------------------------

    #[test]
    fn arm_writes_carry_the_planned_values() {
        let plan = LogicPlan::new(&config(1e6, 1024), &micro()).unwrap();
        let writes = plan.arm_writes();
        let value_at = |target: &Register| {
            writes
                .iter()
                .find(|(r, _)| r.base() == target.base())
                .map(|(_, v)| *v)
                .unwrap_or_else(|| panic!("register 0x{:02x} not written", target.base()))
        };
        assert_eq!(value_at(&reg::TRACE_MODE), TraceMode::Logic as u8 as f64);
        assert_eq!(value_at(&reg::CLOCK_TICKS), 40.0);
        assert_eq!(value_at(&reg::CLOCK_SCALE), 1.0);
        assert_eq!(value_at(&reg::DIGITAL_ENABLE), 255.0);
        assert_eq!(value_at(&reg::TRACE_OUTRO), 1024.0);
        assert_eq!(value_at(&reg::ANALOG_ENABLE), 0.0);
    }

    #[test]
    fn the_edge_filter_is_written_in_half_samples() {
        let mut cfg = config(1e6, 64);
        cfg.trigger = Some(Trigger {
            channel: 1,
            edge: Edge::Rising,
        });
        let plan = LogicPlan::new(&cfg, &micro()).unwrap();
        let writes = plan.arm_writes();
        let intro = writes
            .iter()
            .find(|(r, _)| r.base() == reg::TRIGGER_INTRO.base())
            .unwrap()
            .1;
        assert_eq!(intro, (TRIGGER_FILTER_SAMPLES / 2) as f64);
    }

    #[test]
    fn dump_rewinds_from_the_reported_end_address() {
        let plan = LogicPlan::new(&config(1e6, 1000), &micro()).unwrap();
        let writes = plan.dump_writes(5000);
        let start = writes
            .iter()
            .find(|(r, _)| r.base() == reg::SAMPLE_ADDRESS.base())
            .unwrap()
            .1;
        assert_eq!(start, 4000.0);
    }

    #[test]
    fn dump_wraps_around_the_circular_buffer() {
        let params = micro();
        let plan = LogicPlan::new(&config(1e6, 1000), &params).unwrap();
        // Ending at 500 means the capture began 500 samples before the wrap.
        let writes = plan.dump_writes(500);
        let start = writes
            .iter()
            .find(|(r, _)| r.base() == reg::SAMPLE_ADDRESS.base())
            .unwrap()
            .1;
        assert_eq!(start, (params.capture_buffer_size - 500) as f64);
    }

    #[test]
    fn dump_requests_the_packed_logic_channel() {
        let plan = LogicPlan::new(&config(1e6, 64), &micro()).unwrap();
        let writes = plan.dump_writes(0);
        let channel = writes
            .iter()
            .find(|(r, _)| r.base() == reg::DUMP_CHAN.base())
            .unwrap()
            .1;
        assert_eq!(channel, DUMP_CHANNEL_LOGIC);
    }
}
