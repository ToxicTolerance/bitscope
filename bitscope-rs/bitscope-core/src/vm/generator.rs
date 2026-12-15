//! Signal generation: the square-wave clock generator and the analog AWG.
//!
//! The Micro can *source* signals as well as capture them, through two
//! facilities that share one hardware block (so only one may run at a time):
//!
//! - **Clock generator** — a digital square wave on the channel-5 pin.
//! - **AWG** — an analog arbitrary waveform on the AWG pin, built by
//!   synthesizing a shape into a wavetable and playing it out of a sample
//!   buffer.
//!
//! As in [`super::logic`], the arithmetic is separated from the I/O:
//! [`AwgPlan`] solves the frequency problem as a pure function and is
//! unit-tested, while the `BitScope` methods just write registers in order.

use crate::{Error, Result};

use super::device::DeviceParams;
use super::map as reg;
use super::protocol::{
    generator_cmd, kitchen_sink_b, Command, AWG_MARK, AWG_OPTION, AWG_REST_LEVEL, AWG_SPACE,
    CLOCK_CONTROL_ENABLE, MAP5_CLOCK_OUTPUT,
};
use super::register::Register;
use super::scope::BitScope;

/// Clock-generator duty cycle. The VM expresses duty as the falling-edge phase
/// within the period, so 0.5 is a square wave.
const CLOCK_DUTY: f64 = 0.5;

/// Fewest primary-clock ticks the clock generator will accept per period.
const CLOCK_MIN_TICKS: f64 = 2.0;

/// A built-in waveform shape the VM can synthesize.
///
/// Discriminants are the `Mode` values written alongside
/// [`Command::SynthesizeWavetable`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Waveform {
    Sine = 0,
    Triangle = 1,
    Exponential = 2,
    Square = 3,
}

impl Waveform {
    /// Parse a shape name, accepting common abbreviations.
    pub fn parse(name: &str) -> Option<Self> {
        match name.to_ascii_lowercase().as_str() {
            "sine" | "sin" => Some(Self::Sine),
            "triangle" | "tri" => Some(Self::Triangle),
            "exponential" | "exp" => Some(Self::Exponential),
            "square" | "sqr" => Some(Self::Square),
            _ => None,
        }
    }
}

/// What to generate.
///
/// `min_samples` and `max_error` together set the reachable frequency range,
/// and they trade against each other:
///
/// - **`min_samples`** is the fewest wavetable points per cycle. The ceiling is
///   `primary_clock_rate / (min_samples * awg_minimum_clock)` — about 24 kHz at
///   the default 50 points on a Micro, or ~400 kHz at 3. Fewer points means a
///   coarser shape, which matters far more for a sine than for a square.
/// - **`max_error`** is the largest relative frequency error accepted when no
///   exact solution exists. Exact hits thin out at high frequencies, so a tight
///   tolerance will reject them.
#[derive(Debug, Clone, Copy)]
pub struct AwgConfig {
    /// Target frequency, Hz.
    pub frequency: f64,
    /// Shape to synthesize.
    pub waveform: Waveform,
    /// Output range low bound, volts.
    pub low: f64,
    /// Output range high bound, volts.
    pub high: f64,
    /// Fewest wavetable points per cycle.
    pub min_samples: f64,
    /// Largest acceptable relative frequency error (1e-4 = 0.01%).
    pub max_error: f64,
    /// Duty-cycle ratio handed to the synthesizer (0.5 = symmetric).
    pub ratio: f64,
}

impl Default for AwgConfig {
    fn default() -> Self {
        Self {
            frequency: 1_000.0,
            waveform: Waveform::Sine,
            low: 0.0,
            high: 3.3,
            min_samples: 50.0,
            max_error: 1e-4,
            ratio: 0.5,
        }
    }
}

/// A solved AWG setup.
///
/// ## The frequency problem
///
/// The VM plays `cycles` whole waveform cycles out of a `buffer_points`-point
/// sample buffer, advancing one point every `clock_ticks` primary-clock ticks.
/// The output frequency is therefore quantised to:
///
/// ```text
/// frequency = primary_clock_rate * cycles / buffer_points / clock_ticks
/// ```
///
/// [`AwgPlan::solve`] searches the usable `clock_ticks` range for an exact hit,
/// and otherwise keeps the closest candidate inside `max_error`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AwgPlan {
    /// Points in the output sample buffer.
    pub buffer_points: i64,
    /// Whole waveform cycles held in that buffer.
    pub cycles: i64,
    /// Primary-clock ticks per output point.
    pub clock_ticks: i64,
    /// The frequency this setup actually produces.
    pub actual_frequency: f64,
}

impl AwgPlan {
    /// Solve `config` against a device's capabilities.
    ///
    /// # Errors
    /// [`Error::BadConfig`] when the request is invalid (non-positive
    /// frequency, a voltage range outside the DAC, nonsensical knobs) or when
    /// no achievable frequency lies within tolerance. The messages name the
    /// knob to change.
    pub fn solve(config: &AwgConfig, params: &DeviceParams) -> Result<Self> {
        let AwgConfig {
            frequency,
            low,
            high,
            min_samples,
            max_error,
            ..
        } = *config;

        if frequency <= 0.0 {
            return Err(Error::BadConfig("frequency must be > 0".into()));
        }
        let vmax = params.awg_maximum_voltage;
        if high < 0.0 || high > vmax {
            return Err(Error::BadConfig(format!(
                "high must be within 0..={vmax} V"
            )));
        }
        if low < 0.0 || low > high {
            return Err(Error::BadConfig("low must be within 0..=high".into()));
        }
        if min_samples < 1.0 {
            return Err(Error::BadConfig("min_samples must be >= 1".into()));
        }
        if max_error <= 0.0 {
            return Err(Error::BadConfig("max_error must be > 0".into()));
        }

        let primary = params.primary_clock_rate;
        let buffer = params.awg_sample_buffer_size as f64;

        // The usable sample-clock window: slow enough to give min_samples
        // points per cycle, fast enough that a whole cycle fits the buffer.
        let max_clock = reg::CLOCK
            .maximum_value()
            .min((primary / frequency / min_samples).floor()) as i64;
        let min_clock = params
            .awg_minimum_clock
            .max((primary / frequency / buffer).ceil() as i64);
        if min_clock > max_clock {
            // This is nearly always the min_samples ceiling, so say so: the fix
            // is to lower it, which is not obvious from "out of range".
            let ceiling = primary / (min_samples * params.awg_minimum_clock as f64);
            return Err(Error::BadConfig(format!(
                "{frequency} Hz is out of range at {min_samples} points/cycle \
                 (ceiling {ceiling:.0} Hz); lower min_samples to go higher"
            )));
        }

        let mut best: Option<(f64, Self)> = None;
        for clock_ticks in min_clock..=max_clock {
            let points_per_cycle = primary / frequency / clock_ticks as f64;
            let cycles = (buffer / points_per_cycle) as i64;
            if cycles < 1 {
                continue;
            }
            let buffer_points = (cycles as f64 * points_per_cycle).round() as i64;
            if buffer_points < 1 {
                continue;
            }
            let actual_frequency =
                primary * cycles as f64 / buffer_points as f64 / clock_ticks as f64;
            let candidate = Self {
                buffer_points,
                cycles,
                clock_ticks,
                actual_frequency,
            };
            if actual_frequency == frequency {
                return Ok(candidate);
            }
            let error = (frequency - actual_frequency).abs() / frequency;
            if error < max_error && best.map_or(true, |(best_error, _)| error < best_error) {
                best = Some((error, candidate));
            }
        }

        best.map(|(_, plan)| plan).ok_or_else(|| {
            Error::BadConfig(format!(
                "no achievable frequency within {:.4}% of {frequency} Hz; \
                 raise max_error or adjust min_samples",
                max_error * 100.0
            ))
        })
    }

    /// Relative error against the requested frequency.
    pub fn relative_error(&self, requested: f64) -> f64 {
        (self.actual_frequency - requested).abs() / requested
    }
}

/// A solved clock-generator setup.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClockPlan {
    /// Primary-clock ticks per period.
    pub ticks: f64,
    /// Tick within the period at which the output falls.
    pub fall_tick: f64,
    /// The frequency this setup actually produces.
    pub actual_frequency: f64,
}

impl ClockPlan {
    /// Solve for the nearest achievable square-wave frequency.
    ///
    /// The generator divides the primary clock by an integer tick count, so the
    /// output is quantised to `primary_clock_rate / ticks`.
    pub fn solve(frequency: f64, params: &DeviceParams) -> Result<Self> {
        if frequency <= 0.0 {
            return Err(Error::BadConfig("clock frequency must be > 0".into()));
        }
        let ticks = (params.primary_clock_rate / frequency)
            .round()
            .clamp(CLOCK_MIN_TICKS, reg::CLOCK.maximum_value());
        let fall_tick = (ticks * CLOCK_DUTY).round().clamp(1.0, ticks - 1.0);
        Ok(Self {
            ticks,
            fall_tick,
            actual_frequency: params.primary_clock_rate / ticks,
        })
    }

    /// The register writes that start the clock generator.
    pub fn start_writes(&self) -> Vec<(Register, f64)> {
        vec![
            (reg::MAP5, MAP5_CLOCK_OUTPUT),
            (reg::CLOCK, self.ticks),
            (reg::RISE, 0.0),
            (reg::FALL, self.fall_tick),
            (reg::CONTROL, CLOCK_CONTROL_ENABLE),
            (reg::CMD, generator_cmd::START_CLOCK),
            (reg::MODE, 0.0),
        ]
    }
}

impl BitScope {
    /// Start the clock generator, driving a square wave out of the channel-5
    /// pin. Returns the frequency actually produced.
    ///
    /// # Errors
    /// Fails if the AWG is running — they share one hardware block.
    pub fn start_clock(&mut self, frequency: f64) -> Result<f64> {
        if self.is_awg_running() {
            return Err(Error::BadConfig(
                "cannot start the clock while the waveform generator is running".into(),
            ));
        }
        let plan = ClockPlan::solve(frequency, self.params())?;
        self.write_registers(&plan.start_writes())?;
        self.connection().issue(Command::ControlClockGenerator)?;
        self.set_clock_running(true);
        Ok(plan.actual_frequency)
    }

    /// Stop the clock generator and release the channel-5 pin.
    pub fn stop_clock(&mut self) -> Result<()> {
        self.write_registers(&[
            (reg::MAP5, 0.0),
            (reg::CMD, generator_cmd::STOP),
            (reg::MODE, 0.0),
        ])?;
        self.connection().issue(Command::ControlClockGenerator)?;
        self.set_clock_running(false);
        Ok(())
    }

    /// Start the arbitrary waveform generator. Returns the frequency actually
    /// produced.
    ///
    /// The sequence is: synthesize the shape into the wavetable, translate it
    /// into the output buffer with amplitude/offset/phase-step, start the
    /// sample clock, then enable the output.
    ///
    /// # Errors
    /// Fails if the clock generator is running (shared hardware), or if
    /// [`AwgPlan::solve`] cannot reach the requested frequency.
    pub fn start_waveform(&mut self, config: &AwgConfig) -> Result<f64> {
        if self.is_clock_running() {
            return Err(Error::BadConfig(
                "cannot start the waveform generator while the clock is running".into(),
            ));
        }
        let params = *self.params();
        let plan = AwgPlan::solve(config, &params)?;

        // 1. Synthesize the shape into the wavetable.
        self.write_registers(&[
            (reg::CMD, generator_cmd::SETUP),
            (reg::MODE, config.waveform as u8 as f64),
            (reg::RATIO, config.ratio),
        ])?;
        self.connection().issue(Command::SynthesizeWavetable)?;

        // 2. Translate it into the output buffer. Level and Offset are
        //    fractions of full scale; Ratio is the wavetable phase step.
        let midpoint_offset = (config.high + config.low) / 2.0 - params.awg_maximum_voltage / 2.0;
        let phase_step =
            plan.cycles as f64 * params.awg_wavetable_size as f64 / plan.buffer_points as f64;
        self.write_registers(&[
            (reg::CMD, generator_cmd::SETUP),
            (reg::MODE, 0.0),
            (
                reg::LEVEL,
                (config.high - config.low) / params.awg_maximum_voltage,
            ),
            (reg::OFFSET, midpoint_offset / params.awg_maximum_voltage),
            (reg::RATIO, phase_step),
            (reg::INDEX, 0.0),
            (reg::ADDRESS, 0.0),
            (reg::SIZE, plan.buffer_points as f64),
        ])?;
        self.connection().issue(Command::TranslateWavetable)?;

        // 3. Run the sample clock over the buffer; Modulo wraps it.
        self.write_registers(&[
            (reg::CMD, generator_cmd::START_WAVEFORM),
            (reg::MODE, 0.0),
            (reg::CLOCK, plan.clock_ticks as f64),
            (reg::MODULO, plan.buffer_points as f64),
            (reg::MARK, AWG_MARK),
            (reg::SPACE, AWG_SPACE),
            (reg::REST, AWG_REST_LEVEL),
            (reg::OPTION, AWG_OPTION),
        ])?;
        self.connection().issue(Command::ControlClockGenerator)?;

        // 4. Enable the output.
        self.write_registers(&[(
            reg::KITCHEN_SINK_B,
            kitchen_sink_b::WAVEFORM_GENERATOR_ENABLE as f64,
        )])?;
        self.connection().issue(Command::ConfigureDeviceHardware)?;

        self.set_awg_running(true);
        Ok(plan.actual_frequency)
    }

    /// Stop the arbitrary waveform generator and disable its output.
    pub fn stop_waveform(&mut self) -> Result<()> {
        self.write_registers(&[(reg::CMD, generator_cmd::STOP), (reg::MODE, 0.0)])?;
        self.connection().issue(Command::ControlClockGenerator)?;
        self.write_registers(&[(reg::KITCHEN_SINK_B, 0.0)])?;
        self.connection().issue(Command::ConfigureDeviceHardware)?;
        self.set_awg_running(false);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn micro() -> DeviceParams {
        DeviceParams::micro()
    }

    fn awg(frequency: f64) -> AwgConfig {
        AwgConfig {
            frequency,
            ..Default::default()
        }
    }

    // --- waveform names ----------------------------------------------------

    #[test]
    fn parses_shape_names_and_abbreviations() {
        assert_eq!(Waveform::parse("sine"), Some(Waveform::Sine));
        assert_eq!(Waveform::parse("SIN"), Some(Waveform::Sine));
        assert_eq!(Waveform::parse("TRIANGLE"), Some(Waveform::Triangle));
        assert_eq!(Waveform::parse("exp"), Some(Waveform::Exponential));
        assert_eq!(Waveform::parse("sqr"), Some(Waveform::Square));
        assert_eq!(Waveform::parse("sawtooth"), None);
    }

    #[test]
    fn shape_discriminants_match_the_spec() {
        assert_eq!(Waveform::Sine as u8, 0);
        assert_eq!(Waveform::Square as u8, 3);
    }

    // --- AWG solving -------------------------------------------------------

    /// The frequencies verified against real hardware all solve exactly.
    #[test]
    fn common_audio_frequencies_solve_exactly() {
        for frequency in [100.0, 440.0, 1_000.0, 2_000.0, 20_000.0] {
            let plan = AwgPlan::solve(&awg(frequency), &micro())
                .unwrap_or_else(|e| panic!("{frequency} Hz: {e}"));
            assert_eq!(
                plan.actual_frequency, frequency,
                "{frequency} Hz was not exact"
            );
        }
    }

    /// A solution must be self-consistent: the quantisation formula has to
    /// reproduce the frequency the plan claims.
    #[test]
    fn a_solution_satisfies_the_quantisation_formula() {
        let params = micro();
        let plan = AwgPlan::solve(&awg(1_000.0), &params).unwrap();
        let recomputed = params.primary_clock_rate * plan.cycles as f64
            / plan.buffer_points as f64
            / plan.clock_ticks as f64;
        assert!((recomputed - plan.actual_frequency).abs() < 1e-9);
    }

    /// A solution must respect the hardware's buffer and clock limits.
    #[test]
    fn a_solution_respects_hardware_limits() {
        let params = micro();
        let plan = AwgPlan::solve(&awg(1_000.0), &params).unwrap();
        assert!(plan.cycles >= 1);
        assert!(plan.buffer_points >= 1);
        assert!(plan.buffer_points <= params.awg_sample_buffer_size as i64);
        assert!(plan.clock_ticks >= params.awg_minimum_clock);
        assert!(plan.clock_ticks as f64 <= reg::CLOCK.maximum_value());
    }

    /// The default 50 points/cycle caps out around 24 kHz — this is the
    /// limitation that made 25 kHz fail before `min_samples` was exposed.
    #[test]
    fn the_default_point_count_caps_the_frequency() {
        let params = micro();
        let ceiling = params.primary_clock_rate / (50.0 * params.awg_minimum_clock as f64);
        assert!((ceiling - 24_242.0).abs() < 1.0, "ceiling was {ceiling}");
        assert!(AwgPlan::solve(&awg(25_000.0), &params).is_err());
    }

    /// Lowering min_samples raises the ceiling, which is the documented fix.
    #[test]
    fn fewer_points_per_cycle_reach_higher_frequencies() {
        let params = micro();
        let plan = AwgPlan::solve(
            &AwgConfig {
                frequency: 25_000.0,
                min_samples: 20.0,
                ..Default::default()
            },
            &params,
        )
        .unwrap();
        assert_eq!(plan.actual_frequency, 25_000.0);

        let plan = AwgPlan::solve(
            &AwgConfig {
                frequency: 100_000.0,
                min_samples: 8.0,
                max_error: 0.01,
                ..Default::default()
            },
            &params,
        )
        .unwrap();
        assert_eq!(plan.actual_frequency, 100_000.0);
    }

    /// High frequencies may only be reachable approximately; the plan reports
    /// the error honestly and stays within the requested tolerance.
    #[test]
    fn inexact_solutions_stay_within_tolerance() {
        let config = AwgConfig {
            frequency: 400_000.0,
            min_samples: 3.0,
            max_error: 0.02,
            ..Default::default()
        };
        let plan = AwgPlan::solve(&config, &micro()).unwrap();
        let error = plan.relative_error(config.frequency);
        assert!(error < config.max_error, "error was {error}");
        assert!(error > 0.0, "expected an inexact hit");
    }

    /// Too tight a tolerance rejects rather than silently mis-tuning.
    #[test]
    fn an_unreachable_tolerance_is_an_error() {
        let config = AwgConfig {
            frequency: 400_000.0,
            min_samples: 3.0,
            max_error: 1e-12,
            ..Default::default()
        };
        assert!(AwgPlan::solve(&config, &micro()).is_err());
    }

    #[test]
    fn invalid_requests_are_rejected() {
        let params = micro();
        let bad = |f: fn(&mut AwgConfig)| {
            let mut config = awg(1_000.0);
            f(&mut config);
            AwgPlan::solve(&config, &params)
        };
        assert!(bad(|c| c.frequency = 0.0).is_err());
        assert!(bad(|c| c.frequency = -1.0).is_err());
        assert!(bad(|c| c.high = 99.0).is_err(), "above the DAC range");
        assert!(bad(|c| c.high = -1.0).is_err());
        // The default high is 3.3 V, so a low above that inverts the range.
        assert!(bad(|c| c.low = 3.31).is_err(), "low above high");
        assert!(bad(|c| c.low = -0.1).is_err(), "below ground");
        assert!(bad(|c| c.min_samples = 0.0).is_err());
        assert!(bad(|c| c.max_error = 0.0).is_err());
    }

    #[test]
    fn a_full_scale_range_is_accepted() {
        let config = AwgConfig {
            low: 0.0,
            high: 3.3,
            ..awg(1_000.0)
        };
        assert!(AwgPlan::solve(&config, &micro()).is_ok());
    }

    // --- clock solving -----------------------------------------------------

    #[test]
    fn the_clock_hits_exact_divisors_of_the_primary_clock() {
        let params = micro();
        // 40 MHz / 400 = 100 kHz, the frequency the self-test uses.
        let plan = ClockPlan::solve(100_000.0, &params).unwrap();
        assert_eq!(plan.ticks, 400.0);
        assert_eq!(plan.actual_frequency, 100_000.0);
    }

    #[test]
    fn the_clock_is_a_square_wave() {
        let plan = ClockPlan::solve(100_000.0, &micro()).unwrap();
        assert_eq!(plan.fall_tick, plan.ticks / 2.0);
    }

    #[test]
    fn the_clock_clamps_to_its_tick_limits() {
        let params = micro();
        // Absurdly fast: clamps to the minimum tick count.
        let plan = ClockPlan::solve(1e9, &params).unwrap();
        assert_eq!(plan.ticks, CLOCK_MIN_TICKS);
        // Absurdly slow: clamps to the widest period.
        let plan = ClockPlan::solve(0.01, &params).unwrap();
        assert_eq!(plan.ticks, reg::CLOCK.maximum_value());
        // The duty split stays legal at both extremes.
        assert!(plan.fall_tick >= 1.0 && plan.fall_tick < plan.ticks);
    }

    #[test]
    fn a_non_positive_clock_frequency_is_rejected() {
        assert!(ClockPlan::solve(0.0, &micro()).is_err());
        assert!(ClockPlan::solve(-5.0, &micro()).is_err());
    }

    #[test]
    fn clock_start_writes_route_the_output_pin() {
        let plan = ClockPlan::solve(100_000.0, &micro()).unwrap();
        let writes = plan.start_writes();
        let value_at = |target: &Register| {
            writes
                .iter()
                .find(|(r, _)| r.base() == target.base())
                .map(|(_, v)| *v)
                .expect("register written")
        };
        assert_eq!(value_at(&reg::MAP5), MAP5_CLOCK_OUTPUT);
        assert_eq!(value_at(&reg::CMD), generator_cmd::START_CLOCK);
        assert_eq!(value_at(&reg::CLOCK), 400.0);
    }
}
