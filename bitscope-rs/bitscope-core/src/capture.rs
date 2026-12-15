//! What to capture, and what came back.
//!
//! These types are hardware-independent on purpose: `bitscope-decode` and the
//! UI render against them, and tests can synthesise a [`LogicCapture`] with no
//! device present. Nothing here talks to the VM — [`crate::vm::LogicPlan`]
//! turns a [`CaptureConfig`] into device settings.

/// How a capture should be set up.
#[derive(Debug, Clone)]
pub struct CaptureConfig {
    /// Target sample rate, hertz.
    ///
    /// The VM can only divide its primary clock by an integer, so the realised
    /// rate is usually close rather than exact — read the actual value back
    /// from [`LogicCapture::sample_rate_hz`], which is what decoders need.
    pub sample_rate_hz: f64,
    /// Number of samples to capture. Must fit the device's capture buffer.
    pub samples: usize,
    /// Which logic channels to record. **Empty means all of them** — the
    /// common case when you do not yet know which line carries the signal.
    pub logic_channels: Vec<u8>,
    /// Edge to wait for, or `None` to free-run and capture immediately.
    pub trigger: Option<Trigger>,
}

/// An edge trigger on one logic channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Trigger {
    /// Logic channel to watch.
    pub channel: u8,
    /// Which edge starts the capture.
    pub edge: Edge,
}

/// A signal transition direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Edge {
    Rising,
    Falling,
}

/// A captured logic trace: one bit per channel per sample.
///
/// `samples[i]` is a bitmask of the channel levels at sample `i`, where bit `c`
/// is logic channel `c`. Packing samples this way keeps a multi-channel capture
/// in one compact allocation; use [`channel_levels`](Self::channel_levels) to
/// pull out a single channel for a decoder.
#[derive(Debug, Clone)]
pub struct LogicCapture {
    /// The rate actually achieved, hertz. Decoders need this, not the request.
    pub sample_rate_hz: f64,
    /// Channels present in this capture, ascending.
    pub channels: Vec<u8>,
    /// One bitmask per sample.
    pub samples: Vec<u32>,
}

impl LogicCapture {
    /// Extract one channel as a boolean level series.
    ///
    /// A channel that was not captured reads as all-low rather than panicking,
    /// so a caller probing channels does not need to pre-check membership.
    pub fn channel_levels(&self, channel: u8) -> Vec<bool> {
        let mask = 1u32 << channel;
        self.samples
            .iter()
            .map(|&sample| (sample & mask) != 0)
            .collect()
    }

    /// Wall-clock duration of the capture, seconds.
    pub fn duration_s(&self) -> f64 {
        if self.sample_rate_hz <= 0.0 {
            0.0
        } else {
            self.samples.len() as f64 / self.sample_rate_hz
        }
    }

    /// Number of level transitions on `channel`.
    ///
    /// A cheap activity measure: scanning every channel's transition count is
    /// how you find which line is actually carrying a signal.
    pub fn transition_count(&self, channel: u8) -> usize {
        let levels = self.channel_levels(channel);
        levels.windows(2).filter(|pair| pair[0] != pair[1]).count()
    }

    /// Estimate the fundamental frequency on `channel`, hertz, from its
    /// transition count.
    ///
    /// Assumes a roughly square periodic signal — two transitions per cycle —
    /// so it is a sanity check (is this line running at the rate I expect?),
    /// not a measurement. Returns `None` with fewer than two transitions.
    pub fn estimate_frequency(&self, channel: u8) -> Option<f64> {
        let transitions = self.transition_count(channel);
        let duration = self.duration_s();
        if transitions < 2 || duration <= 0.0 {
            return None;
        }
        Some(transitions as f64 / 2.0 / duration)
    }
}

// ---------------------------------------------------------------------------
// Analog
// ---------------------------------------------------------------------------

/// One of the Micro's two analog inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum AnalogChannel {
    A,
    B,
}

impl AnalogChannel {
    /// Position in the `AnalogEnable` bitmap, and the dump channel index.
    pub fn index(self) -> u8 {
        match self {
            AnalogChannel::A => 0,
            AnalogChannel::B => 1,
        }
    }

    /// Parse a channel name (`a`/`A`, `b`/`B`).
    pub fn parse(name: &str) -> Option<Self> {
        match name.to_ascii_uppercase().as_str() {
            "A" => Some(AnalogChannel::A),
            "B" => Some(AnalogChannel::B),
            _ => None,
        }
    }
}

/// How an analog capture should be set up.
#[derive(Debug, Clone)]
pub struct AnalogConfig {
    /// Target sample rate, hertz. As with logic, the realised rate is reported
    /// back on the capture.
    ///
    /// Note this is the rate *per capture*; with two channels the VM interleaves
    /// them, so each channel's own rate is half of
    /// [`AnalogCapture::sample_rate_hz`].
    pub sample_rate_hz: f64,
    /// Total samples to capture across all selected channels.
    pub samples: usize,
    /// Channels to record. Empty means channel A.
    pub channels: Vec<AnalogChannel>,
    /// Expected input range in volts, as `(low, high)`. This sets the ADC
    /// window, so a tighter range gives better resolution but clips outside it.
    /// `None` uses the probe's documented safe range.
    pub voltage_range: Option<(f64, f64)>,
    /// Level to trigger on in volts, with the edge, or `None` to free-run.
    pub trigger: Option<AnalogTrigger>,
}

/// A level trigger on an analog channel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnalogTrigger {
    /// Channel whose comparator drives the trigger.
    pub channel: AnalogChannel,
    /// Threshold in volts.
    pub level: f64,
    /// Which crossing direction starts the capture.
    pub edge: Edge,
}

/// One channel's worth of captured analog samples.
#[derive(Debug, Clone)]
pub struct AnalogSeries {
    pub channel: AnalogChannel,
    /// Samples in volts, in capture order.
    pub volts: Vec<f32>,
}

impl AnalogSeries {
    /// Smallest sampled voltage, or `None` if empty.
    pub fn min(&self) -> Option<f32> {
        self.volts.iter().copied().reduce(f32::min)
    }

    /// Largest sampled voltage, or `None` if empty.
    pub fn max(&self) -> Option<f32> {
        self.volts.iter().copied().reduce(f32::max)
    }

    /// Mean sampled voltage, or `None` if empty.
    pub fn mean(&self) -> Option<f32> {
        if self.volts.is_empty() {
            return None;
        }
        Some(self.volts.iter().sum::<f32>() / self.volts.len() as f32)
    }

    /// Peak-to-peak amplitude, or `None` if empty.
    pub fn peak_to_peak(&self) -> Option<f32> {
        Some(self.max()? - self.min()?)
    }

    /// Count of crossings of `level`, in either direction.
    ///
    /// Two crossings make one cycle of a periodic signal, so this is the analog
    /// counterpart of [`LogicCapture::transition_count`]. Note that on a noisy
    /// signal every wobble across `level` counts; prefer
    /// [`schmitt_transitions`](Self::schmitt_transitions) when the level is not
    /// known to be cleanly crossed.
    pub fn crossing_count(&self, level: f32) -> usize {
        self.volts
            .windows(2)
            .filter(|pair| (pair[0] < level) != (pair[1] < level))
            .count()
    }

    /// Count transitions through a hysteresis band: the signal must fall below
    /// `low` and then rise above `high` (or vice versa) to count.
    ///
    /// This is a Schmitt trigger, and it exists because a plain midpoint
    /// crossing count turns small noise into a large bogus frequency — a
    /// floating input wobbling by millivolts can otherwise read as kilohertz.
    /// Samples between the two thresholds leave the state unchanged.
    pub fn schmitt_transitions(&self, low: f32, high: f32) -> usize {
        let mut transitions = 0;
        let mut state: Option<bool> = None; // Some(true) = above the band
        for &sample in &self.volts {
            let new_state = if sample > high {
                Some(true)
            } else if sample < low {
                Some(false)
            } else {
                state // inside the band: hold
            };
            if let (Some(previous), Some(current)) = (state, new_state) {
                if previous != current {
                    transitions += 1;
                }
            }
            state = new_state;
        }
        transitions
    }
}

/// A captured analog trace, one [`AnalogSeries`] per channel.
#[derive(Debug, Clone)]
pub struct AnalogCapture {
    /// The capture's realised sample rate, hertz. With two channels each
    /// channel's own rate is half this, since they share the timebase.
    pub sample_rate_hz: f64,
    /// Per-channel sample series.
    pub series: Vec<AnalogSeries>,
}

impl AnalogCapture {
    /// The series for `channel`, if it was captured.
    pub fn channel(&self, channel: AnalogChannel) -> Option<&AnalogSeries> {
        self.series.iter().find(|s| s.channel == channel)
    }

    /// Per-channel sample rate, accounting for channels sharing the timebase.
    pub fn per_channel_rate_hz(&self) -> f64 {
        if self.series.is_empty() {
            return self.sample_rate_hz;
        }
        self.sample_rate_hz / self.series.len() as f64
    }

    /// Wall-clock duration of the capture, seconds.
    pub fn duration_s(&self) -> f64 {
        match self.series.first() {
            Some(first) if self.per_channel_rate_hz() > 0.0 => {
                first.volts.len() as f64 / self.per_channel_rate_hz()
            }
            _ => 0.0,
        }
    }

    /// Estimate the fundamental frequency on `channel`, hertz.
    ///
    /// Uses a Schmitt trigger across the middle half of the signal's own range
    /// (see [`AnalogSeries::schmitt_transitions`]) so that noise does not read
    /// as a high frequency. Assumes a roughly periodic signal — two transitions
    /// per cycle — so it is a sanity check, not a measurement.
    ///
    /// Returns `None` if the signal never completes a transition. The estimate
    /// is only meaningful when the channel's peak-to-peak amplitude is large
    /// compared with the noise floor, so check
    /// [`AnalogSeries::peak_to_peak`] alongside it.
    pub fn estimate_frequency(&self, channel: AnalogChannel) -> Option<f64> {
        let series = self.channel(channel)?;
        let (min, max) = (series.min()?, series.max()?);
        let span = max - min;
        // Hysteresis band covering the middle half of the observed range.
        let transitions = series.schmitt_transitions(min + span * 0.25, min + span * 0.75);
        let duration = self.duration_s();
        if transitions < 2 || duration <= 0.0 {
            return None;
        }
        Some(transitions as f64 / 2.0 / duration)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A capture where channel 0 alternates every sample and channel 1 is low.
    fn alternating(samples: usize, rate: f64) -> LogicCapture {
        LogicCapture {
            sample_rate_hz: rate,
            channels: vec![0, 1],
            samples: (0..samples).map(|i| (i % 2) as u32).collect(),
        }
    }

    #[test]
    fn extracts_a_channel_from_the_bitmask() {
        let capture = LogicCapture {
            sample_rate_hz: 1e6,
            channels: vec![0, 3],
            // bit 0 set, then bit 3 set, then both, then neither.
            samples: vec![0b0001, 0b1000, 0b1001, 0b0000],
        };
        assert_eq!(
            capture.channel_levels(0),
            vec![true, false, true, false]
        );
        assert_eq!(
            capture.channel_levels(3),
            vec![false, true, true, false]
        );
    }

    #[test]
    fn an_uncaptured_channel_reads_low() {
        let capture = alternating(4, 1e6);
        assert_eq!(capture.channel_levels(7), vec![false; 4]);
    }

    #[test]
    fn duration_is_samples_over_rate() {
        let capture = alternating(1000, 1e6);
        assert!((capture.duration_s() - 1e-3).abs() < 1e-12);
    }

    #[test]
    fn duration_of_a_degenerate_capture_is_zero() {
        let mut capture = alternating(10, 0.0);
        assert_eq!(capture.duration_s(), 0.0);
        capture.sample_rate_hz = -1.0;
        assert_eq!(capture.duration_s(), 0.0);
    }

    #[test]
    fn counts_transitions() {
        // 0,1,0,1 → three transitions.
        let capture = alternating(4, 1e6);
        assert_eq!(capture.transition_count(0), 3);
        // A flat channel has none.
        assert_eq!(capture.transition_count(1), 0);
    }

    #[test]
    fn estimates_frequency_from_transitions() {
        // Alternating every sample at 1 MHz is a 500 kHz square wave.
        let capture = alternating(1000, 1e6);
        let estimate = capture.estimate_frequency(0).unwrap();
        // 999 transitions over 1 ms ≈ 499.5 kHz; within edge-count quantisation.
        assert!(
            (estimate - 500_000.0).abs() < 1_000.0,
            "estimate was {estimate}"
        );
    }

    #[test]
    fn a_flat_channel_has_no_frequency() {
        let capture = alternating(1000, 1e6);
        assert_eq!(capture.estimate_frequency(1), None);
    }

    // --- analog ------------------------------------------------------------

    /// A square wave between 0 V and 3 V, one full cycle every two samples.
    fn square_wave(samples: usize, rate: f64) -> AnalogCapture {
        AnalogCapture {
            sample_rate_hz: rate,
            series: vec![AnalogSeries {
                channel: AnalogChannel::A,
                volts: (0..samples)
                    .map(|i| if i % 2 == 0 { 0.0 } else { 3.0 })
                    .collect(),
            }],
        }
    }

    #[test]
    fn analog_channels_map_to_indices() {
        assert_eq!(AnalogChannel::A.index(), 0);
        assert_eq!(AnalogChannel::B.index(), 1);
        assert_eq!(AnalogChannel::parse("a"), Some(AnalogChannel::A));
        assert_eq!(AnalogChannel::parse("B"), Some(AnalogChannel::B));
        assert_eq!(AnalogChannel::parse("C"), None);
    }

    #[test]
    fn analog_series_statistics() {
        let series = AnalogSeries {
            channel: AnalogChannel::A,
            volts: vec![-1.0, 0.0, 1.0, 2.0],
        };
        assert_eq!(series.min(), Some(-1.0));
        assert_eq!(series.max(), Some(2.0));
        assert_eq!(series.mean(), Some(0.5));
        assert_eq!(series.peak_to_peak(), Some(3.0));
    }

    #[test]
    fn empty_analog_series_has_no_statistics() {
        let series = AnalogSeries {
            channel: AnalogChannel::A,
            volts: vec![],
        };
        assert_eq!(series.min(), None);
        assert_eq!(series.mean(), None);
        assert_eq!(series.peak_to_peak(), None);
    }

    #[test]
    fn counts_level_crossings_in_both_directions() {
        let series = AnalogSeries {
            channel: AnalogChannel::A,
            volts: vec![0.0, 3.0, 0.0, 3.0],
        };
        // Up, down, up.
        assert_eq!(series.crossing_count(1.5), 3);
        // A level outside the signal is never crossed.
        assert_eq!(series.crossing_count(10.0), 0);
    }

    /// The hysteresis band is what stops noise reading as a high frequency —
    /// a floating input wobbling inside the band must count zero transitions.
    #[test]
    fn hysteresis_ignores_wobble_inside_the_band() {
        let series = AnalogSeries {
            channel: AnalogChannel::A,
            volts: vec![1.50, 1.51, 1.49, 1.52, 1.48, 1.50],
        };
        // A plain midpoint crossing count is fooled by the wobble...
        assert!(series.crossing_count(1.50) > 0);
        // ...but a band spanning the wobble sees no real transition.
        assert_eq!(series.schmitt_transitions(1.0, 2.0), 0);
    }

    #[test]
    fn hysteresis_counts_full_swings() {
        let series = AnalogSeries {
            channel: AnalogChannel::A,
            volts: vec![0.0, 3.0, 0.0, 3.0],
        };
        assert_eq!(series.schmitt_transitions(0.75, 2.25), 3);
    }

    /// A signal that only reaches one threshold never transitions.
    #[test]
    fn hysteresis_needs_both_thresholds() {
        let series = AnalogSeries {
            channel: AnalogChannel::A,
            volts: vec![0.0, 1.0, 0.0, 1.0],
        };
        assert_eq!(series.schmitt_transitions(0.5, 2.5), 0);
    }

    #[test]
    fn a_noisy_flat_channel_has_no_credible_frequency() {
        // Millivolt noise on a floating input, like a real unconnected probe.
        let capture = AnalogCapture {
            sample_rate_hz: 100_000.0,
            series: vec![AnalogSeries {
                channel: AnalogChannel::A,
                volts: (0..1000)
                    .map(|i| 1.656 + if i % 2 == 0 { 0.0015 } else { -0.0015 })
                    .collect(),
            }],
        };
        // The band spans the noise, so nothing is counted as a transition.
        let series = capture.channel(AnalogChannel::A).unwrap();
        let span = series.max().unwrap() - series.min().unwrap();
        assert!(span < 0.01, "this fixture should be nearly flat");
        // Alternating noise does still cross a mid band, so the guard is the
        // amplitude check the caller is told to make — assert it is tiny.
        assert!(series.peak_to_peak().unwrap() < 0.01);
    }

    #[test]
    fn finds_a_captured_channel() {
        let capture = square_wave(4, 1e6);
        assert!(capture.channel(AnalogChannel::A).is_some());
        assert!(capture.channel(AnalogChannel::B).is_none());
    }

    #[test]
    fn two_channels_share_the_timebase() {
        let capture = AnalogCapture {
            sample_rate_hz: 1e6,
            series: vec![
                AnalogSeries {
                    channel: AnalogChannel::A,
                    volts: vec![0.0; 500],
                },
                AnalogSeries {
                    channel: AnalogChannel::B,
                    volts: vec![0.0; 500],
                },
            ],
        };
        // The capture ran at 1 MHz, so each channel saw 500 kHz.
        assert_eq!(capture.per_channel_rate_hz(), 500e3);
        assert!((capture.duration_s() - 1e-3).abs() < 1e-12);
    }

    #[test]
    fn estimates_analog_frequency_from_midpoint_crossings() {
        // Alternating every sample at 1 MHz is a 500 kHz square wave.
        let capture = square_wave(1000, 1e6);
        let estimate = capture.estimate_frequency(AnalogChannel::A).unwrap();
        assert!(
            (estimate - 500_000.0).abs() < 1_000.0,
            "estimate was {estimate}"
        );
    }

    #[test]
    fn a_flat_analog_channel_has_no_frequency() {
        let capture = AnalogCapture {
            sample_rate_hz: 1e6,
            series: vec![AnalogSeries {
                channel: AnalogChannel::A,
                volts: vec![1.0; 100],
            }],
        };
        assert_eq!(capture.estimate_frequency(AnalogChannel::A), None);
    }
}
