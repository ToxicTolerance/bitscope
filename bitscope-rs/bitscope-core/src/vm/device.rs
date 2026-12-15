//! Device identity and the per-model constants everything else is derived from.
//!
//! One job: given a revision banner, say which model this is and what its
//! hardware limits are. Separating this out means the capture and generator
//! planners take a [`DeviceParams`] rather than reaching into a connected
//! scope, which is what makes them pure and testable.

/// Which BitScope we are talking to.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Model {
    /// BS05 "Micro" — revision banner `BS000501`. The validated target.
    Micro,
    /// A BitScope that answered identify with a banner we do not know. The
    /// banner is kept so callers can report it; this crate's register map and
    /// timing constants are **not** validated against such a device.
    Unknown(String),
}

impl Model {
    /// The revision banner the Micro reports.
    pub const MICRO_REVISION: &'static str = "BS000501";

    /// Classify a revision banner.
    pub fn from_revision(revision: &str) -> Self {
        if revision == Self::MICRO_REVISION {
            Model::Micro
        } else {
            Model::Unknown(revision.to_owned())
        }
    }

    /// Whether this crate's constants are known-correct for this model.
    pub fn is_validated(&self) -> bool {
        matches!(self, Model::Micro)
    }
}

/// Hardware constants for a connected device.
///
/// Values are from scopething's `reset()` for revision `BS000501`. An unknown
/// model falls back to these knowingly — see [`BitScope::connect`].
///
/// [`BitScope::connect`]: super::scope::BitScope::connect
#[derive(Debug, Clone, Copy)]
pub struct DeviceParams {
    /// VM primary clock, Hz. All sample and generator timing divides this:
    /// `sample_rate = primary_clock_rate / (ticks * clock_scale)`.
    pub primary_clock_rate: f64,
    /// Capture buffer depth, bytes.
    pub capture_buffer_size: usize,
    /// AWG wavetable depth, points.
    pub awg_wavetable_size: usize,
    /// AWG output sample buffer depth, points.
    pub awg_sample_buffer_size: usize,
    /// Shortest usable AWG sample clock, in primary-clock ticks.
    pub awg_minimum_clock: i64,
    /// Full-scale AWG output voltage.
    pub awg_maximum_voltage: f64,
}

impl DeviceParams {
    /// Constants for the BitScope Micro (BS05).
    pub const fn micro() -> Self {
        Self {
            primary_clock_rate: 40_000_000.0,
            capture_buffer_size: 12 << 10, // 12 KiB
            awg_wavetable_size: 1024,
            awg_sample_buffer_size: 1024,
            awg_minimum_clock: 33,
            awg_maximum_voltage: 3.3,
        }
    }

    /// One primary-clock period, seconds.
    pub fn primary_clock_period(&self) -> f64 {
        1.0 / self.primary_clock_rate
    }

    /// One auto-trace timeout tick, seconds. The VM counts the auto timeout in
    /// units of `2^8` primary-clock periods.
    pub fn timeout_clock_period(&self) -> f64 {
        (1u64 << 8) as f64 * self.primary_clock_period()
    }

    /// Auto-trace timeout in timeout-clock ticks for a capture that takes
    /// `fill_seconds` to fill its buffer, or `None` if that exceeds the
    /// timeout register.
    ///
    /// Setting this generously is what lets an untriggered capture finish: the
    /// trace ends on the auto timeout rather than waiting for a trigger that
    /// will never come. Both capture paths share this so the timeout policy is
    /// defined in exactly one place.
    pub fn auto_timeout_ticks(&self, fill_seconds: f64) -> Option<f64> {
        /// Multiple of the fill time allowed before giving up.
        const FILL_FACTOR: f64 = 4.0;
        /// Absolute slack added on top, seconds.
        const SLACK_SECONDS: f64 = 0.05;

        let budget = fill_seconds * FILL_FACTOR + SLACK_SECONDS;
        let ticks = (budget / self.timeout_clock_period()).ceil();
        if ticks <= super::map::TIMEOUT.maximum_value() {
            Some(ticks)
        } else {
            None
        }
    }

    /// Seconds needed to capture `samples` at `ticks * clock_scale` primary
    /// clock periods per sample.
    pub fn fill_seconds(&self, samples: usize, ticks: u32, clock_scale: u32) -> f64 {
        samples as f64 * ticks as f64 * clock_scale as f64 * self.primary_clock_period()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recognises_the_micro() {
        assert_eq!(Model::from_revision("BS000501"), Model::Micro);
        assert!(Model::from_revision("BS000501").is_validated());
    }

    #[test]
    fn keeps_an_unknown_banner_for_reporting() {
        let model = Model::from_revision("BS001234");
        assert_eq!(model, Model::Unknown("BS001234".to_string()));
        assert!(!model.is_validated());
    }

    #[test]
    fn micro_clock_derivations() {
        let params = DeviceParams::micro();
        assert_eq!(params.primary_clock_rate, 40_000_000.0);
        assert_eq!(params.capture_buffer_size, 12288);
        // 1/40 MHz = 25 ns.
        assert!((params.primary_clock_period() - 25e-9).abs() < 1e-18);
        // 256 * 25 ns = 6.4 us.
        assert!((params.timeout_clock_period() - 6.4e-6).abs() < 1e-15);
    }
}
