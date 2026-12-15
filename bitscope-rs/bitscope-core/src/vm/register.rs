//! The VM register type and its value encoding.
//!
//! One job: turn a human-meaningful number into the exact little-endian byte
//! run the VM expects at a register address, and back-report the register's
//! range. The *addresses* live in [`super::map`]; the *wire framing* that
//! carries these bytes lives in [`super::codec`].
//!
//! Ported from scopething's `Register.encode` / `maximum_value`.

/// Whether a register's value is unsigned or two's-complement signed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sign {
    /// Unsigned.
    U,
    /// Signed two's complement.
    S,
}

/// A VM register: a base address plus the width and format used to encode a
/// value into the byte run written there.
///
/// `int_bits`/`frac_bits` reproduce scopething's dtype notation:
/// - `U8`     → `U`, 8 integer bits, 0 fractional  → one byte
/// - `U16`    → `U`, 16, 0                         → two bytes, little-endian
/// - `U0.16`  → `U`, 0, 16   → fixed point, stores `round(value * 2^16)`
/// - `S0.16`  → `S`, 0, 16   → signed fixed point
/// - `U16.16` → `U`, 16, 16  → 32-bit fixed point
#[derive(Debug, Clone, Copy)]
pub struct Register {
    base: u8,
    sign: Sign,
    int_bits: u32,
    frac_bits: u32,
}

impl Register {
    /// Define a register. `const` so the address map is compile-time data.
    pub const fn new(base: u8, sign: Sign, int_bits: u32, frac_bits: u32) -> Self {
        Self {
            base,
            sign,
            int_bits,
            frac_bits,
        }
    }

    /// The register's base address in the VM address space.
    pub fn base(&self) -> u8 {
        self.base
    }

    /// Total encoded width in bytes.
    pub fn width_bytes(&self) -> usize {
        ((self.int_bits + self.frac_bits) / 8) as usize
    }

    /// Largest representable value — `U16` → 65535, `U0.16` → just under 1.0.
    ///
    /// Callers use this to validate a request *before* talking to the device,
    /// so an out-of-range setting becomes a clear error instead of a silently
    /// clamped one.
    pub fn maximum_value(&self) -> f64 {
        let (mut whole, frac) = (self.int_bits, self.frac_bits);
        if self.sign == Sign::S {
            // One bit goes to the sign.
            whole = whole.saturating_sub(1);
        }
        let max = (1u64 << (whole + frac)) - 1;
        if frac > 0 {
            max as f64 / (1u64 << frac) as f64
        } else {
            max as f64
        }
    }

    /// Encode `value` into its little-endian byte run, saturating at the
    /// register's limits rather than wrapping.
    ///
    /// Clamping (not wrapping) is deliberate and matches scopething: a slightly
    /// over-range amplitude should peg at full scale, never flip to zero.
    pub fn encode(&self, value: f64) -> Vec<u8> {
        let width_bits = self.int_bits + self.frac_bits;
        // Fixed-point scaling; integer registers have frac_bits == 0, so this
        // is a plain round().
        let scaled = (value * (1u64 << self.frac_bits) as f64).round() as i64;
        let bytes = match self.sign {
            Sign::U => {
                let max = ((1u128 << width_bits) - 1) as i64;
                let clamped = scaled.clamp(0, max) as u64;
                (clamped as u32).to_le_bytes()
            }
            Sign::S => {
                let max = 1i64 << (width_bits - 1);
                let clamped = scaled.clamp(-max, max - 1);
                (clamped as i32).to_le_bytes()
            }
        };
        bytes[..self.width_bytes()].to_vec()
    }
}

#[cfg(test)]
mod tests {
    use super::super::map as reg;

    #[test]
    fn encodes_u8_as_one_byte() {
        assert_eq!(reg::TRACE_MODE.encode(14.0), vec![0x0e]);
    }

    #[test]
    fn encodes_u16_little_endian() {
        assert_eq!(reg::CLOCK_TICKS.encode(10.0), vec![0x0a, 0x00]);
        assert_eq!(reg::CLOCK_TICKS.encode(0x1234 as f64), vec![0x34, 0x12]);
    }

    #[test]
    fn encodes_u24_little_endian() {
        assert_eq!(
            reg::SAMPLE_ADDRESS.encode(0x010203 as f64),
            vec![0x03, 0x02, 0x01]
        );
    }

    /// `U0.16`: 0.5 → round(0.5 * 65536) = 0x8000 → bytes 00 80.
    #[test]
    fn encodes_unsigned_fixed_point() {
        assert_eq!(reg::TRIGGER_LEVEL.encode(0.5), vec![0x00, 0x80]);
        assert_eq!(reg::LEVEL.encode(0.0), vec![0x00, 0x00]);
    }

    /// `U16.16`: a 32-bit fixed-point register, integer part in the high half.
    #[test]
    fn encodes_wide_fixed_point() {
        assert_eq!(reg::RATIO.encode(0.5), vec![0x00, 0x80, 0x00, 0x00]);
        assert_eq!(reg::RATIO.encode(2.0), vec![0x00, 0x00, 0x02, 0x00]);
    }

    /// `S0.16`: -0.25 → -16384 → 0xC000 → bytes 00 c0.
    #[test]
    fn encodes_signed_fixed_point() {
        assert_eq!(reg::OFFSET.encode(-0.25), vec![0x00, 0xc0]);
    }

    #[test]
    fn saturates_rather_than_wrapping() {
        // Unsigned over-range pegs at the max byte, not back to 0.
        assert_eq!(reg::TRACE_MODE.encode(999.0), vec![0xff]);
        // Unsigned under-range pegs at 0, not at the max.
        assert_eq!(reg::TRACE_MODE.encode(-5.0), vec![0x00]);
        // Signed pegs at negative full scale.
        assert_eq!(reg::OFFSET.encode(-2.0), vec![0x00, 0x80]);
        // Fixed-point full scale is just under 1.0.
        assert_eq!(reg::LEVEL.encode(1.0), vec![0xff, 0xff]);
    }

    #[test]
    fn reports_its_range() {
        assert_eq!(reg::TIMEOUT.maximum_value(), 65535.0);
        assert_eq!(reg::TRACE_MODE.maximum_value(), 255.0);
        let near_one = reg::TRIGGER_LEVEL.maximum_value();
        assert!((near_one - 65535.0 / 65536.0).abs() < 1e-9);
    }

    #[test]
    fn reports_its_width() {
        assert_eq!(reg::TRACE_MODE.width_bytes(), 1);
        assert_eq!(reg::CLOCK_TICKS.width_bytes(), 2);
        assert_eq!(reg::SAMPLE_ADDRESS.width_bytes(), 3);
        assert_eq!(reg::TRACE_DELAY.width_bytes(), 4);
        assert_eq!(reg::RATIO.width_bytes(), 4);
    }
}
