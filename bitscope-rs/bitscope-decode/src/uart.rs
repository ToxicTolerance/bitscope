//! Asynchronous-serial (UART) decoder.
//!
//! Works on a boolean level series sampled at a known rate. Supports 5–9 data
//! bits, none/even/odd parity, 1/1.5/2 stop bits (only the first stop bit is
//! verified), LSB- or MSB-first bit order, and inverted (idle-low) lines.
//! Baud rate can be given or auto-detected from the shortest symbol.

use thiserror::Error;

#[derive(Debug, Error, Clone, PartialEq)]
pub enum UartError {
    #[error("could not auto-detect baud: no edges in signal")]
    NoEdges,
    #[error("sample rate too low for this baud (need >= ~4 samples/bit, got {spb:.2})")]
    SampleRateTooLow { spb: f64 },
    #[error("data_bits must be 5..=9, got {0}")]
    BadDataBits(u8),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Parity {
    None,
    Even,
    Odd,
}

impl Parity {
    fn bits(self) -> usize {
        match self {
            Parity::None => 0,
            _ => 1,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopBits {
    One,
    OnePointFive,
    Two,
}

#[derive(Debug, Clone)]
pub struct UartConfig {
    /// Baud rate, or `None` to auto-detect.
    pub baud: Option<f64>,
    pub data_bits: u8,
    pub parity: Parity,
    pub stop_bits: StopBits,
    /// Physical idle level. `true` = idle-high (standard non-inverted TTL UART).
    pub idle_high: bool,
    /// Bit order on the wire. UART is LSB-first; keep `false` unless unusual.
    pub msb_first: bool,
}

impl Default for UartConfig {
    /// 8N1, idle-high, LSB-first — the overwhelmingly common case.
    fn default() -> Self {
        Self {
            baud: None,
            data_bits: 8,
            parity: Parity::None,
            stop_bits: StopBits::One,
            idle_high: true,
            msb_first: false,
        }
    }
}

/// One decoded character.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    /// Decoded value (up to 9 bits).
    pub value: u16,
    /// Index of the detected start edge.
    pub start_sample: usize,
    /// Index at the center of the stop bit.
    pub end_sample: usize,
    /// Stop bit was not at idle level.
    pub framing_error: bool,
    /// Parity bit did not match (always false when parity is None).
    pub parity_error: bool,
}

impl Frame {
    /// The value as a byte, if it fits in 8 bits.
    pub fn as_u8(&self) -> Option<u8> {
        u8::try_from(self.value).ok()
    }
}

/// Result of a decode run.
#[derive(Debug, Clone)]
pub struct Decoded {
    /// The baud rate used (resolved, if auto-detected).
    pub baud: f64,
    pub frames: Vec<Frame>,
}

impl Decoded {
    /// Collect the decoded values as a lossy UTF-8/ASCII string — handy for a
    /// boot log. Frames with errors are still included (best effort).
    pub fn to_text(&self) -> String {
        self.frames
            .iter()
            .filter_map(|f| f.as_u8())
            .map(|b| b as char)
            .collect()
    }
}

#[inline]
fn sample_at(lg: &[bool], pos: f64) -> Option<bool> {
    if pos < 0.0 {
        return None;
    }
    let idx = pos.round() as usize;
    lg.get(idx).copied()
}

/// Estimate baud from the shortest run of identical samples (≈ one bit).
fn estimate_baud(lg: &[bool], sample_rate_hz: f64) -> Result<f64, UartError> {
    let mut min_run = usize::MAX;
    let mut run = 1usize;
    let mut saw_edge = false;
    for i in 1..lg.len() {
        if lg[i] == lg[i - 1] {
            run += 1;
        } else {
            saw_edge = true;
            min_run = min_run.min(run);
            run = 1;
        }
    }
    if !saw_edge || min_run == usize::MAX || min_run == 0 {
        return Err(UartError::NoEdges);
    }
    Ok(sample_rate_hz / min_run as f64)
}

/// Decode UART from a level series.
pub fn decode(levels: &[bool], sample_rate_hz: f64, cfg: &UartConfig) -> Result<Decoded, UartError> {
    if !(5..=9).contains(&cfg.data_bits) {
        return Err(UartError::BadDataBits(cfg.data_bits));
    }

    let baud = match cfg.baud {
        Some(b) => b,
        None => estimate_baud(levels, sample_rate_hz)?,
    };
    let spb = sample_rate_hz / baud;
    if spb < 4.0 {
        return Err(UartError::SampleRateTooLow { spb });
    }

    // Work in the logical domain: idle = true, start bit = false, mark = true.
    let inverted = !cfg.idle_high;
    let lg: Vec<bool> = levels.iter().map(|&l| l ^ inverted).collect();
    let len = lg.len();

    let data_bits = cfg.data_bits as f64;
    let parity_bits = cfg.parity.bits() as f64;
    // Position (in bits from the start edge) of the stop-bit sampling point.
    let stop_bit_pos = 1.0 + data_bits + parity_bits; // start=bit 0

    let mut frames = Vec::new();
    let mut i = 1usize;

    while i < len {
        // Look for a falling edge in the logical domain (idle -> start).
        if !(lg[i - 1] && !lg[i]) {
            i += 1;
            continue;
        }
        let edge = i as f64;

        // Confirm the start bit is low at its center (reject glitches).
        if sample_at(&lg, edge + 0.5 * spb) != Some(false) {
            i += 1;
            continue;
        }

        // Sample data bits at their centers.
        let mut value: u16 = 0;
        let mut ones = 0u32;
        let mut truncated = false;
        for k in 0..cfg.data_bits {
            let center = edge + (1.5 + k as f64) * spb;
            match sample_at(&lg, center) {
                Some(level) => {
                    let b = level as u16; // logical mark(1)=true
                    if level {
                        ones += 1;
                    }
                    if cfg.msb_first {
                        value = (value << 1) | b;
                    } else {
                        value |= b << k;
                    }
                }
                None => {
                    truncated = true;
                    break;
                }
            }
        }
        if truncated {
            break; // ran off the end of the buffer mid-frame
        }

        // Parity.
        let mut parity_error = false;
        if cfg.parity != Parity::None {
            let center = edge + (1.5 + data_bits) * spb;
            match sample_at(&lg, center) {
                Some(pbit) => {
                    let got = pbit; // true = 1
                    let expected = match cfg.parity {
                        Parity::Even => (ones % 2) == 1, // make count even
                        Parity::Odd => (ones % 2) == 0,  // make count odd
                        Parity::None => unreachable!(),
                    };
                    parity_error = got != expected;
                }
                None => break,
            }
        }

        // Stop bit must be at idle (logical high).
        let stop_center = edge + (0.5 + stop_bit_pos) * spb;
        let framing_error = match sample_at(&lg, stop_center) {
            Some(level) => !level,
            None => break,
        };

        let end_sample = stop_center.round() as usize;
        frames.push(Frame {
            value,
            start_sample: i,
            end_sample,
            framing_error,
            parity_error,
        });

        // Advance past this frame's stop bit so we don't re-trigger inside it.
        let next = end_sample + 1;
        i = next.max(i + 1);
    }

    Ok(Decoded { baud, frames })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Synthesize a non-inverted (idle-high) UART waveform, LSB-first, 1 stop.
    fn synth(bytes: &[u8], baud: f64, sr: f64, data_bits: u8, parity: Parity) -> Vec<bool> {
        let spb = (sr / baud).round() as usize;
        let mut out = Vec::new();
        let push = |out: &mut Vec<bool>, level: bool| {
            for _ in 0..spb {
                out.push(level);
            }
        };
        // leading idle
        for _ in 0..spb * 3 {
            out.push(true);
        }
        for &byte in bytes {
            push(&mut out, false); // start
            let mut ones = 0u32;
            for k in 0..data_bits {
                let bit = (byte >> k) & 1 == 1;
                if bit {
                    ones += 1;
                }
                push(&mut out, bit);
            }
            match parity {
                Parity::None => {}
                Parity::Even => push(&mut out, (ones % 2) == 1),
                Parity::Odd => push(&mut out, (ones % 2) == 0),
            }
            push(&mut out, true); // stop
        }
        for _ in 0..spb * 3 {
            out.push(true);
        }
        out
    }

    #[test]
    fn decode_8n1_known_bytes() {
        let bytes = b"Echo\x55\x00\xFF";
        let sr = 16.0 * 115_200.0; // exactly 16 samples/bit
        let wave = synth(bytes, 115_200.0, sr, 8, Parity::None);
        let cfg = UartConfig {
            baud: Some(115_200.0),
            ..Default::default()
        };
        let d = decode(&wave, sr, &cfg).unwrap();
        let got: Vec<u8> = d.frames.iter().map(|f| f.as_u8().unwrap()).collect();
        assert_eq!(got, bytes);
        assert!(d.frames.iter().all(|f| !f.framing_error && !f.parity_error));
    }

    #[test]
    fn auto_baud_detects_rate() {
        let bytes = b"\x55\x55\x55"; // alternating → single-bit runs
        let sr = 16.0 * 115_200.0;
        let wave = synth(bytes, 115_200.0, sr, 8, Parity::None);
        let cfg = UartConfig::default(); // baud = None
        let d = decode(&wave, sr, &cfg).unwrap();
        // 16 samples/bit exactly → should recover 115200 precisely.
        assert!((d.baud - 115_200.0).abs() < 1.0, "got baud {}", d.baud);
        let got: Vec<u8> = d.frames.iter().map(|f| f.as_u8().unwrap()).collect();
        assert_eq!(got, bytes);
    }

    #[test]
    fn even_parity_roundtrip_and_error() {
        let bytes = b"AB";
        let sr = 20.0 * 9600.0;
        let wave = synth(bytes, 9600.0, sr, 8, Parity::Even);
        let cfg = UartConfig {
            baud: Some(9600.0),
            parity: Parity::Even,
            ..Default::default()
        };
        let d = decode(&wave, sr, &cfg).unwrap();
        let got: Vec<u8> = d.frames.iter().map(|f| f.as_u8().unwrap()).collect();
        assert_eq!(got, bytes);
        assert!(d.frames.iter().all(|f| !f.parity_error));

        // Decode the same wave claiming ODD parity → every frame should flag.
        let cfg_odd = UartConfig {
            parity: Parity::Odd,
            ..cfg
        };
        let d2 = decode(&wave, sr, &cfg_odd).unwrap();
        assert!(d2.frames.iter().all(|f| f.parity_error));
    }

    #[test]
    fn framing_error_on_bad_stop() {
        // Build a good byte, then stomp its stop bit low.
        let sr = 16.0 * 115_200.0;
        let spb = 16usize;
        let mut wave = synth(b"\x41", 115_200.0, sr, 8, Parity::None);
        // layout: 3*spb idle | start | 8 data | stop | 3*spb idle
        let stop_start = 3 * spb + (1 + 8) * spb;
        for s in 0..spb {
            wave[stop_start + s] = false; // force stop low
        }
        let cfg = UartConfig {
            baud: Some(115_200.0),
            ..Default::default()
        };
        let d = decode(&wave, sr, &cfg).unwrap();
        assert_eq!(d.frames.len(), 1);
        assert!(d.frames[0].framing_error);
    }

    #[test]
    fn inverted_line() {
        let bytes = b"Zx";
        let sr = 16.0 * 57_600.0;
        let mut wave = synth(bytes, 57_600.0, sr, 8, Parity::None);
        for l in &mut wave {
            *l = !*l; // invert the physical line
        }
        let cfg = UartConfig {
            baud: Some(57_600.0),
            idle_high: false, // tell the decoder it's inverted
            ..Default::default()
        };
        let d = decode(&wave, sr, &cfg).unwrap();
        let got: Vec<u8> = d.frames.iter().map(|f| f.as_u8().unwrap()).collect();
        assert_eq!(got, bytes);
    }
}
