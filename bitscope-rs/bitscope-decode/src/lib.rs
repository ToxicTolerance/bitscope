//! Protocol decoders that run on captured logic samples.
//!
//! Decoders are hardware-independent: they take a boolean level series (or a
//! [`bitscope_core::capture::LogicCapture`] channel) plus the sample rate and
//! return decoded frames. This makes them fully unit-testable with synthetic
//! waveforms — no BitScope required — which is why UART is complete and tested
//! while the VM layer is still being ported.

pub mod uart;

pub use uart::{Decoded, Frame, Parity, StopBits, UartConfig, UartError};

use bitscope_core::capture::LogicCapture;

/// Convenience: decode UART directly from one channel of a capture.
pub fn decode_uart_channel(
    cap: &LogicCapture,
    channel: u8,
    cfg: &UartConfig,
) -> Result<Decoded, UartError> {
    let levels = cap.channel_levels(channel);
    uart::decode(&levels, cap.sample_rate_hz, cfg)
}
