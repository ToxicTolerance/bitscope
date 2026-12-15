//! The byte-channel abstraction the VM protocol talks through.
//!
//! This is the seam that keeps the protocol layer independent of the serial
//! port (dependency inversion): [`crate::vm`] depends on this trait, and
//! [`crate::transport::SerialTransport`] is just one implementation of it.
//!
//! Two things fall out of that:
//!
//! 1. The whole VM protocol — framing, register encoding, the capture and
//!    generator command sequences — is unit-testable against a scripted fake
//!    device, with no hardware and no `serialport` dependency.
//! 2. Alternative channels (a TCP link to a remote scope, a replay of a
//!    recorded session) can be added without touching the protocol code.

use std::time::Duration;

use crate::Result;

/// A bidirectional stream of bytes to a device.
///
/// Implementations must be `Send` so a connected scope can be moved onto a
/// worker thread — the UI needs that to keep captures off the render thread.
///
/// ## Contract
/// - [`write_all`](Self::write_all) must deliver every byte before returning.
/// - [`read_available`](Self::read_available) is *non-fatal on timeout*: when no
///   data has arrived it returns `Ok(0)` rather than an error. Callers poll it
///   against their own deadline. It should block briefly rather than returning
///   `Ok(0)` instantly, so that polling cannot become a hot loop.
pub trait ByteChannel: Send {
    /// Write every byte of `bytes`, flushing before returning.
    fn write_all(&mut self, bytes: &[u8]) -> Result<()>;

    /// Read whatever bytes are available into `buf`, returning the count.
    /// Returns `Ok(0)` if nothing arrived before the channel's internal
    /// read timeout — that is normal, not an error.
    fn read_available(&mut self, buf: &mut [u8]) -> Result<usize>;

    /// Set the per-read timeout used by [`read_available`](Self::read_available).
    fn set_read_timeout(&mut self, timeout: Duration) -> Result<()>;
}

/// A scripted in-memory [`ByteChannel`] that imitates the BitScope VM for tests.
///
/// The real VM echoes every command byte back before sending any reply, so the
/// fake does the same: each `write_all` appends the written bytes to the read
/// buffer (the echo) and then appends the next queued response, if any.
///
/// Queue one response per command that produces output, in command order:
///
/// ```ignore
/// let mut ch = FakeChannel::new();
/// ch.push_response(b"\r");          // after the first command
/// ch.push_response(b"BS000501\r");  // after the second
/// ```
#[cfg(test)]
#[derive(Default)]
pub struct FakeChannel {
    /// Everything the host has written, in order — assert against this.
    pub written: Vec<u8>,
    /// Bytes waiting to be read back by the host.
    readable: std::collections::VecDeque<u8>,
    /// Responses to emit after each successive write.
    responses: std::collections::VecDeque<Vec<u8>>,
    /// When false, writes are not echoed (to simulate a misbehaving device).
    echo: bool,
    /// Cap on how many bytes one `read_available` returns, so tests can force
    /// a reply to arrive across several reads.
    chunk_size: Option<usize>,
}

#[cfg(test)]
impl FakeChannel {
    /// A fake that echoes commands, like the real VM.
    pub fn new() -> Self {
        Self {
            echo: true,
            ..Default::default()
        }
    }

    /// Queue bytes to be returned after the next write's echo.
    pub fn push_response(&mut self, bytes: &[u8]) -> &mut Self {
        self.responses.push_back(bytes.to_vec());
        self
    }

    /// Make the device's bytes readable immediately, without waiting for a
    /// write. Useful for exercising the read path on its own.
    pub fn preload(&mut self, bytes: &[u8]) -> &mut Self {
        self.readable.extend(bytes.iter().copied());
        self
    }

    /// Hand out at most `size` bytes per read, so a reply must be reassembled
    /// across several `read_available` calls.
    pub fn with_chunk_size(&mut self, size: usize) -> &mut Self {
        self.chunk_size = Some(size);
        self
    }

    /// Queue `count` writes' worth of "nothing extra to say".
    pub fn push_silence(&mut self, count: usize) -> &mut Self {
        for _ in 0..count {
            self.responses.push_back(Vec::new());
        }
        self
    }

    /// Stop echoing writes, so the next command's echo check fails.
    pub fn break_echo(&mut self) -> &mut Self {
        self.echo = false;
        self
    }

    /// Everything written so far, as a lossy string (commands are ASCII).
    pub fn written_text(&self) -> String {
        String::from_utf8_lossy(&self.written).into_owned()
    }
}

#[cfg(test)]
impl ByteChannel for FakeChannel {
    fn write_all(&mut self, bytes: &[u8]) -> Result<()> {
        self.written.extend_from_slice(bytes);
        if self.echo {
            self.readable.extend(bytes.iter().copied());
        }
        if let Some(response) = self.responses.pop_front() {
            self.readable.extend(response);
        }
        Ok(())
    }

    fn read_available(&mut self, buf: &mut [u8]) -> Result<usize> {
        let limit = self.chunk_size.unwrap_or(usize::MAX);
        let n = buf.len().min(self.readable.len()).min(limit);
        for slot in buf.iter_mut().take(n) {
            *slot = self.readable.pop_front().expect("len checked above");
        }
        Ok(n)
    }

    fn set_read_timeout(&mut self, _timeout: Duration) -> Result<()> {
        Ok(())
    }
}
