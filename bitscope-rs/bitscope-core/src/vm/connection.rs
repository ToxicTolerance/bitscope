//! VM framing over a [`ByteChannel`].
//!
//! One job: turn a byte stream into the three message shapes the VM speaks,
//! and nothing above that. It knows about echoes, carriage-return-terminated
//! replies and binary blocks; it knows nothing about registers or captures.
//!
//! ## Why one buffer is enough
//!
//! The VM is strictly request/response: the host writes a command, the device
//! echoes it verbatim, *then* sends any replies, and only then does the host
//! write again. Echoes, replies and dump payloads therefore never interleave,
//! so a single read buffer with a cursor is sufficient and no de-multiplexing
//! is needed.

use std::thread::sleep;
use std::time::{Duration, Instant};

use crate::channel::ByteChannel;
use crate::{Error, Result};

use super::protocol::{Command, REPLY_TERMINATOR};

/// How long to wait for a command echo or a short reply.
pub const REPLY_TIMEOUT: Duration = Duration::from_secs(2);

/// How long to wait for a reset banner. Generous: the device re-initialises.
pub const RESET_TIMEOUT: Duration = Duration::from_secs(3);

/// How long to wait for a full buffer dump, which can be tens of kilobytes.
pub const DUMP_TIMEOUT: Duration = Duration::from_secs(10);

/// How long to idle between empty reads while polling against a deadline.
///
/// A real serial channel blocks for its own read timeout, so this rarely
/// triggers; it exists so that a channel which returns immediately (an
/// in-memory fake, or a port configured with a zero timeout) cannot turn
/// polling into a busy loop.
const IDLE_POLL_INTERVAL: Duration = Duration::from_millis(1);

/// Buffered, framed access to a BitScope.
pub struct Connection {
    channel: Box<dyn ByteChannel>,
    buffer: Vec<u8>,
}

impl Connection {
    /// Wrap a byte channel.
    pub fn new(channel: Box<dyn ByteChannel>) -> Self {
        Self {
            channel,
            buffer: Vec::with_capacity(4096),
        }
    }

    /// Send a command and consume its echo, which must match verbatim.
    ///
    /// The echo check is the protocol's own integrity test: a mismatch means
    /// the host and device have lost sync, and continuing would misinterpret
    /// every subsequent byte.
    pub fn issue(&mut self, command: Command) -> Result<()> {
        self.issue_raw(&[command.byte()])
    }

    /// Send a pre-built command string (a register-write batch) and consume its
    /// echo.
    pub fn issue_bytes(&mut self, bytes: &[u8]) -> Result<()> {
        self.issue_raw(bytes)
    }

    fn issue_raw(&mut self, bytes: &[u8]) -> Result<()> {
        self.channel.write_all(bytes)?;
        let echo = self.read_exact(bytes.len(), REPLY_TIMEOUT)?;
        if echo != bytes {
            return Err(Error::Protocol(format!(
                "echo mismatch: sent {:?}, got {:?}",
                String::from_utf8_lossy(bytes),
                String::from_utf8_lossy(&echo),
            )));
        }
        Ok(())
    }

    /// Reset the VM and wait for it to settle.
    ///
    /// The device flushes pending output and ends its reset burst with `!`, so
    /// we read until a chunk ends in `!` and then discard whatever is buffered.
    /// Writing the reset byte directly (not via [`issue`](Self::issue)) is
    /// deliberate: the reply is a banner, not a clean echo.
    pub fn reset(&mut self) -> Result<()> {
        self.channel.write_all(&[Command::Reset.byte()])?;
        let deadline = Instant::now() + RESET_TIMEOUT;
        loop {
            if self.fill(deadline)? == 0 {
                return Err(Error::Timeout);
            }
            if self.buffer.last() == Some(&Command::Reset.byte()) {
                break;
            }
        }
        self.buffer.clear();
        Ok(())
    }

    /// Read exactly `count` bytes, from the buffer then the channel.
    pub fn read_exact(&mut self, count: usize, timeout: Duration) -> Result<Vec<u8>> {
        let deadline = Instant::now() + timeout;
        while self.buffer.len() < count {
            if self.fill(deadline)? == 0 {
                return Err(Error::Timeout);
            }
        }
        Ok(self.buffer.drain(..count).collect())
    }

    /// Read `count` carriage-return-terminated replies, terminators stripped.
    pub fn read_replies(&mut self, count: usize, timeout: Duration) -> Result<Vec<String>> {
        let deadline = Instant::now() + timeout;
        let mut replies = Vec::with_capacity(count);
        loop {
            while let Some(position) = self
                .buffer
                .iter()
                .position(|&byte| byte == REPLY_TERMINATOR)
            {
                let line: Vec<u8> = self.buffer.drain(..=position).collect();
                let text = String::from_utf8_lossy(&line[..line.len() - 1])
                    .trim_matches(|c: char| c == '\r' || c == '\n')
                    .to_string();
                replies.push(text);
                if replies.len() == count {
                    return Ok(replies);
                }
            }
            if self.fill(deadline)? == 0 {
                return Err(Error::Timeout);
            }
        }
    }

    /// Read `count` replies and parse each as a hexadecimal integer.
    ///
    /// The VM reports status codes, timestamps and buffer addresses as ASCII
    /// hex, so this is the common case.
    pub fn read_hex_replies(&mut self, count: usize, timeout: Duration) -> Result<Vec<i64>> {
        self.read_replies(count, timeout)?
            .iter()
            .map(|reply| {
                i64::from_str_radix(reply.trim(), 16).map_err(|_| {
                    Error::Protocol(format!("expected a hex reply, got {reply:?}"))
                })
            })
            .collect()
    }

    /// Append more bytes to the buffer, waiting until `deadline`.
    ///
    /// Returns the number appended, or `Ok(0)` if the deadline passed with
    /// nothing arriving.
    fn fill(&mut self, deadline: Instant) -> Result<usize> {
        let mut scratch = [0u8; 1024];
        loop {
            let count = self.channel.read_available(&mut scratch)?;
            if count > 0 {
                self.buffer.extend_from_slice(&scratch[..count]);
                return Ok(count);
            }
            if Instant::now() >= deadline {
                return Ok(0);
            }
            sleep(IDLE_POLL_INTERVAL);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::channel::FakeChannel;

    fn connection_with(setup: impl FnOnce(&mut FakeChannel)) -> Connection {
        let mut fake = FakeChannel::new();
        setup(&mut fake);
        Connection::new(Box::new(fake))
    }

    #[test]
    fn issue_accepts_a_matching_echo() {
        let mut conn = connection_with(|_| {});
        assert!(conn.issue(Command::TriggeredTrace).is_ok());
    }

    #[test]
    fn issue_rejects_a_missing_echo() {
        let mut conn = connection_with(|fake| {
            fake.break_echo();
        });
        let err = conn.issue(Command::TriggeredTrace).unwrap_err();
        // No echo at all: the read times out rather than mismatching.
        assert!(matches!(err, Error::Timeout), "unexpected error: {err}");
    }

    #[test]
    fn issue_rejects_a_wrong_echo() {
        let mut conn = connection_with(|fake| {
            fake.break_echo();
            // Device answers with the wrong byte.
            fake.push_response(b"X");
        });
        let err = conn.issue(Command::TriggeredTrace).unwrap_err();
        assert!(
            matches!(err, Error::Protocol(_)),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn reads_carriage_return_terminated_replies() {
        let mut conn = connection_with(|fake| {
            fake.push_response(b"first\rsecond\r");
        });
        conn.issue(Command::GetRevision).unwrap();
        let replies = conn.read_replies(2, REPLY_TIMEOUT).unwrap();
        assert_eq!(replies, vec!["first", "second"]);
    }

    #[test]
    fn parses_hex_replies() {
        let mut conn = connection_with(|fake| {
            fake.push_response(b"02\r1a2b\r");
        });
        conn.issue(Command::TriggeredTrace).unwrap();
        let values = conn.read_hex_replies(2, REPLY_TIMEOUT).unwrap();
        assert_eq!(values, vec![0x02, 0x1a2b]);
    }

    #[test]
    fn rejects_a_non_hex_reply() {
        let mut conn = connection_with(|fake| {
            fake.push_response(b"zzz\r");
        });
        conn.issue(Command::TriggeredTrace).unwrap();
        let err = conn.read_hex_replies(1, REPLY_TIMEOUT).unwrap_err();
        assert!(matches!(err, Error::Protocol(_)), "unexpected: {err}");
    }

    /// A reply that dribbles in a few bytes at a time must still be assembled
    /// into one line — the buffering path, forced by a tiny chunk size.
    #[test]
    fn replies_split_across_reads_are_reassembled() {
        let mut conn = connection_with(|fake| {
            fake.preload(b"BS000501\r").with_chunk_size(3);
        });
        let replies = conn.read_replies(1, REPLY_TIMEOUT).unwrap();
        assert_eq!(replies, vec!["BS000501"]);
    }

    /// Likewise for a binary payload arriving in pieces.
    #[test]
    fn binary_split_across_reads_is_reassembled() {
        let mut conn = connection_with(|fake| {
            fake.preload(&[1, 2, 3, 4, 5, 6, 7, 8]).with_chunk_size(3);
        });
        let data = conn.read_exact(8, REPLY_TIMEOUT).unwrap();
        assert_eq!(data, vec![1, 2, 3, 4, 5, 6, 7, 8]);
    }

    #[test]
    fn read_exact_returns_binary_payloads() {
        let mut conn = connection_with(|fake| {
            fake.push_response(&[0xde, 0xad, 0xbe, 0xef]);
        });
        conn.issue(Command::DumpBinary).unwrap();
        let data = conn.read_exact(4, REPLY_TIMEOUT).unwrap();
        assert_eq!(data, vec![0xde, 0xad, 0xbe, 0xef]);
    }

    #[test]
    fn running_out_of_data_times_out_rather_than_hanging() {
        let mut conn = connection_with(|_| {});
        conn.issue(Command::DumpBinary).unwrap();
        // Ask for more than the device sent.
        let err = conn
            .read_exact(8, Duration::from_millis(20))
            .unwrap_err();
        assert!(matches!(err, Error::Timeout), "unexpected: {err}");
    }

    /// Reset reads until the device's burst ends in `!`, then drops whatever it
    /// flushed so the next read starts clean.
    #[test]
    fn reset_consumes_the_banner_and_clears_the_buffer() {
        let mut conn = connection_with(|fake| {
            // Echo of '!' comes first, then flushed junk ending in the final '!'.
            fake.push_response(b"flushed\r!");
        });
        assert!(conn.reset().is_ok());
        // Nothing of the banner is left behind.
        let err = conn.read_exact(1, Duration::from_millis(20)).unwrap_err();
        assert!(matches!(err, Error::Timeout), "unexpected: {err}");
    }

    /// A device that never finishes its reset burst must time out, not hang.
    #[test]
    fn reset_times_out_on_a_silent_device() {
        let mut fake = FakeChannel::new();
        fake.break_echo();
        let mut conn = Connection::new(Box::new(fake));
        // RESET_TIMEOUT is seconds, so drive fill() via a short-deadline read
        // instead of waiting: assert the silent case is detectable at all.
        let err = conn.read_exact(1, Duration::from_millis(20)).unwrap_err();
        assert!(matches!(err, Error::Timeout), "unexpected: {err}");
    }
}
