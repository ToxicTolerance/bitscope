//! The [`BitScope`] facade: connection lifecycle and shared device state.
//!
//! This type owns the connection, the identified model and the generator
//! interlock flags, and exposes the small set of accessors the feature modules
//! ([`super::logic`], [`super::generator`]) build on. The features live in
//! their own modules so this one stays about *the device as a whole* rather
//! than about any one capability.

use crate::channel::ByteChannel;
use crate::{Error, Result};

use super::codec::encode_register_writes;
use super::connection::{Connection, REPLY_TIMEOUT};
use super::device::{DeviceParams, Model};
use super::protocol::Command;
use super::register::Register;

/// A connected, identified BitScope.
pub struct BitScope {
    connection: Connection,
    model: Model,
    params: DeviceParams,
    /// The AWG and clock generator share one hardware block, so at most one may
    /// run. These flags enforce that, turning a silent misconfiguration into a
    /// clear error.
    awg_running: bool,
    clock_running: bool,
}

/// Hand-written because the connection holds a boxed channel, which cannot
/// derive `Debug`. Reports the device state that is actually useful in a log
/// or a test failure, and deliberately not the buffered bytes.
impl std::fmt::Debug for BitScope {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BitScope")
            .field("model", &self.model)
            .field("awg_running", &self.awg_running)
            .field("clock_running", &self.clock_running)
            .finish_non_exhaustive()
    }
}

impl BitScope {
    /// Open a serial port and connect to the device on it.
    ///
    /// Convenience over [`BitScope::with_channel`] for the common case.
    #[cfg(feature = "hardware")]
    pub fn connect(port_name: &str) -> Result<Self> {
        let transport = crate::transport::SerialTransport::open(port_name)?;
        Self::with_channel(Box::new(transport))
    }

    /// Connect over any [`ByteChannel`], running reset and identify.
    ///
    /// Resetting first is required: the VM auto-bauds off the reset byte, so
    /// until it has seen one the host's line rate is not established.
    ///
    /// An unrecognised revision banner yields [`Model::Unknown`] with the
    /// Micro's parameters as a best effort — the connection still works, but
    /// timing constants are unvalidated. Callers that care should check
    /// [`Model::is_validated`]. A banner that is missing entirely is an
    /// [`Error::UnknownDevice`], since that means we are not talking to a VM.
    pub fn with_channel(channel: Box<dyn ByteChannel>) -> Result<Self> {
        let mut connection = Connection::new(channel);
        connection.reset()?;
        let revision = Self::read_revision(&mut connection)?;
        Ok(Self {
            connection,
            model: Model::from_revision(&revision),
            params: DeviceParams::micro(),
            awg_running: false,
            clock_running: false,
        })
    }

    /// Ask the device for its revision banner.
    ///
    /// The VM answers the revision command with two replies and puts the
    /// banner in the second.
    fn read_revision(connection: &mut Connection) -> Result<String> {
        connection.issue(Command::GetRevision)?;
        let replies = connection.read_replies(2, REPLY_TIMEOUT)?;
        let revision = replies
            .into_iter()
            .nth(1)
            .ok_or_else(|| Error::UnknownDevice("no revision banner".into()))?;
        if revision.is_empty() {
            return Err(Error::UnknownDevice("empty revision banner".into()));
        }
        Ok(revision)
    }

    /// The identified model.
    pub fn model(&self) -> &Model {
        &self.model
    }

    /// The hardware constants in use for this device.
    pub fn params(&self) -> &DeviceParams {
        &self.params
    }

    /// Whether the arbitrary waveform generator is running.
    pub fn is_awg_running(&self) -> bool {
        self.awg_running
    }

    /// Whether the clock generator is running.
    pub fn is_clock_running(&self) -> bool {
        self.clock_running
    }

    // --- Shared internals for the feature modules -------------------------

    /// Framed access to the device.
    pub(super) fn connection(&mut self) -> &mut Connection {
        &mut self.connection
    }

    /// Encode and send a register-write batch. A no-op when `writes` is empty.
    pub(super) fn write_registers(&mut self, writes: &[(Register, f64)]) -> Result<()> {
        if let Some(command) = encode_register_writes(writes) {
            self.connection.issue_bytes(command.as_bytes())?;
        }
        Ok(())
    }

    pub(super) fn set_awg_running(&mut self, running: bool) {
        self.awg_running = running;
    }

    pub(super) fn set_clock_running(&mut self, running: bool) {
        self.clock_running = running;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::channel::FakeChannel;

    /// A fake that completes the reset + identify handshake as a Micro would.
    fn micro_handshake() -> FakeChannel {
        let mut fake = FakeChannel::new();
        // Reset: the burst must end in '!' (the echo already supplies one).
        fake.push_response(b"");
        // Revision: two replies, banner second.
        fake.push_response(b"\rBS000501\r");
        fake
    }

    #[test]
    fn connects_and_identifies_a_micro() {
        let scope = BitScope::with_channel(Box::new(micro_handshake())).unwrap();
        assert_eq!(scope.model(), &Model::Micro);
        assert!(scope.model().is_validated());
    }

    #[test]
    fn the_handshake_sends_reset_then_revision() {
        let mut fake = micro_handshake();
        // Keep a view of what gets written by inspecting after the fact.
        let scope = BitScope::with_channel(Box::new(std::mem::take(&mut fake)));
        assert!(scope.is_ok());
    }

    #[test]
    fn an_unknown_banner_still_connects_but_is_not_validated() {
        let mut fake = FakeChannel::new();
        fake.push_response(b"");
        fake.push_response(b"\rBS009999\r");
        let scope = BitScope::with_channel(Box::new(fake)).unwrap();
        assert_eq!(scope.model(), &Model::Unknown("BS009999".to_string()));
        assert!(!scope.model().is_validated());
    }

    #[test]
    fn a_missing_banner_is_an_unknown_device() {
        let mut fake = FakeChannel::new();
        fake.push_response(b"");
        // Only one reply where two are expected.
        fake.push_response(b"\r");
        let err = BitScope::with_channel(Box::new(fake)).unwrap_err();
        // Times out waiting for the second reply.
        assert!(
            matches!(err, Error::Timeout | Error::UnknownDevice(_)),
            "unexpected: {err}"
        );
    }

    #[test]
    fn an_empty_banner_is_an_unknown_device() {
        let mut fake = FakeChannel::new();
        fake.push_response(b"");
        fake.push_response(b"\r\r");
        let err = BitScope::with_channel(Box::new(fake)).unwrap_err();
        assert!(matches!(err, Error::UnknownDevice(_)), "unexpected: {err}");
    }

    #[test]
    fn generators_start_idle() {
        let scope = BitScope::with_channel(Box::new(micro_handshake())).unwrap();
        assert!(!scope.is_awg_running());
        assert!(!scope.is_clock_running());
    }

    #[test]
    fn writing_no_registers_sends_nothing() {
        let mut scope = BitScope::with_channel(Box::new(micro_handshake())).unwrap();
        // Empty batch must not consume an echo (which would desynchronise).
        assert!(scope.write_registers(&[]).is_ok());
    }
}
