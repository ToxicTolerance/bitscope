//! Serial [`ByteChannel`] implementation and port enumeration.
//!
//! This module is deliberately dumb: it opens a port and moves bytes. All
//! protocol meaning lives in [`crate::vm`], which depends only on the
//! [`ByteChannel`] trait — never on this type.

use std::io::{Read, Write};
use std::time::Duration;

use crate::channel::ByteChannel;
use crate::Result;

/// USB vendor ID of the FTDI chip the BitScope Micro uses.
pub const FTDI_VID: u16 = 0x0403;
/// USB product ID of the FT232R on the BitScope Micro.
pub const FTDI_PID: u16 = 0x6001;

/// The host baud rate used to open the port.
///
/// The Micro enumerates as an FTDI FT232R, not a true CDC device, so the line
/// rate is real — but the VM *auto-bauds* off the width of the `!` reset byte,
/// so any standard rate the host and FTDI agree on works. The VM's own sample
/// timing is independent of this value.
const HOST_BAUD: u32 = 115_200;

/// Per-read timeout. Deliberately short: the VM layer polls against its own
/// wall-clock deadlines, so a short per-read timeout keeps it responsive
/// without ever blocking for a whole capture.
const READ_TIMEOUT: Duration = Duration::from_millis(200);

/// A candidate serial port.
#[derive(Debug, Clone)]
pub struct PortInfo {
    pub name: String,
    /// USB VID/PID if the OS exposed it.
    pub vid_pid: Option<(u16, u16)>,
}

impl PortInfo {
    /// Whether this port's USB IDs match the Micro's FTDI chip.
    ///
    /// A match is a strong hint, not proof — other FT232R devices share these
    /// IDs. Only the identify handshake confirms a BitScope.
    pub fn looks_like_bitscope(&self) -> bool {
        self.vid_pid == Some((FTDI_VID, FTDI_PID))
    }
}

/// Enumerate the serial ports present on the host.
///
/// This does not identify BitScopes; use [`PortInfo::looks_like_bitscope`] to
/// rank candidates, then confirm by connecting.
pub fn list_ports() -> Result<Vec<PortInfo>> {
    let ports = serialport::available_ports()?;
    Ok(ports
        .into_iter()
        .map(|p| {
            let vid_pid = match p.port_type {
                serialport::SerialPortType::UsbPort(info) => Some((info.vid, info.pid)),
                _ => None,
            };
            PortInfo {
                name: p.port_name,
                vid_pid,
            }
        })
        .collect())
}

/// An open serial byte channel to the device.
pub struct SerialTransport {
    port: Box<dyn serialport::SerialPort>,
}

impl SerialTransport {
    /// Open `port_name` at the host baud rate.
    pub fn open(port_name: &str) -> Result<Self> {
        let port = serialport::new(port_name, HOST_BAUD)
            .timeout(READ_TIMEOUT)
            .open()?;
        Ok(Self { port })
    }
}

impl ByteChannel for SerialTransport {
    fn write_all(&mut self, bytes: &[u8]) -> Result<()> {
        self.port.write_all(bytes)?;
        self.port.flush()?;
        Ok(())
    }

    fn read_available(&mut self, buf: &mut [u8]) -> Result<usize> {
        match self.port.read(buf) {
            Ok(n) => Ok(n),
            // A read timeout means "nothing yet", which is normal while a trace
            // is arming — the caller polls against its own deadline.
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => Ok(0),
            Err(e) => Err(e.into()),
        }
    }

    fn set_read_timeout(&mut self, timeout: Duration) -> Result<()> {
        self.port.set_timeout(timeout)?;
        Ok(())
    }
}
