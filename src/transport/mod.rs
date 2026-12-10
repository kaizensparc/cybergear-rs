//! Pluggable CAN transports.
//!
//! The [`Controller`](crate::controller::Controller) talks to the bus through the
//! [`CanTransport`] trait. Available implementations:
//!
//! - [`socketcan::SocketCanTransport`] (Linux, feature `socketcan`, default)
//! - [`canusb::CanUsbTransport`] (Waveshare USB-CAN-A serial dongle, feature `canusb`)
//! - [`mock::MockTransport`] (always available, for tests)

use std::time::Duration;
use thiserror::Error;

#[cfg(all(feature = "canusb", unix))]
pub mod canusb;
pub mod mock;
#[cfg(all(feature = "socketcan", target_os = "linux"))]
pub mod socketcan;

/// `now + timeout`, saturating instead of panicking on overflow.
pub(crate) fn deadline_after(timeout: Duration) -> std::time::Instant {
    let now = std::time::Instant::now();
    now.checked_add(timeout)
        .or_else(|| now.checked_add(Duration::from_secs(u32::MAX as u64)))
        .unwrap_or(now)
}

/// Errors reported by a [`CanTransport`].
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum TransportError {
    /// Underlying I/O failure (socket, serial port, ...).
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    /// The CAN controller went bus-off.
    #[error("CAN controller is bus-off")]
    BusOff,
    /// The identifier does not fit in 29 bits.
    #[error("CAN id {0:#x} does not fit in 29 bits")]
    InvalidId(u32),
    /// The transmit queue stayed full for too long.
    #[error("CAN transmit queue full")]
    TxQueueFull,
    /// Malformed data received from the adapter.
    #[error("protocol error: {0}")]
    Protocol(String),
}

/// A CAN bus carrying 29-bit extended frames with 8 data bytes.
pub trait CanTransport {
    /// Send one extended frame. `id` must fit in 29 bits.
    fn send(&mut self, id: u32, data: &[u8; 8]) -> Result<(), TransportError>;

    /// Receive one extended frame, waiting at most `timeout`.
    ///
    /// Returns `Ok(None)` when nothing arrived in time. A zero timeout must not block.
    fn recv(&mut self, timeout: Duration) -> Result<Option<(u32, [u8; 8])>, TransportError>;
}

impl<T: CanTransport + ?Sized> CanTransport for Box<T> {
    fn send(&mut self, id: u32, data: &[u8; 8]) -> Result<(), TransportError> {
        (**self).send(id, data)
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(u32, [u8; 8])>, TransportError> {
        (**self).recv(timeout)
    }
}

impl<T: CanTransport + ?Sized> CanTransport for &mut T {
    fn send(&mut self, id: u32, data: &[u8; 8]) -> Result<(), TransportError> {
        (**self).send(id, data)
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(u32, [u8; 8])>, TransportError> {
        (**self).recv(timeout)
    }
}
