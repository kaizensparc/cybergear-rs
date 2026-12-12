//! Pluggable CAN transports.
//!
//! The [`Controller`](crate::controller::Controller) talks to the bus through the
//! [`CanTransport`] trait. Available implementations:
//!
//! - [`socketcan::SocketCanTransport`] (Linux, feature `socketcan`, default)
//! - [`canusb::CanUsbTransport`] (Waveshare USB-CAN-A serial dongle, feature `canusb`)
//! - [`mock::MockTransport`] (always available, for tests)

use std::time::{Duration, Instant};
use thiserror::Error;

pub mod bus;
#[cfg(all(feature = "canusb", unix))]
pub mod canusb;
pub mod mock;
#[cfg(all(feature = "socketcan", target_os = "linux"))]
pub mod socketcan;

pub use bus::{BusMonitor, BusState, StateProbe, TransportStats};

/// `now + timeout`, saturating instead of panicking on overflow.
pub(crate) fn deadline_after(timeout: Duration) -> std::time::Instant {
    let now = std::time::Instant::now();
    now.checked_add(timeout)
        .or_else(|| now.checked_add(Duration::from_secs(u32::MAX as u64)))
        .unwrap_or(now)
}

/// The 8 data bytes of a received frame, or `None` when its DLC is not 8.
///
/// Every CyberGear frame carries exactly 8 bytes; a shorter frame is not ours
/// (or is corrupt) and must not be zero-padded into a valid-looking one.
pub fn full_frame_data(data: &[u8]) -> Option<[u8; 8]> {
    data.try_into().ok()
}

/// Rate limiter for log messages that could otherwise flood the log
/// (one per `interval`, counting the suppressed ones).
#[derive(Debug, Clone, Default)]
pub(crate) struct LogLimiter {
    last: Option<Instant>,
    suppressed: u64,
}

impl LogLimiter {
    pub(crate) const INTERVAL: Duration = Duration::from_secs(5);

    /// `Some(suppressed since the last message)` when a message may be logged now.
    pub(crate) fn ready(&mut self) -> Option<u64> {
        let now = Instant::now();
        match self.last {
            Some(t) if now.saturating_duration_since(t) < Self::INTERVAL => {
                self.suppressed += 1;
                None
            }
            _ => {
                self.last = Some(now);
                Some(std::mem::take(&mut self.suppressed))
            }
        }
    }
}

/// Errors reported by a [`CanTransport`].
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum TransportError {
    /// Underlying I/O failure (socket, serial port, ...).
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    /// The CAN controller went bus-off (returned once, by the `recv` that
    /// read the bus-off report), or a send failed because it still is. The
    /// state is in [`CanTransport::bus_state`]; sends are never refused on it.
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
    /// The adapter went away (e.g. USB dongle unplugged: end of file on the port).
    #[error("CAN adapter disconnected")]
    Disconnected,
    /// A frame was only partly written to a serial adapter: its framing can
    /// no longer be trusted. Every later call fails with this; reopen the
    /// transport (which re-sends the adapter's init command).
    #[error("CAN adapter link broken by a partial write: reopen it")]
    LinkBroken,
}

/// A CAN bus carrying 29-bit extended frames with 8 data bytes.
pub trait CanTransport {
    /// Send one extended frame. `id` must fit in 29 bits.
    fn send(&mut self, id: u32, data: &[u8; 8]) -> Result<(), TransportError>;

    /// Receive one extended frame, waiting at most `timeout`.
    ///
    /// Returns `Ok(None)` when nothing arrived in time. A zero timeout must not block.
    /// Frames whose DLC is not 8 are dropped (and counted in [`stats`](Self::stats)).
    fn recv(&mut self, timeout: Duration) -> Result<Option<(u32, [u8; 8])>, TransportError>;

    /// Last known state of the CAN controller ([`BusState::Unknown`] if the
    /// transport cannot tell). Error-passive means our frames are not being
    /// acknowledged (or the bus is very noisy): the motor may be unreachable.
    fn bus_state(&self) -> BusState {
        BusState::Unknown
    }

    /// Error and drop counters.
    fn stats(&self) -> TransportStats {
        TransportStats::default()
    }
}

impl<T: CanTransport + ?Sized> CanTransport for Box<T> {
    fn send(&mut self, id: u32, data: &[u8; 8]) -> Result<(), TransportError> {
        (**self).send(id, data)
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(u32, [u8; 8])>, TransportError> {
        (**self).recv(timeout)
    }

    fn bus_state(&self) -> BusState {
        (**self).bus_state()
    }

    fn stats(&self) -> TransportStats {
        (**self).stats()
    }
}

impl<T: CanTransport + ?Sized> CanTransport for &mut T {
    fn send(&mut self, id: u32, data: &[u8; 8]) -> Result<(), TransportError> {
        (**self).send(id, data)
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(u32, [u8; 8])>, TransportError> {
        (**self).recv(timeout)
    }

    fn bus_state(&self) -> BusState {
        (**self).bus_state()
    }

    fn stats(&self) -> TransportStats {
        (**self).stats()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_8_byte_frames_are_accepted() {
        assert_eq!(full_frame_data(&[1; 8]), Some([1; 8]));
        assert_eq!(full_frame_data(&[1; 7]), None);
        assert_eq!(full_frame_data(&[]), None);
    }

    #[test]
    fn log_limiter_counts_suppressed_messages() {
        let mut l = LogLimiter::default();
        assert_eq!(l.ready(), Some(0));
        assert_eq!(l.ready(), None);
        assert_eq!(l.ready(), None);
        l.last = Some(Instant::now() - LogLimiter::INTERVAL);
        assert_eq!(l.ready(), Some(2));
    }
}
