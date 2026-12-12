//! CAN controller state and error counters shared by the transports.

use super::TransportError;
use log::{info, warn};
use std::io;
use std::time::{Duration, Instant};

// Linux SocketCAN error-frame classes (<linux/can/error.h>), in the CAN id.
/// TX timeout (by the netdevice driver).
pub const CAN_ERR_TX_TIMEOUT: u32 = 0x0000_0001;
/// Lost arbitration.
pub const CAN_ERR_LOSTARB: u32 = 0x0000_0002;
/// Controller problems (details in `data[1]`).
pub const CAN_ERR_CRTL: u32 = 0x0000_0004;
/// Protocol violations.
pub const CAN_ERR_PROT: u32 = 0x0000_0008;
/// Received no ACK on transmission.
pub const CAN_ERR_ACK: u32 = 0x0000_0020;
/// Bus off.
pub const CAN_ERR_BUSOFF: u32 = 0x0000_0040;
/// Bus error (may flood!).
pub const CAN_ERR_BUSERROR: u32 = 0x0000_0080;
/// Controller restarted.
pub const CAN_ERR_RESTARTED: u32 = 0x0000_0100;

// Controller status in `data[1]` of a `CAN_ERR_CRTL` frame.
pub const CAN_ERR_CRTL_RX_OVERFLOW: u8 = 0x01;
pub const CAN_ERR_CRTL_TX_OVERFLOW: u8 = 0x02;
pub const CAN_ERR_CRTL_RX_WARNING: u8 = 0x04;
pub const CAN_ERR_CRTL_TX_WARNING: u8 = 0x08;
pub const CAN_ERR_CRTL_RX_PASSIVE: u8 = 0x10;
pub const CAN_ERR_CRTL_TX_PASSIVE: u8 = 0x20;
/// Recovered to error-active state.
pub const CAN_ERR_CRTL_ACTIVE: u8 = 0x40;

/// Error classes a transport subscribes to: state changes (controller
/// status, bus-off, restart), missing ACKs and transmit timeouts. Bus errors
/// and lost arbitration are left out (they can flood).
pub const ERROR_FILTER: u32 =
    CAN_ERR_TX_TIMEOUT | CAN_ERR_CRTL | CAN_ERR_ACK | CAN_ERR_BUSOFF | CAN_ERR_RESTARTED;

/// Upper bound on how long [`send_with_retry`] keeps retrying, whatever the
/// configured timeout: a send must never block a control loop for long.
pub const MAX_TX_TIMEOUT: Duration = Duration::from_millis(100);

/// Pause between two attempts while the transmit queue is full.
const RETRY_PAUSE: Duration = Duration::from_micros(100);

/// Tracks the controller state from SocketCAN error frames.
///
/// Bus-off is sticky: it is left only on a "restarted" frame or a controller
/// status reporting error-active again.
#[derive(Debug, Clone)]
pub struct BusMonitor {
    state: BusState,
    stats: TransportStats,
    log: super::LogLimiter,
}

impl Default for BusMonitor {
    fn default() -> Self {
        Self::new(BusState::Unknown)
    }
}

impl BusMonitor {
    pub fn new(initial: BusState) -> Self {
        Self {
            state: initial,
            stats: TransportStats::default(),
            log: super::LogLimiter::default(),
        }
    }

    pub fn state(&self) -> BusState {
        self.state
    }

    pub fn is_bus_off(&self) -> bool {
        self.state == BusState::BusOff
    }

    pub fn stats(&self) -> TransportStats {
        self.stats
    }

    /// Count a received frame dropped because its DLC is not 8.
    pub fn note_dropped_frame(&mut self) {
        self.stats.dropped_frames += 1;
    }

    /// Count a data frame discarded while bus-off.
    pub fn note_discarded_while_bus_off(&mut self) {
        self.stats.discarded_while_bus_off += 1;
    }

    /// Update the state from an error frame (`class` = error bits of the CAN
    /// id, `data` = its payload). Returns the new state.
    pub fn on_error_frame(&mut self, class: u32, data: &[u8]) -> BusState {
        self.stats.error_frames += 1;
        let before = self.state;
        if class & CAN_ERR_ACK != 0 {
            self.stats.ack_errors += 1;
        }
        if class & CAN_ERR_TX_TIMEOUT != 0 {
            self.stats.tx_timeouts += 1;
        }
        let status = data.get(1).copied().unwrap_or(0);
        if class & CAN_ERR_BUSOFF != 0 {
            if self.state != BusState::BusOff {
                self.stats.bus_off_events += 1;
            }
            self.state = BusState::BusOff;
        } else if class & CAN_ERR_RESTARTED != 0 {
            self.stats.restarts += 1;
            self.state = BusState::ErrorActive;
        } else if class & CAN_ERR_CRTL != 0 {
            if status & CAN_ERR_CRTL_ACTIVE != 0 {
                self.state = BusState::ErrorActive;
            } else if self.state != BusState::BusOff {
                if status & (CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_PASSIVE) != 0 {
                    self.state = BusState::ErrorPassive;
                } else if status & (CAN_ERR_CRTL_RX_WARNING | CAN_ERR_CRTL_TX_WARNING) != 0 {
                    self.state = BusState::ErrorWarning;
                }
            }
        }
        if self.state != before {
            match self.state {
                BusState::BusOff | BusState::ErrorPassive | BusState::ErrorWarning => {
                    warn!("CAN controller state {before:?} -> {:?}", self.state)
                }
                _ => info!("CAN controller state {before:?} -> {:?}", self.state),
            }
        } else if class & (CAN_ERR_ACK | CAN_ERR_TX_TIMEOUT) != 0 {
            if let Some(suppressed) = self.log.ready() {
                warn!(
                    "CAN error frame {class:#x} (no ACK / TX timeout: is the motor powered and \
                     connected?); {suppressed} similar suppressed"
                );
            }
        }
        self.state
    }
}

/// Whether a send error means "transmit queue full, retry later".
pub fn is_queue_full(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
    ) || e.raw_os_error() == Some(libc::ENOBUFS)
}

/// Call `attempt` until it succeeds, retrying (with a short pause) while the
/// transmit queue is full, for at most `timeout` (capped at
/// [`MAX_TX_TIMEOUT`]); then fail with [`TransportError::TxQueueFull`]. Other
/// errors are returned at once.
pub fn send_with_retry(
    timeout: Duration,
    mut attempt: impl FnMut() -> io::Result<()>,
) -> Result<(), TransportError> {
    let timeout = timeout.min(MAX_TX_TIMEOUT);
    let start = Instant::now();
    loop {
        match attempt() {
            Ok(()) => return Ok(()),
            Err(e) if is_queue_full(&e) => {
                let elapsed = start.elapsed();
                if elapsed >= timeout {
                    return Err(TransportError::TxQueueFull);
                }
                std::thread::sleep(RETRY_PAUSE.min(timeout - elapsed));
            }
            Err(e) => return Err(e.into()),
        }
    }
}

/// State of the CAN controller (ISO 11898 fault confinement).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum BusState {
    /// The transport cannot tell (e.g. a serial dongle that hides error frames).
    #[default]
    Unknown,
    /// Normal operation.
    ErrorActive,
    /// An error counter reached the warning level (96).
    ErrorWarning,
    /// An error counter reached 128: frames are still sent, but typically
    /// nobody acknowledges them (motor unpowered / disconnected) or the bus is
    /// very noisy.
    ErrorPassive,
    /// The controller disconnected itself from the bus; nothing can be sent or
    /// received until it is restarted.
    BusOff,
}

/// Error and drop counters of a transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct TransportStats {
    /// Received frames dropped because their DLC was not 8.
    pub dropped_frames: u64,
    /// Data frames discarded while the controller was bus-off.
    pub discarded_while_bus_off: u64,
    /// Error frames received.
    pub error_frames: u64,
    /// Transmissions not acknowledged by any node.
    pub ack_errors: u64,
    /// Transmit timeouts reported by the driver.
    pub tx_timeouts: u64,
    /// Transitions into bus-off.
    pub bus_off_events: u64,
    /// Controller restarts (bus-off recovery).
    pub restarts: u64,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transport::TransportError;
    use std::io;
    use std::time::{Duration, Instant};

    const NO_DATA: [u8; 8] = [0; 8];

    fn crtl(status: u8) -> [u8; 8] {
        [0, status, 0, 0, 0, 0, 0, 0]
    }

    #[test]
    fn bus_off_is_sticky_until_the_controller_restarts() {
        let mut m = BusMonitor::new(BusState::ErrorActive);
        assert_eq!(m.on_error_frame(CAN_ERR_BUSOFF, &NO_DATA), BusState::BusOff);
        assert!(m.is_bus_off());
        // other error frames do not end bus-off
        m.on_error_frame(CAN_ERR_ACK, &NO_DATA);
        m.on_error_frame(CAN_ERR_CRTL, &crtl(CAN_ERR_CRTL_TX_PASSIVE));
        assert_eq!(m.state(), BusState::BusOff);
        assert_eq!(
            m.on_error_frame(CAN_ERR_RESTARTED, &NO_DATA),
            BusState::ErrorActive
        );
        let st = m.stats();
        assert_eq!((st.bus_off_events, st.restarts, st.ack_errors), (1, 1, 1));
        assert_eq!(st.error_frames, 4);
    }

    #[test]
    fn error_active_status_also_ends_bus_off() {
        let mut m = BusMonitor::new(BusState::ErrorActive);
        m.on_error_frame(CAN_ERR_BUSOFF, &NO_DATA);
        assert_eq!(
            m.on_error_frame(CAN_ERR_CRTL, &crtl(CAN_ERR_CRTL_ACTIVE)),
            BusState::ErrorActive
        );
    }

    #[test]
    fn controller_status_maps_to_warning_and_passive() {
        let mut m = BusMonitor::new(BusState::Unknown);
        assert_eq!(
            m.on_error_frame(CAN_ERR_CRTL, &crtl(CAN_ERR_CRTL_TX_WARNING)),
            BusState::ErrorWarning
        );
        assert_eq!(
            m.on_error_frame(CAN_ERR_CRTL, &crtl(CAN_ERR_CRTL_RX_PASSIVE)),
            BusState::ErrorPassive
        );
        // an overflow report alone does not change the state
        assert_eq!(
            m.on_error_frame(CAN_ERR_CRTL, &crtl(CAN_ERR_CRTL_RX_OVERFLOW)),
            BusState::ErrorPassive
        );
        assert_eq!(
            m.on_error_frame(CAN_ERR_CRTL, &crtl(CAN_ERR_CRTL_ACTIVE)),
            BusState::ErrorActive
        );
    }

    #[test]
    fn ack_and_tx_timeout_errors_are_counted() {
        let mut m = BusMonitor::new(BusState::ErrorActive);
        m.on_error_frame(CAN_ERR_ACK | CAN_ERR_TX_TIMEOUT, &NO_DATA);
        m.on_error_frame(CAN_ERR_ACK, &NO_DATA);
        let st = m.stats();
        assert_eq!((st.ack_errors, st.tx_timeouts), (2, 1));
        assert_eq!(m.state(), BusState::ErrorActive);
    }

    #[test]
    fn the_error_filter_subscribes_to_ack_and_tx_timeout() {
        for class in [
            CAN_ERR_TX_TIMEOUT,
            CAN_ERR_CRTL,
            CAN_ERR_ACK,
            CAN_ERR_BUSOFF,
            CAN_ERR_RESTARTED,
        ] {
            assert_ne!(ERROR_FILTER & class, 0, "{class:#x}");
        }
    }

    fn would_block() -> io::Error {
        io::Error::from(io::ErrorKind::WouldBlock)
    }

    #[test]
    fn bounded_send_retries_until_the_queue_drains() {
        let mut tries = 0;
        let r = send_with_retry(Duration::from_millis(50), || {
            tries += 1;
            if tries < 3 {
                Err(would_block())
            } else {
                Ok(())
            }
        });
        assert!(r.is_ok());
        assert_eq!(tries, 3);
    }

    #[test]
    fn bounded_send_gives_up_with_tx_queue_full() {
        let t = Instant::now();
        let r = send_with_retry(Duration::from_millis(2), || Err(would_block()));
        assert!(matches!(r, Err(TransportError::TxQueueFull)), "{r:?}");
        assert!(t.elapsed() < Duration::from_millis(500));
    }

    #[test]
    fn bounded_send_caps_a_huge_timeout() {
        let t = Instant::now();
        let r = send_with_retry(Duration::MAX, || Err(would_block()));
        assert!(matches!(r, Err(TransportError::TxQueueFull)));
        assert!(t.elapsed() < MAX_TX_TIMEOUT + Duration::from_millis(500));
    }

    #[test]
    fn bounded_send_with_zero_timeout_tries_once() {
        let mut tries = 0;
        let r = send_with_retry(Duration::ZERO, || {
            tries += 1;
            Err(would_block())
        });
        assert!(matches!(r, Err(TransportError::TxQueueFull)));
        assert_eq!(tries, 1);
    }

    #[test]
    fn other_send_errors_are_returned_at_once() {
        let mut tries = 0;
        let r = send_with_retry(Duration::from_millis(50), || {
            tries += 1;
            Err(io::Error::from(io::ErrorKind::PermissionDenied))
        });
        assert!(matches!(r, Err(TransportError::Io(_))));
        assert_eq!(tries, 1);
    }
}
