//! Linux SocketCAN transport (feature `socketcan`, Linux only).
//!
//! ```no_run
//! use cybergear_rs::{Controller, transport::socketcan::SocketCanTransport};
//!
//! let bus = SocketCanTransport::open("can0")?;
//! let mut ctrl = Controller::new(bus, 0x01, [127]);
//! ctrl.enable_motor(127)?;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use super::bus::{self, BusMonitor, BusState, TransportStats};
use super::{CanTransport, LogLimiter, TransportError, full_frame_data};
use log::{info, warn};
use socketcan::{
    CanDataFrame, CanFilter, CanFrame, CanSocket, EmbeddedFrame, ExtendedId, Frame, Socket,
    SocketOptions,
};
use std::io;
use std::time::{Duration, Instant};

// From <linux/can.h>.
const CAN_EFF_FLAG: u32 = 0x8000_0000;
const CAN_RTR_FLAG: u32 = 0x4000_0000;

/// [`CanTransport`] over a raw SocketCAN socket (e.g. `can0` on an MCP2515 HAT).
///
/// The socket is non-blocking; [`recv`](CanTransport::recv) waits with `poll(2)`.
/// Only extended data frames with 8 data bytes are delivered (kernel filter
/// plus a DLC check; shorter frames are dropped and counted).
///
/// Error frames (controller state, bus-off, restart, missing ACK, TX timeout)
/// update [`bus_state`](CanTransport::bus_state) and the
/// [`stats`](CanTransport::stats). Bus-off is **sticky**: once reported, every
/// `send` and `recv` fails with [`TransportError::BusOff`] until the kernel
/// reports that the controller restarted (configure `restart-ms`, or run
/// `ip link set can0 type can restart`). Error-passive is reported by
/// `bus_state()` (and logged); frames still flow.
#[derive(Debug)]
pub struct SocketCanTransport {
    socket: CanSocket,
    ifname: String,
    tx_timeout: Duration,
    monitor: BusMonitor,
    drop_log: LogLimiter,
}

impl SocketCanTransport {
    /// How long `send` retries while the transmit queue is full.
    pub const DEFAULT_TX_TIMEOUT: Duration = Duration::from_millis(2);

    /// Open the SocketCAN interface `ifname` (e.g. `"can0"`).
    pub fn open(ifname: &str) -> Result<Self, TransportError> {
        let socket = CanSocket::open(ifname)?;
        socket.set_nonblocking(true)?;
        // Accept extended data frames only (EFF set, RTR clear).
        socket.set_filters(&[CanFilter::new(CAN_EFF_FLAG, CAN_EFF_FLAG | CAN_RTR_FLAG)])?;
        socket.set_error_filter(bus::ERROR_FILTER)?;
        info!("SocketCAN interface {ifname} open");
        Ok(Self {
            socket,
            ifname: ifname.to_owned(),
            tx_timeout: Self::DEFAULT_TX_TIMEOUT,
            // The interface is up; a bus-off that happened before we opened
            // the socket is not reported to us.
            monitor: BusMonitor::new(BusState::ErrorActive),
            drop_log: LogLimiter::default(),
        })
    }

    pub fn ifname(&self) -> &str {
        &self.ifname
    }

    /// How long `send` keeps retrying while the transmit queue is full
    /// before returning [`TransportError::TxQueueFull`] (default 2 ms, capped
    /// at [`bus::MAX_TX_TIMEOUT`]).
    pub fn set_tx_timeout(&mut self, timeout: Duration) {
        self.tx_timeout = timeout.min(bus::MAX_TX_TIMEOUT);
    }

    pub fn tx_timeout(&self) -> Duration {
        self.tx_timeout
    }

    /// The underlying socket.
    pub fn socket(&self) -> &CanSocket {
        &self.socket
    }

    /// While bus-off, read everything queued (without blocking) looking for
    /// the restart; data frames read meanwhile are stale and discarded.
    fn check_restart(&mut self) -> Result<(), TransportError> {
        while self.monitor.is_bus_off() {
            match self.socket.read_frame() {
                Ok(CanFrame::Error(e)) => {
                    self.monitor.on_error_frame(e.error_bits(), e.data());
                }
                Ok(_) => self.monitor.note_discarded_while_bus_off(),
                Err(e) if is_would_block(&e) => return Err(TransportError::BusOff),
                Err(e) => return Err(e.into()),
            }
        }
        Ok(())
    }

    /// Classify a received frame: `Ok(Some)` for extended 8-byte data frames,
    /// `Ok(None)` for frames to ignore, `Err(BusOff)` on bus-off.
    fn accept(&mut self, frame: CanFrame) -> Result<Option<(u32, [u8; 8])>, TransportError> {
        match frame {
            CanFrame::Data(f) if f.is_extended() => match full_frame_data(f.data()) {
                Some(data) => Ok(Some((f.raw_id(), data))),
                None => {
                    self.monitor.note_dropped_frame();
                    if let Some(suppressed) = self.drop_log.ready() {
                        warn!(
                            "{}: dropping frame {:08X} with DLC {} (expected 8); {suppressed} \
                             similar suppressed",
                            self.ifname,
                            f.raw_id(),
                            f.data().len()
                        );
                    }
                    Ok(None)
                }
            },
            CanFrame::Data(_) | CanFrame::Remote(_) => Ok(None),
            CanFrame::Error(e) => {
                if self.monitor.on_error_frame(e.error_bits(), e.data()) == BusState::BusOff {
                    warn!("{}: CAN bus-off", self.ifname);
                    return Err(TransportError::BusOff);
                }
                Ok(None)
            }
        }
    }
}

fn is_would_block(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
    )
}

impl CanTransport for SocketCanTransport {
    fn send(&mut self, id: u32, data: &[u8; 8]) -> Result<(), TransportError> {
        let ext = ExtendedId::new(id).ok_or(TransportError::InvalidId(id))?;
        let frame = CanDataFrame::new(ext, data).ok_or(TransportError::InvalidId(id))?;
        self.check_restart()?;
        let socket = &self.socket;
        bus::send_with_retry(self.tx_timeout, || socket.write_frame(&frame))
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(u32, [u8; 8])>, TransportError> {
        self.check_restart()?;
        let deadline = super::deadline_after(timeout);
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            let res = if remaining.is_zero() {
                self.socket.read_frame()
            } else {
                self.socket.read_frame_timeout(remaining)
            };
            match res {
                Ok(frame) => {
                    if let Some(frame) = self.accept(frame)? {
                        return Ok(Some(frame));
                    }
                }
                Err(e) if is_would_block(&e) => {
                    if remaining.is_zero() || Instant::now() >= deadline {
                        return Ok(None);
                    }
                }
                Err(e) => return Err(e.into()),
            }
        }
    }

    fn bus_state(&self) -> BusState {
        self.monitor.state()
    }

    fn stats(&self) -> TransportStats {
        self.monitor.stats()
    }
}
