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

use super::{CanTransport, TransportError};
use log::{debug, info, warn};
use socketcan::{
    CanDataFrame, CanFilter, CanFrame, CanSocket, EmbeddedFrame, ExtendedId, Frame, Socket,
    SocketOptions,
};
use std::io;
use std::time::{Duration, Instant};

// From <linux/can.h> / <linux/can/error.h>.
const CAN_EFF_FLAG: u32 = 0x8000_0000;
const CAN_RTR_FLAG: u32 = 0x4000_0000;
const CAN_ERR_CRTL: u32 = 0x0000_0004;
const CAN_ERR_BUSOFF: u32 = 0x0000_0040;
const CAN_ERR_RESTARTED: u32 = 0x0000_0100;
/// `ENOBUFS` on Linux: the interface transmit queue is full.
const ENOBUFS: i32 = 105;

/// [`CanTransport`] over a raw SocketCAN socket (e.g. `can0` on an MCP2515 HAT).
///
/// The socket is non-blocking; [`recv`](CanTransport::recv) waits with `poll(2)`.
/// Only extended data frames are delivered (kernel filter); standard, remote
/// and error frames are dropped, except bus-off which is reported as
/// [`TransportError::BusOff`].
#[derive(Debug)]
pub struct SocketCanTransport {
    socket: CanSocket,
    ifname: String,
    tx_timeout: Duration,
}

impl SocketCanTransport {
    /// How long `send` retries while the transmit queue is full.
    pub const DEFAULT_TX_TIMEOUT: Duration = Duration::from_millis(10);

    /// Open the SocketCAN interface `ifname` (e.g. `"can0"`).
    pub fn open(ifname: &str) -> Result<Self, TransportError> {
        let socket = CanSocket::open(ifname)?;
        socket.set_nonblocking(true)?;
        // Accept extended data frames only (EFF set, RTR clear).
        socket.set_filters(&[CanFilter::new(CAN_EFF_FLAG, CAN_EFF_FLAG | CAN_RTR_FLAG)])?;
        socket.set_error_filter(CAN_ERR_BUSOFF | CAN_ERR_RESTARTED | CAN_ERR_CRTL)?;
        info!("SocketCAN interface {ifname} open");
        Ok(Self {
            socket,
            ifname: ifname.to_owned(),
            tx_timeout: Self::DEFAULT_TX_TIMEOUT,
        })
    }

    pub fn ifname(&self) -> &str {
        &self.ifname
    }

    /// How long `send` keeps retrying while the transmit queue is full
    /// before returning [`TransportError::TxQueueFull`].
    pub fn set_tx_timeout(&mut self, timeout: Duration) {
        self.tx_timeout = timeout;
    }

    /// The underlying socket.
    pub fn socket(&self) -> &CanSocket {
        &self.socket
    }

    /// Classify a received frame: `Ok(Some)` for extended data frames,
    /// `Ok(None)` for frames to ignore, `Err(BusOff)` on bus-off.
    fn accept(&self, frame: CanFrame) -> Result<Option<(u32, [u8; 8])>, TransportError> {
        match frame {
            CanFrame::Data(f) if f.is_extended() => {
                let mut data = [0u8; 8];
                let len = f.data().len().min(8);
                data[..len].copy_from_slice(&f.data()[..len]);
                Ok(Some((f.raw_id(), data)))
            }
            CanFrame::Data(_) | CanFrame::Remote(_) => Ok(None),
            CanFrame::Error(e) => {
                let bits = e.error_bits();
                if bits & CAN_ERR_BUSOFF != 0 {
                    warn!("{}: CAN bus-off", self.ifname);
                    return Err(TransportError::BusOff);
                }
                if bits & CAN_ERR_RESTARTED != 0 {
                    info!("{}: CAN controller restarted", self.ifname);
                } else {
                    debug!("{}: CAN error frame {:?}", self.ifname, e.into_error());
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
        let start = Instant::now();
        loop {
            match self.socket.write_frame(&frame) {
                Ok(()) => return Ok(()),
                Err(e) if is_would_block(&e) || e.raw_os_error() == Some(ENOBUFS) => {
                    if start.elapsed() >= self.tx_timeout {
                        return Err(TransportError::TxQueueFull);
                    }
                    std::thread::sleep(Duration::from_micros(100));
                }
                Err(e) => return Err(e.into()),
            }
        }
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(u32, [u8; 8])>, TransportError> {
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
}
