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

use super::bus::{self, BusMonitor, BusState, StateProbe, TransportStats};
use super::{CanTransport, LogLimiter, TransportError, full_frame_data};
use log::{info, warn};
use socketcan::nl::CanState;
use socketcan::{
    CanDataFrame, CanFilter, CanFrame, CanInterface, CanSocket, EmbeddedFrame, ExtendedId, Frame,
    Socket, SocketOptions,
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
/// [`bus_state`](CanTransport::bus_state) and the [`stats`](CanTransport::stats)
/// come from error frames (controller state, bus-off, restart, missing ACK,
/// TX timeout), from received data frames, and from the controller state read
/// over netlink (`IFLA_CAN_STATE`, rate-limited: every 100 ms while not
/// error-active, every second otherwise). The netlink read runs on a
/// background thread ([`StateProbe`], stopped on drop); `send`/`recv` only
/// read the state it published. See [`BusMonitor`] for the rules.
///
/// The cached state never blocks a send or a receive: frames always go to the
/// kernel, which fails the write if the controller really cannot send. `recv`
/// returns [`TransportError::BusOff`] once, when the bus-off error frame is
/// read; after that, check `bus_state()`. With `restart-ms` the MCP2515
/// driver restarts the controller without telling (no "restarted" frame, no
/// error-active report): bus-off ends when a data frame arrives or netlink
/// reports a better state.
#[derive(Debug)]
pub struct SocketCanTransport {
    socket: CanSocket,
    ifname: String,
    /// Background netlink read of the controller state (`None`: unavailable).
    probe: Option<StateProbe>,
    tx_timeout: Duration,
    monitor: BusMonitor,
    drop_log: LogLimiter,
}

fn map_can_state(s: CanState) -> BusState {
    match s {
        CanState::ErrorActive => BusState::ErrorActive,
        CanState::ErrorWarning => BusState::ErrorWarning,
        CanState::ErrorPassive => BusState::ErrorPassive,
        // stopped or sleeping: nothing gets through either
        CanState::BusOff | CanState::Stopped | CanState::Sleeping => BusState::BusOff,
    }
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
        let probe = match CanInterface::open(ifname) {
            // The read (RTM_GETLINK, under the kernel's global RTNL lock) runs
            // on the probe thread. socketcan's `CanInterface` opens a fresh
            // netlink socket per query and does not expose it, so no receive
            // timeout can be set on it: a stuck read only stalls that thread.
            Ok(iface) => StateProbe::spawn(ifname, move || {
                iface
                    .state()
                    .map(|s| s.map(map_can_state))
                    .map_err(|e| io::Error::other(e.to_string()))
            })
            .map_err(|e| warn!("{ifname}: cannot start the controller state thread ({e})"))
            .ok(),
            Err(e) => {
                warn!(
                    "{ifname}: netlink unavailable ({e}); the controller state comes from \
                     error and data frames only"
                );
                None
            }
        };
        info!("SocketCAN interface {ifname} open");
        Ok(Self {
            socket,
            ifname: ifname.to_owned(),
            probe,
            tx_timeout: Self::DEFAULT_TX_TIMEOUT,
            // The interface is up; the first netlink read (logged) corrects this.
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

    /// Quiet period after the last error frame before received data frames
    /// end error-warning / error-passive when netlink is unavailable (default
    /// [`bus::ERROR_DECAY`]).
    pub fn set_error_decay(&mut self, decay: Duration) {
        self.monitor.set_error_decay(decay);
    }

    /// The underlying socket.
    pub fn socket(&self) -> &CanSocket {
        &self.socket
    }

    /// Apply the controller state last published by the probe thread (an
    /// atomic read: never blocks, never touches netlink).
    fn probe(&mut self) {
        if let Some(p) = &mut self.probe {
            p.apply_to(&mut self.monitor, Instant::now());
        }
    }

    /// Classify a received frame: `Ok(Some)` for extended 8-byte data frames,
    /// `Ok(None)` for frames to ignore, `Err(BusOff)` when this error frame
    /// put the controller into bus-off.
    fn accept(&mut self, frame: CanFrame) -> Result<Option<(u32, [u8; 8])>, TransportError> {
        match frame {
            CanFrame::Data(f) if f.is_extended() => {
                self.monitor.on_data_frame(Instant::now());
                match full_frame_data(f.data()) {
                    Some(data) => Ok(Some((f.raw_id(), data))),
                    None => {
                        self.monitor.note_dropped_frame();
                        if let Some(suppressed) = self.drop_log.ready() {
                            warn!(
                                "{}: dropping frame {:08X} with DLC {} (expected 8); \
                                 {suppressed} similar suppressed",
                                self.ifname,
                                f.raw_id(),
                                f.data().len()
                            );
                        }
                        Ok(None)
                    }
                }
            }
            CanFrame::Data(_) | CanFrame::Remote(_) => {
                self.monitor.on_data_frame(Instant::now());
                Ok(None)
            }
            CanFrame::Error(e) => {
                let was_bus_off = self.monitor.is_bus_off();
                if self.monitor.on_error_frame(e.error_bits(), e.data()) == BusState::BusOff
                    && !was_bus_off
                {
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
        self.probe();
        // Never refused on the cached state: the kernel decides.
        let socket = &self.socket;
        match bus::send_with_retry(self.tx_timeout, || socket.write_frame(&frame)) {
            // the queue does not drain because the controller is off the bus
            Err(TransportError::TxQueueFull) if self.monitor.is_bus_off() => {
                Err(TransportError::BusOff)
            }
            r => r,
        }
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(u32, [u8; 8])>, TransportError> {
        self.probe();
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
