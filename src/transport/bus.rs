//! CAN controller state and error counters shared by the transports.

use super::TransportError;
use log::{debug, info, warn};
use std::io;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread::JoinHandle;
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

/// A degraded state (error-warning / error-passive) is considered over once a
/// data frame arrives at least this long after the last error frame (when
/// the real controller state cannot be read, see [`BusMonitor`]).
pub const ERROR_DECAY: Duration = Duration::from_millis(250);
/// How often the real controller state is read while it is not error-active.
pub const PROBE_INTERVAL_DEGRADED: Duration = Duration::from_millis(100);
/// How often the real controller state is read while it is error-active.
pub const PROBE_INTERVAL_ACTIVE: Duration = Duration::from_secs(1);
/// After a failed (or unsupported) state read, try again after this long.
pub const PROBE_RETRY: Duration = Duration::from_secs(5);

/// Tracks the CAN controller state from SocketCAN error frames, received
/// data frames and (optionally) the real controller state read through a
/// probe (netlink `IFLA_CAN_STATE` on SocketCAN).
///
/// The state never blocks traffic: it is information for the application.
/// Some drivers (the MCP2515's `mcp251x`) restart the controller after
/// bus-off (`restart-ms`) without a "restarted" frame and report the return
/// to error-active with an error frame that carries no class bit (dropped by
/// the error filter). So:
///
/// - bus-off ends on a "restarted" frame, an error-active status, a probe
///   reporting a better state, or **any data frame received after it** (the
///   controller is back on the bus);
/// - error-warning / error-passive end on an error-active status or a probe
///   reporting error-active; without a working probe, also when a data frame
///   arrives [`ERROR_DECAY`] or more after the last error frame.
///
/// The probe is polled through [`poll_probe`](Self::poll_probe), rate-limited
/// ([`PROBE_INTERVAL_DEGRADED`] / [`PROBE_INTERVAL_ACTIVE`]); when it fails or
/// reports nothing, the heuristics above apply and it is retried after
/// [`PROBE_RETRY`].
#[derive(Debug, Clone)]
pub struct BusMonitor {
    state: BusState,
    stats: TransportStats,
    log: super::LogLimiter,
    probe_log: super::LogLimiter,
    last_error_at: Option<Instant>,
    decay: Duration,
    /// When the probe was last polled.
    probed_at: Option<Instant>,
    /// Whether the last probe returned a state.
    probe_ok: bool,
    /// Last error frame or frame-driven state change: a state read (by a
    /// [`StateProbe`]) before it is stale.
    frame_event_at: Option<Instant>,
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
            probe_log: super::LogLimiter::default(),
            last_error_at: None,
            decay: ERROR_DECAY,
            probed_at: None,
            probe_ok: false,
            frame_event_at: None,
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

    /// Quiet period after the last error frame before a received data frame
    /// ends error-warning / error-passive (default [`ERROR_DECAY`]).
    pub fn set_error_decay(&mut self, decay: Duration) {
        self.decay = decay;
    }

    /// Count a received frame dropped because its DLC is not 8.
    pub fn note_dropped_frame(&mut self) {
        self.stats.dropped_frames += 1;
    }

    /// Set the state (e.g. from a test), logging and counting the change.
    /// Starts a new decay period.
    pub fn set_state(&mut self, state: BusState, now: Instant) {
        self.last_error_at = Some(now);
        self.change(state, "set");
    }

    fn change(&mut self, new: BusState, why: &str) {
        let before = self.state;
        if new == before {
            return;
        }
        if new == BusState::BusOff {
            self.stats.bus_off_events += 1;
        } else if before == BusState::BusOff {
            self.stats.restarts += 1;
        }
        self.state = new;
        match new {
            BusState::BusOff | BusState::ErrorPassive | BusState::ErrorWarning => {
                warn!("CAN controller state {before:?} -> {new:?} ({why})")
            }
            _ => info!("CAN controller state {before:?} -> {new:?} ({why})"),
        }
    }

    /// [`on_error_frame_at`](Self::on_error_frame_at) now.
    pub fn on_error_frame(&mut self, class: u32, data: &[u8]) -> BusState {
        self.on_error_frame_at(class, data, Instant::now())
    }

    /// Update the state from an error frame (`class` = error bits of the CAN
    /// id, `data` = its payload) received at `now`. Returns the new state.
    pub fn on_error_frame_at(&mut self, class: u32, data: &[u8], now: Instant) -> BusState {
        self.stats.error_frames += 1;
        self.last_error_at = Some(now);
        self.frame_event_at = Some(now);
        let before = self.state;
        if class & CAN_ERR_ACK != 0 {
            self.stats.ack_errors += 1;
        }
        if class & CAN_ERR_TX_TIMEOUT != 0 {
            self.stats.tx_timeouts += 1;
        }
        let status = data.get(1).copied().unwrap_or(0);
        if class & CAN_ERR_BUSOFF != 0 {
            self.change(BusState::BusOff, "error frame");
        } else if class & CAN_ERR_RESTARTED != 0 {
            if self.state != BusState::BusOff {
                // restarted from a state we missed: still a restart
                self.stats.restarts += 1;
            }
            self.change(BusState::ErrorActive, "controller restarted");
        } else if class & CAN_ERR_CRTL != 0 {
            if status & CAN_ERR_CRTL_ACTIVE != 0 {
                self.change(BusState::ErrorActive, "error frame");
            } else if self.state != BusState::BusOff {
                if status & (CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_PASSIVE) != 0 {
                    self.change(BusState::ErrorPassive, "error frame");
                } else if status & (CAN_ERR_CRTL_RX_WARNING | CAN_ERR_CRTL_TX_WARNING) != 0 {
                    self.change(BusState::ErrorWarning, "error frame");
                }
            }
        }
        if self.state == before
            && class & (CAN_ERR_ACK | CAN_ERR_TX_TIMEOUT) != 0
            && let Some(suppressed) = self.log.ready()
        {
            warn!(
                "CAN error frame {class:#x} (no ACK / TX timeout: is the motor powered and \
                 connected?); {suppressed} similar suppressed"
            );
        }
        self.state
    }

    /// A data frame was received at `now`: the controller is on the bus.
    /// Ends bus-off; ends error-warning / error-passive after the decay
    /// period unless a working probe is authoritative.
    pub fn on_data_frame(&mut self, now: Instant) {
        match self.state {
            BusState::BusOff => {
                self.frame_event_at = Some(now);
                self.change(BusState::ErrorActive, "data frame received");
            }
            BusState::ErrorPassive | BusState::ErrorWarning if !self.probe_ok => {
                let quiet = self
                    .last_error_at
                    .is_none_or(|t| now.saturating_duration_since(t) >= self.decay);
                if quiet {
                    self.frame_event_at = Some(now);
                    self.change(BusState::ErrorActive, "data frames without error frames");
                }
            }
            _ => {}
        }
    }

    /// Whether the probe should be polled at `now`.
    pub fn probe_due(&self, now: Instant) -> bool {
        let interval = if !self.probe_ok && self.probed_at.is_some() {
            PROBE_RETRY
        } else if self.state == BusState::ErrorActive {
            PROBE_INTERVAL_ACTIVE
        } else {
            PROBE_INTERVAL_DEGRADED
        };
        self.probed_at
            .is_none_or(|t| now.saturating_duration_since(t) >= interval)
    }

    /// Poll `probe` (the real controller state) if it is due.
    pub fn poll_probe(
        &mut self,
        now: Instant,
        probe: impl FnOnce() -> io::Result<Option<BusState>>,
    ) {
        if self.probe_due(now) {
            let r = probe();
            self.on_probe(now, r);
        }
    }

    /// Apply a result published by a [`StateProbe`] (read at `read_at`; the
    /// thread already logged failures). A state read before the last error
    /// frame or frame-driven change is stale and ignored.
    fn apply_published_probe(&mut self, now: Instant, read_at: Instant, outcome: ProbeOutcome) {
        self.probed_at = Some(now);
        match outcome {
            ProbeOutcome::State(state) => {
                self.probe_ok = true;
                if self.frame_event_at.is_none_or(|t| read_at >= t) {
                    self.change(state, "controller state read");
                }
            }
            ProbeOutcome::Unsupported | ProbeOutcome::Failed => self.probe_ok = false,
        }
    }

    /// Apply a probe result read at `now`. `Ok(None)`: the driver does not
    /// report its state; `Err`: the state could not be read. Both fall back
    /// to the error-frame / data-frame heuristics.
    pub fn on_probe(&mut self, now: Instant, result: io::Result<Option<BusState>>) {
        self.probed_at = Some(now);
        match result {
            Ok(Some(state)) => {
                self.probe_ok = true;
                self.change(state, "controller state read");
            }
            Ok(None) => {
                self.probe_ok = false;
                if let Some(suppressed) = self.probe_log.ready() {
                    info!(
                        "CAN controller state not reported by the driver; using error and \
                         data frames ({suppressed} similar suppressed)"
                    );
                }
            }
            Err(e) => {
                self.probe_ok = false;
                if let Some(suppressed) = self.probe_log.ready() {
                    warn!(
                        "reading the CAN controller state failed: {e}; using error and data \
                         frames ({suppressed} similar suppressed)"
                    );
                }
            }
        }
    }
}

/// How long dropping a [`StateProbe`] waits for its thread to stop before
/// leaving it behind (a probe stuck in the kernel cannot be interrupted).
pub const PROBE_STOP_TIMEOUT: Duration = Duration::from_millis(200);

/// Result of one read of the real controller state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ProbeOutcome {
    State(BusState),
    /// The driver does not report its state.
    Unsupported,
    /// The read failed (logged by the probe thread).
    Failed,
}

impl ProbeOutcome {
    fn code(self) -> u64 {
        match self {
            Self::Unsupported => 1,
            Self::Failed => 2,
            Self::State(s) => {
                3 + match s {
                    BusState::Unknown => 0,
                    BusState::ErrorActive => 1,
                    BusState::ErrorWarning => 2,
                    BusState::ErrorPassive => 3,
                    BusState::BusOff => 4,
                }
            }
        }
    }

    fn from_code(code: u64) -> Self {
        match code {
            1 => Self::Unsupported,
            2 => Self::Failed,
            4 => Self::State(BusState::ErrorActive),
            5 => Self::State(BusState::ErrorWarning),
            6 => Self::State(BusState::ErrorPassive),
            7 => Self::State(BusState::BusOff),
            _ => Self::State(BusState::Unknown),
        }
    }

    fn same_kind(self, other: Self) -> bool {
        std::mem::discriminant(&self) == std::mem::discriminant(&other)
    }
}

/// How long to wait after a probe before the next one.
fn probe_interval(last: ProbeOutcome, degraded: bool) -> Duration {
    match last {
        ProbeOutcome::Unsupported | ProbeOutcome::Failed => PROBE_RETRY,
        ProbeOutcome::State(s) if degraded || s != BusState::ErrorActive => PROBE_INTERVAL_DEGRADED,
        ProbeOutcome::State(_) => PROBE_INTERVAL_ACTIVE,
    }
}

/// How long after the last read (or the start, before any read) a
/// [`StateProbe`] that published nothing new is considered stuck: three
/// times the longest interval planned after `last`, plus [`PROBE_RETRY`].
fn probe_stale_after(last: Option<ProbeOutcome>) -> Duration {
    let last = last.unwrap_or(ProbeOutcome::State(BusState::ErrorActive));
    probe_interval(last, false) * 3 + PROBE_RETRY
}

#[derive(Debug)]
struct ProbeShared {
    /// Last published probe: `(µs since epoch << 16) | (sequence << 8) |
    /// outcome code`, in one atomic so a reader never sees a torn result.
    /// 0: nothing published yet.
    published: AtomicU64,
    /// The owner's state is not error-active: probe every 100 ms.
    degraded: AtomicBool,
    stop: AtomicBool,
}

/// Reads the real controller state (e.g. netlink `IFLA_CAN_STATE`) on a
/// background thread and publishes it through an atomic, so a slow or
/// blocked read never delays [`send`](super::CanTransport::send) /
/// [`recv`](super::CanTransport::recv): they only call
/// [`apply_to`](Self::apply_to), which reads the atomic.
///
/// Rate as [`BusMonitor::probe_due`]: every [`PROBE_INTERVAL_DEGRADED`] while
/// the state is not error-active, every [`PROBE_INTERVAL_ACTIVE`] otherwise,
/// [`PROBE_RETRY`] after a failed or unsupported read. The first result is
/// logged (info; a failure at warn, once until a read succeeds again). The
/// thread stops when this is dropped; a read stuck in the kernel is left
/// behind after [`PROBE_STOP_TIMEOUT`].
#[derive(Debug)]
pub struct StateProbe {
    shared: Arc<ProbeShared>,
    thread: Option<JoinHandle<()>>,
    epoch: Instant,
    seen: u64,
    name: String,
    /// The thread was found dead or stuck (and the monitor told so); cleared
    /// when it publishes again.
    lost: bool,
}

impl StateProbe {
    /// Start the probe thread for interface `name`; `probe` reads the state
    /// (`Ok(None)`: the driver does not report it).
    pub fn spawn<F>(name: &str, mut probe: F) -> io::Result<Self>
    where
        F: FnMut() -> io::Result<Option<BusState>> + Send + 'static,
    {
        let shared = Arc::new(ProbeShared {
            published: AtomicU64::new(0),
            degraded: AtomicBool::new(false),
            stop: AtomicBool::new(false),
        });
        let epoch = Instant::now();
        let s = shared.clone();
        let label = name.to_owned();
        let thread = std::thread::Builder::new()
            .name("cg-bus-probe".into())
            .spawn(move || probe_loop(&label, &s, epoch, &mut probe))?;
        Ok(Self {
            shared,
            thread: Some(thread),
            epoch,
            seen: 0,
            name: name.to_owned(),
            lost: false,
        })
    }

    /// Apply the last published state to `monitor` (if new) and tell the
    /// thread whether `monitor` is degraded. Never blocks.
    ///
    /// A probe thread that died (e.g. the probe panicked) or published
    /// nothing new for three times its planned interval plus
    /// [`PROBE_RETRY`] (a read stuck in the kernel) counts as a failed read:
    /// the monitor falls back to the error-frame / data-frame heuristics
    /// (warned once, until the thread publishes again).
    pub fn apply_to(&mut self, monitor: &mut BusMonitor, now: Instant) {
        let v = self.shared.published.load(Ordering::Acquire);
        if v != 0 && v != self.seen {
            self.seen = v;
            if self.lost {
                self.lost = false;
                info!("{}: the controller state read works again", self.name);
            }
            let read_at = self.epoch + Duration::from_micros(v >> 16);
            monitor.apply_published_probe(now, read_at, ProbeOutcome::from_code(v & 0xff));
        }
        if !self.lost {
            let dead = self.thread.as_ref().is_none_or(|t| t.is_finished());
            let (last_read, last) = if v == 0 {
                (self.epoch, None)
            } else {
                (
                    self.epoch + Duration::from_micros(v >> 16),
                    Some(ProbeOutcome::from_code(v & 0xff)),
                )
            };
            let age = now.saturating_duration_since(last_read);
            if dead || age > probe_stale_after(last) {
                self.lost = true;
                if dead {
                    warn!(
                        "{}: the controller state read thread died; using error and data frames",
                        self.name
                    );
                } else {
                    warn!(
                        "{}: the controller state read is stuck (last result {age:?} ago); \
                         using error and data frames",
                        self.name
                    );
                }
                monitor.apply_published_probe(now, now, ProbeOutcome::Failed);
            }
        }
        let degraded = monitor.state() != BusState::ErrorActive;
        if self.shared.degraded.swap(degraded, Ordering::Relaxed) != degraded
            && degraded
            && let Some(t) = &self.thread
        {
            // re-plan the next read with the 100 ms interval
            t.thread().unpark();
        }
    }
}

impl Drop for StateProbe {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Release);
        let Some(t) = self.thread.take() else { return };
        t.thread().unpark();
        let deadline = Instant::now() + PROBE_STOP_TIMEOUT;
        while !t.is_finished() && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(1));
        }
        if t.is_finished() {
            let _ = t.join();
        } else {
            warn!(
                "{}: the controller state read is stuck; leaving its thread behind",
                self.name
            );
        }
    }
}

fn probe_loop(
    name: &str,
    shared: &ProbeShared,
    epoch: Instant,
    probe: &mut dyn FnMut() -> io::Result<Option<BusState>>,
) {
    let mut seq: u64 = 0;
    let mut last: Option<(Instant, ProbeOutcome)> = None;
    while !shared.stop.load(Ordering::Acquire) {
        if let Some((at, outcome)) = last {
            let interval = probe_interval(outcome, shared.degraded.load(Ordering::Relaxed));
            let wait = interval.saturating_sub(at.elapsed());
            if !wait.is_zero() {
                // woken early by a state change or by drop
                std::thread::park_timeout(wait);
                continue;
            }
        }
        let read_at = Instant::now();
        let outcome = match probe() {
            Ok(Some(s)) => ProbeOutcome::State(s),
            Ok(None) => ProbeOutcome::Unsupported,
            Err(e) => {
                if last.is_some_and(|(_, o)| o == ProbeOutcome::Failed) {
                    debug!("{name}: reading the CAN controller state failed again: {e}");
                } else {
                    warn!(
                        "{name}: reading the CAN controller state failed: {e}; using error \
                         and data frames, retrying every {PROBE_RETRY:?}"
                    );
                }
                ProbeOutcome::Failed
            }
        };
        let changed_kind = last.is_none_or(|(_, o)| !o.same_kind(outcome));
        match outcome {
            ProbeOutcome::State(s) if changed_kind => {
                info!("{name}: CAN controller state read: {s:?}")
            }
            ProbeOutcome::Unsupported if changed_kind => info!(
                "{name}: the driver does not report the CAN controller state; using error \
                 and data frames"
            ),
            _ => {}
        }
        seq = seq.wrapping_add(1);
        let micros = read_at.saturating_duration_since(epoch).as_micros() as u64;
        let v = (micros << 16) | ((seq & 0xff) << 8) | outcome.code();
        shared.published.store(v, Ordering::Release);
        last = Some((Instant::now(), outcome));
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
    /// received until it is restarted (also reported for a stopped or
    /// sleeping interface).
    BusOff,
}

/// Error and drop counters of a transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct TransportStats {
    /// Received frames dropped because their DLC was not 8.
    pub dropped_frames: u64,
    /// Error frames received.
    pub error_frames: u64,
    /// Transmissions not acknowledged by any node.
    pub ack_errors: u64,
    /// Transmit timeouts reported by the driver.
    pub tx_timeouts: u64,
    /// Transitions into bus-off.
    pub bus_off_events: u64,
    /// Bus-off recoveries (restart frame, data frame received after bus-off,
    /// or a better state read from the controller).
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

    fn ms(t0: Instant, ms: u64) -> Instant {
        t0 + Duration::from_millis(ms)
    }

    // C1: the MCP2515 (mcp251x) with `restart-ms` recovers from bus-off on its
    // own and reports neither CAN_ERR_RESTARTED nor a return to error-active.
    // A data frame received after the bus-off frame proves the controller is
    // back on the bus.
    #[test]
    fn data_frame_after_bus_off_restores_error_active() {
        let t0 = Instant::now();
        let mut m = BusMonitor::new(BusState::ErrorActive);
        m.on_error_frame_at(CAN_ERR_BUSOFF, &NO_DATA, t0);
        assert!(m.is_bus_off());
        m.on_data_frame(ms(t0, 1));
        assert_eq!(m.state(), BusState::ErrorActive);
        let st = m.stats();
        assert_eq!((st.bus_off_events, st.restarts), (1, 1));
    }

    // I1: error-passive/warning (motor unpowered at start-up) must not latch
    // forever: once data frames arrive with no new error frame for the decay
    // period, the controller is considered error-active again.
    #[test]
    fn error_passive_decays_once_data_flows_without_errors() {
        let t0 = Instant::now();
        let mut m = BusMonitor::new(BusState::ErrorActive);
        m.on_error_frame_at(CAN_ERR_CRTL, &crtl(CAN_ERR_CRTL_TX_PASSIVE), t0);
        assert_eq!(m.state(), BusState::ErrorPassive);
        // data too soon after the error frame: still passive
        m.on_data_frame(ms(t0, 100));
        assert_eq!(m.state(), BusState::ErrorPassive);
        // any new error frame restarts the quiet period
        m.on_error_frame_at(CAN_ERR_ACK, &NO_DATA, ms(t0, 200));
        m.on_data_frame(ms(t0, 400));
        assert_eq!(m.state(), BusState::ErrorPassive);
        m.on_data_frame(ms(t0, 200) + ERROR_DECAY);
        assert_eq!(m.state(), BusState::ErrorActive);
        // a warning decays the same way
        m.on_error_frame_at(CAN_ERR_CRTL, &crtl(CAN_ERR_CRTL_RX_WARNING), ms(t0, 1000));
        assert_eq!(m.state(), BusState::ErrorWarning);
        m.on_data_frame(ms(t0, 1000) + ERROR_DECAY);
        assert_eq!(m.state(), BusState::ErrorActive);
    }

    #[test]
    fn the_decay_period_is_configurable() {
        let t0 = Instant::now();
        let mut m = BusMonitor::new(BusState::ErrorActive);
        m.set_error_decay(Duration::from_millis(10));
        m.on_error_frame_at(CAN_ERR_CRTL, &crtl(CAN_ERR_CRTL_TX_PASSIVE), t0);
        m.on_data_frame(ms(t0, 10));
        assert_eq!(m.state(), BusState::ErrorActive);
    }

    // C1/I1: the real controller state (netlink) is polled, rate-limited:
    // every 100 ms while not error-active, every second otherwise.
    #[test]
    fn probe_is_authoritative_and_rate_limited() {
        let t0 = Instant::now();
        let mut m = BusMonitor::new(BusState::ErrorActive);
        let mut calls = 0;
        let mut probe = |m: &mut BusMonitor, at: Instant, s: BusState| {
            m.poll_probe(at, || {
                calls += 1;
                Ok(Some(s))
            })
        };
        probe(&mut m, t0, BusState::ErrorActive); // first: due at once
        probe(&mut m, ms(t0, 500), BusState::BusOff); // not due (1 s while active)
        assert_eq!(m.state(), BusState::ErrorActive);
        m.on_error_frame_at(CAN_ERR_BUSOFF, &NO_DATA, ms(t0, 600));
        // latched: the next probe is due 100 ms after the last one... which was
        // at t0, so it is due now; the controller already restarted
        probe(&mut m, ms(t0, 601), BusState::ErrorActive);
        assert_eq!(m.state(), BusState::ErrorActive);
        m.on_error_frame_at(CAN_ERR_CRTL, &crtl(CAN_ERR_CRTL_TX_PASSIVE), ms(t0, 700));
        probe(&mut m, ms(t0, 702), BusState::ErrorPassive); // < 1 s since the last probe? no: latched → 100 ms
        probe(&mut m, ms(t0, 750), BusState::ErrorActive); // < 100 ms: not polled
        assert_eq!(m.state(), BusState::ErrorPassive);
        // with a working probe, data frames do not decay error-passive
        m.on_data_frame(ms(t0, 702) + ERROR_DECAY * 4);
        assert_eq!(m.state(), BusState::ErrorPassive);
        probe(&mut m, ms(t0, 802), BusState::ErrorActive);
        assert_eq!(m.state(), BusState::ErrorActive);
        drop(probe);
        assert_eq!(calls, 4);
    }

    // C1: without netlink (error, or a driver that reports no state) the
    // monitor falls back to the data-frame heuristic and retries later.
    #[test]
    fn failing_probe_falls_back_to_data_frames() {
        let t0 = Instant::now();
        let mut m = BusMonitor::new(BusState::ErrorActive);
        let mut calls = 0;
        m.on_error_frame_at(CAN_ERR_CRTL, &crtl(CAN_ERR_CRTL_TX_PASSIVE), t0);
        m.poll_probe(ms(t0, 1), || {
            calls += 1;
            Err(io::Error::from(io::ErrorKind::PermissionDenied))
        });
        m.poll_probe(ms(t0, 200), || {
            calls += 1;
            Ok(None)
        });
        assert_eq!(calls, 1, "retried before PROBE_RETRY");
        m.on_data_frame(t0 + ERROR_DECAY);
        assert_eq!(m.state(), BusState::ErrorActive);
        m.poll_probe(ms(t0, 1) + PROBE_RETRY, || {
            calls += 1;
            Ok(None)
        });
        assert_eq!(calls, 2);
    }

    #[test]
    fn probe_reporting_a_stopped_interface_is_bus_off() {
        let t0 = Instant::now();
        let mut m = BusMonitor::new(BusState::ErrorActive);
        m.on_probe(t0, Ok(Some(BusState::BusOff)));
        assert!(m.is_bus_off());
        assert_eq!(m.stats().bus_off_events, 1);
        m.on_probe(ms(t0, 100), Ok(Some(BusState::ErrorActive)));
        assert_eq!(m.stats().restarts, 1);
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

    /// Call `apply_to` like `send`/`recv` do, on another thread, and report
    /// whether it returned within `limit` (a blocked call is released by the
    /// caller later, so the test never hangs).
    fn apply_returns_within(
        mut p: StateProbe,
        mut m: BusMonitor,
        limit: Duration,
    ) -> Option<(StateProbe, BusMonitor, Duration)> {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let t = Instant::now();
            p.apply_to(&mut m, Instant::now());
            let _ = tx.send((p, m, t.elapsed()));
        });
        rx.recv_timeout(limit).ok()
    }

    // I-A: the netlink read (RTM_GETLINK, under the kernel's RTNL lock, no
    // timeout) must never run inside send()/recv(): a probe that blocks must
    // not delay them.
    #[test]
    fn a_blocking_probe_never_delays_send_or_recv() {
        let (release, blocked) = std::sync::mpsc::channel::<()>();
        let blocked = std::sync::Mutex::new(blocked);
        let p = StateProbe::spawn("test", move || {
            let _ = blocked.lock().unwrap().recv(); // blocks until released
            Ok(Some(BusState::ErrorActive))
        })
        .unwrap();
        let m = BusMonitor::new(BusState::ErrorActive);
        let r = apply_returns_within(p, m, Duration::from_millis(500));
        let _ = release.send(()); // unblock the probe (stub: the blocked apply)
        let (_p, m, took) = r.expect("apply_to blocked on the probe");
        assert!(took < Duration::from_millis(50), "{took:?}");
        assert_eq!(m.state(), BusState::ErrorActive);
    }

    fn wait_for(mut cond: impl FnMut() -> bool) -> bool {
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(2) {
            if cond() {
                return true;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        false
    }

    // I-A: the state read in the background is published and used.
    #[test]
    fn the_published_probe_state_is_applied() {
        let mut p = StateProbe::spawn("test", || Ok(Some(BusState::ErrorPassive))).unwrap();
        let mut m = BusMonitor::new(BusState::ErrorActive);
        assert!(wait_for(|| {
            p.apply_to(&mut m, Instant::now());
            m.state() == BusState::ErrorPassive
        }));
        // authoritative: data frames do not decay it
        m.on_data_frame(Instant::now() + ERROR_DECAY * 4);
        assert_eq!(m.state(), BusState::ErrorPassive);
    }

    // I-A: rate as before: 1 s while error-active, 100 ms once an error frame
    // made the state degraded (the probe thread is woken up).
    #[test]
    fn the_probe_thread_keeps_the_rate_and_speeds_up_when_degraded() {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicU32, Ordering};
        let calls = Arc::new(AtomicU32::new(0));
        let c = calls.clone();
        let mut p = StateProbe::spawn("test", move || {
            c.fetch_add(1, Ordering::SeqCst);
            Ok(Some(BusState::ErrorActive))
        })
        .unwrap();
        let mut m = BusMonitor::new(BusState::ErrorActive);
        assert!(wait_for(|| calls.load(Ordering::SeqCst) == 1));
        std::thread::sleep(Duration::from_millis(300));
        p.apply_to(&mut m, Instant::now());
        assert_eq!(calls.load(Ordering::SeqCst), 1, "probed again within 1 s");
        m.on_error_frame(CAN_ERR_BUSOFF, &NO_DATA);
        p.apply_to(&mut m, Instant::now()); // publishes the degraded hint
        assert!(wait_for(|| calls.load(Ordering::SeqCst) >= 2));
        assert!(wait_for(|| {
            p.apply_to(&mut m, Instant::now());
            m.state() == BusState::ErrorActive
        }));
    }

    // I-A: a state read before a later error frame is stale and ignored.
    #[test]
    fn a_published_state_older_than_an_error_frame_is_ignored() {
        let t0 = Instant::now();
        let mut m = BusMonitor::new(BusState::ErrorActive);
        m.on_error_frame_at(CAN_ERR_BUSOFF, &NO_DATA, ms(t0, 10));
        let active = ProbeOutcome::State(BusState::ErrorActive);
        m.apply_published_probe(ms(t0, 11), ms(t0, 9), active);
        assert!(m.is_bus_off());
        m.apply_published_probe(ms(t0, 12), ms(t0, 11), active);
        assert_eq!(m.state(), BusState::ErrorActive);
    }

    // I-A: the thread (and the probe it owns) stops when the owner drops it.
    #[test]
    fn the_probe_thread_stops_on_drop() {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicU32, Ordering};
        let calls = Arc::new(AtomicU32::new(0));
        let c = calls.clone();
        let p = StateProbe::spawn("test", move || {
            c.fetch_add(1, Ordering::SeqCst);
            Ok(None)
        })
        .unwrap();
        assert!(wait_for(|| calls.load(Ordering::SeqCst) == 1));
        let t = Instant::now();
        drop(p);
        assert!(
            t.elapsed() < Duration::from_millis(500),
            "drop waited for the 5 s retry"
        );
        assert_eq!(Arc::strong_count(&calls), 1, "the probe was not dropped");
    }

    /// A monitor made error-passive by a working probe `p` (authoritative:
    /// data frames do not decay it).
    fn passive_from_probe(p: &mut StateProbe) -> BusMonitor {
        let mut m = BusMonitor::new(BusState::ErrorActive);
        assert!(wait_for(|| {
            p.apply_to(&mut m, Instant::now());
            m.state() == BusState::ErrorPassive
        }));
        assert!(m.probe_ok);
        m
    }

    // A probe thread that died (the probe panicked) is a failed read: data
    // frames decay error-passive again.
    #[test]
    fn a_dead_probe_thread_counts_as_a_failed_read() {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicU32, Ordering};
        let calls = Arc::new(AtomicU32::new(0));
        let c = calls.clone();
        let mut p = StateProbe::spawn("test", move || {
            if c.fetch_add(1, Ordering::SeqCst) == 0 {
                Ok(Some(BusState::ErrorPassive))
            } else {
                panic!("probe panicked (expected by the test)")
            }
        })
        .unwrap();
        let mut m = passive_from_probe(&mut p);
        assert!(wait_for(|| p.thread.as_ref().unwrap().is_finished()));
        let now = Instant::now();
        p.apply_to(&mut m, now);
        assert!(!m.probe_ok, "a dead probe thread still counts as working");
        m.on_data_frame(now); // no error frame was seen: decays at once
        assert_eq!(m.state(), BusState::ErrorActive);
    }

    // A probe stuck in a read (publishes nothing for 3 intervals + the retry
    // period) is a failed read; it counts again once it publishes.
    #[test]
    fn a_stuck_probe_counts_as_a_failed_read_until_it_publishes_again() {
        use std::sync::atomic::{AtomicU32, Ordering};
        let (release, blocked) = std::sync::mpsc::channel::<()>();
        let blocked = std::sync::Mutex::new(blocked);
        let calls = AtomicU32::new(0);
        let mut p = StateProbe::spawn("test", move || {
            if calls.fetch_add(1, Ordering::SeqCst) > 0 {
                let _ = blocked.lock().unwrap().recv(); // stuck until released
            }
            Ok(Some(BusState::ErrorPassive))
        })
        .unwrap();
        let mut m = passive_from_probe(&mut p);
        let t0 = Instant::now();
        // a read in progress is not stuck yet
        p.apply_to(&mut m, t0 + PROBE_INTERVAL_DEGRADED * 2);
        assert!(m.probe_ok);
        let late = t0 + PROBE_INTERVAL_DEGRADED * 3 + PROBE_RETRY + Duration::from_millis(10);
        p.apply_to(&mut m, late);
        assert!(!m.probe_ok, "a stuck probe still counts as working");
        // (no error frame was seen: any data frame decays the state)
        m.on_data_frame(Instant::now());
        assert_eq!(m.state(), BusState::ErrorActive);
        // published again: authoritative again
        let _ = release.send(());
        assert!(wait_for(|| {
            p.apply_to(&mut m, Instant::now());
            m.state() == BusState::ErrorPassive
        }));
        assert!(m.probe_ok);
    }

    #[test]
    fn probe_stale_after_is_three_intervals_plus_the_retry_period() {
        let active = Some(ProbeOutcome::State(BusState::ErrorActive));
        let passive = Some(ProbeOutcome::State(BusState::ErrorPassive));
        assert_eq!(
            probe_stale_after(active),
            PROBE_INTERVAL_ACTIVE * 3 + PROBE_RETRY
        );
        assert_eq!(
            probe_stale_after(None),
            PROBE_INTERVAL_ACTIVE * 3 + PROBE_RETRY
        );
        assert_eq!(
            probe_stale_after(passive),
            PROBE_INTERVAL_DEGRADED * 3 + PROBE_RETRY
        );
        assert_eq!(
            probe_stale_after(Some(ProbeOutcome::Failed)),
            PROBE_RETRY * 4
        );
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
