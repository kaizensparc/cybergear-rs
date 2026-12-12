//! In-memory transport that records sent frames and replays scripted replies.
//!
//! Clones of a [`MockTransport`] share the same state, so a test can keep a
//! handle while the transport itself is moved into a
//! [`Controller`](crate::controller::Controller).
//!
//! ```
//! use cybergear_rs::transport::{CanTransport, mock::MockTransport};
//! use std::time::Duration;
//!
//! let handle = MockTransport::new();
//! let mut bus = handle.clone();
//! handle.reply_on_send(0x0300_017F, [(0x0280_7F01, [0; 8])]);
//! bus.send(0x0300_017F, &[0; 8]).unwrap();
//! assert_eq!(handle.sent().len(), 1);
//! assert_eq!(bus.recv(Duration::ZERO).unwrap(), Some((0x0280_7F01, [0; 8])));
//! ```

use super::{BusMonitor, BusState, CanTransport, TransportError, TransportStats, full_frame_data};
use crate::proto::{CanFrame, EXTENDED_ID_MASK};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// A raw `(id, data)` CAN frame.
pub type RawFrame = (u32, [u8; 8]);

#[derive(Debug, Clone)]
struct ReplyRule {
    id: u32,
    mask: u32,
    replies: Vec<RawFrame>,
    repeat: bool,
    delay: Duration,
}

#[derive(Debug, Clone)]
struct RxEntry {
    id: u32,
    data: Vec<u8>,
    /// Not delivered before this instant (`None` = immediately).
    due: Option<Instant>,
    /// A SocketCAN error frame (`id` = its error class bits).
    error: bool,
}

/// Computes replies from each sent frame (see [`MockTransport::set_responder`]).
pub type Responder = Box<dyn FnMut(u32, &[u8; 8]) -> Vec<RawFrame> + Send>;

struct MockState {
    sent: Vec<RawFrame>,
    rx: VecDeque<RxEntry>,
    rules: Vec<ReplyRule>,
    send_errors: VecDeque<TransportError>,
    recv_errors: VecDeque<TransportError>,
    blocking: bool,
    /// Controller state, driven like the SocketCAN transport's.
    monitor: BusMonitor,
    /// Simulated netlink state read (`None`: unavailable).
    probed: Option<BusState>,
    responder: Option<Responder>,
}

impl Default for MockState {
    fn default() -> Self {
        Self {
            sent: Vec::new(),
            rx: VecDeque::new(),
            rules: Vec::new(),
            send_errors: VecDeque::new(),
            recv_errors: VecDeque::new(),
            blocking: false,
            monitor: BusMonitor::new(BusState::ErrorActive),
            probed: None,
            responder: None,
        }
    }
}

impl std::fmt::Debug for MockState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MockState")
            .field("sent", &self.sent)
            .field("rx", &self.rx)
            .field("rules", &self.rules)
            .field("monitor", &self.monitor)
            .field("probed", &self.probed)
            .field("responder", &self.responder.is_some())
            .finish_non_exhaustive()
    }
}

impl MockState {
    /// Pop the first frame that is due (frames keep their queue order; a
    /// delayed frame does not hold back frames queued after it).
    fn pop_due(&mut self, now: Instant) -> Option<RxEntry> {
        let pos = self
            .rx
            .iter()
            .position(|e| e.due.is_none_or(|d| d <= now))?;
        self.rx.remove(pos)
    }

    fn next_due(&self) -> Option<Instant> {
        self.rx.iter().filter_map(|e| e.due).min()
    }

    /// The simulated netlink read, as the SocketCAN transport does it.
    fn probe(&mut self, now: Instant) {
        if let Some(s) = self.probed {
            self.monitor.poll_probe(now, || Ok(Some(s)));
        }
    }
}

/// Scriptable in-memory [`CanTransport`].
///
/// `recv` returns queued frames at once. It only sleeps while a *delayed*
/// frame is pending (up to the timeout), or for the whole timeout in
/// [blocking mode](Self::set_blocking_recv).
#[derive(Debug, Clone, Default)]
pub struct MockTransport {
    state: Arc<Mutex<MockState>>,
}

impl MockTransport {
    pub fn new() -> Self {
        Self::default()
    }

    fn lock(&self) -> MutexGuard<'_, MockState> {
        // A poisoned mutex only means another test thread panicked; the data is still usable.
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Queue a frame to be returned by `recv`.
    pub fn push_rx(&self, id: u32, data: [u8; 8]) {
        self.push_rx_raw(id, &data);
    }

    /// Queue a frame with an arbitrary payload length. Frames whose DLC is not
    /// 8 are dropped by `recv` and counted, like the real transports do.
    pub fn push_rx_raw(&self, id: u32, data: &[u8]) {
        self.lock().rx.push_back(RxEntry {
            id,
            data: data.to_vec(),
            due: None,
            error: false,
        });
    }

    /// Queue a frame ahead of everything already queued (reordering).
    pub fn push_rx_front(&self, id: u32, data: [u8; 8]) {
        self.lock().rx.push_front(RxEntry {
            id,
            data: data.to_vec(),
            due: None,
            error: false,
        });
    }

    /// Queue a frame that only becomes receivable after `delay`.
    pub fn push_rx_after(&self, id: u32, data: [u8; 8], delay: Duration) {
        self.lock().rx.push_back(RxEntry {
            id,
            data: data.to_vec(),
            due: Some(super::deadline_after(delay)),
            error: false,
        });
    }

    /// Queue a protocol frame to be returned by `recv`.
    pub fn push_rx_frame(&self, frame: CanFrame) {
        self.push_rx(frame.id(), frame.data);
    }

    /// When a frame with exactly `id` is sent, queue `replies` (once).
    pub fn reply_on_send(&self, id: u32, replies: impl IntoIterator<Item = RawFrame>) {
        self.reply_on_send_matching(id, EXTENDED_ID_MASK, replies, false);
    }

    /// Like [`reply_on_send`](Self::reply_on_send), but the replies only become
    /// receivable `delay` after the matching send.
    pub fn reply_on_send_after(
        &self,
        id: u32,
        replies: impl IntoIterator<Item = RawFrame>,
        delay: Duration,
    ) {
        self.push_rule(id, EXTENDED_ID_MASK, replies, false, delay);
    }

    /// When a frame with `sent_id & mask == id & mask` is sent, queue `replies`.
    /// With `repeat == false` the rule is removed after its first match.
    /// Rules are evaluated in insertion order; only the first match fires.
    pub fn reply_on_send_matching(
        &self,
        id: u32,
        mask: u32,
        replies: impl IntoIterator<Item = RawFrame>,
        repeat: bool,
    ) {
        self.push_rule(id, mask, replies, repeat, Duration::ZERO);
    }

    fn push_rule(
        &self,
        id: u32,
        mask: u32,
        replies: impl IntoIterator<Item = RawFrame>,
        repeat: bool,
        delay: Duration,
    ) {
        self.lock().rules.push(ReplyRule {
            id,
            mask,
            replies: replies.into_iter().collect(),
            repeat,
            delay,
        });
    }

    /// Answer every successfully sent frame with the frames `responder`
    /// returns (queued immediately, after the replies of a matching rule).
    /// Useful to simulate a motor, e.g. answer a type-17 read with the value
    /// last written by type 18.
    pub fn set_responder(
        &self,
        responder: impl FnMut(u32, &[u8; 8]) -> Vec<RawFrame> + Send + 'static,
    ) {
        self.lock().responder = Some(Box::new(responder));
    }

    /// Remove the responder.
    pub fn clear_responder(&self) {
        self.lock().responder = None;
    }

    /// Remove every reply rule.
    pub fn clear_reply_rules(&self) {
        self.lock().rules.clear();
    }

    /// Make the next `send` fail with `err` (the frame is not recorded).
    pub fn fail_next_send(&self, err: TransportError) {
        self.lock().send_errors.push_back(err);
    }

    /// Make the next `recv` fail with `err`.
    pub fn fail_next_recv(&self, err: TransportError) {
        self.lock().recv_errors.push_back(err);
    }

    /// In blocking mode `recv` waits for its whole timeout when nothing is
    /// due, like a real bus (default: off, `recv` returns at once).
    pub fn set_blocking_recv(&self, blocking: bool) {
        self.lock().blocking = blocking;
    }

    /// Set the controller state directly (counted like a real change). Like
    /// on SocketCAN, the state never blocks `send`/`recv`; it changes with
    /// error frames ([`push_rx_error`](Self::push_rx_error)), received data
    /// frames and the simulated netlink read
    /// ([`set_probed_state`](Self::set_probed_state)). See
    /// [`BusMonitor`](super::BusMonitor) for the rules.
    pub fn set_bus_state(&self, state: BusState) {
        self.lock().monitor.set_state(state, Instant::now());
    }

    /// Queue a SocketCAN error frame (`class` = error bits of the CAN id,
    /// `data` = payload, e.g. the controller status in `data[1]`). `recv`
    /// processes it like the SocketCAN transport: it updates the bus state
    /// and fails with [`TransportError::BusOff`] when it starts a bus-off.
    pub fn push_rx_error(&self, class: u32, data: [u8; 8]) {
        self.lock().rx.push_back(RxEntry {
            id: class,
            data: data.to_vec(),
            due: None,
            error: true,
        });
    }

    /// Quiet period before data frames end error-passive / error-warning
    /// (default [`ERROR_DECAY`](super::bus::ERROR_DECAY)).
    pub fn set_error_decay(&self, decay: Duration) {
        self.lock().monitor.set_error_decay(decay);
    }

    /// Simulate the SocketCAN transport's netlink read of the controller
    /// state (`None`: unavailable, the default). Polled on `send`/`recv`
    /// with the same rate limit.
    pub fn set_probed_state(&self, state: Option<BusState>) {
        self.lock().probed = state;
    }

    /// Frames sent so far.
    pub fn sent(&self) -> Vec<RawFrame> {
        self.lock().sent.clone()
    }

    /// Frames sent so far, decoded as [`CanFrame`]s.
    pub fn sent_frames(&self) -> Vec<CanFrame> {
        self.lock()
            .sent
            .iter()
            .map(|(id, data)| CanFrame::from_id(*id, *data))
            .collect()
    }

    /// Return and clear the sent frames.
    pub fn take_sent(&self) -> Vec<RawFrame> {
        std::mem::take(&mut self.lock().sent)
    }

    /// Number of frames waiting to be received (including delayed ones).
    pub fn pending_rx(&self) -> usize {
        self.lock().rx.len()
    }
}

impl CanTransport for MockTransport {
    fn send(&mut self, id: u32, data: &[u8; 8]) -> Result<(), TransportError> {
        let mut state = self.lock();
        if let Some(err) = state.send_errors.pop_front() {
            return Err(err);
        }
        state.probe(Instant::now());
        if id & !EXTENDED_ID_MASK != 0 {
            return Err(TransportError::InvalidId(id));
        }
        state.sent.push((id, *data));

        if let Some(pos) = state
            .rules
            .iter()
            .position(|r| id & r.mask == r.id & r.mask)
        {
            let rule = if state.rules[pos].repeat {
                state.rules[pos].clone()
            } else {
                state.rules.remove(pos)
            };
            let due = (!rule.delay.is_zero()).then(|| super::deadline_after(rule.delay));
            state
                .rx
                .extend(rule.replies.into_iter().map(|(id, data)| RxEntry {
                    id,
                    data: data.to_vec(),
                    due,
                    error: false,
                }));
        }
        let replies = state
            .responder
            .as_mut()
            .map(|r| r(id, data))
            .unwrap_or_default();
        state
            .rx
            .extend(replies.into_iter().map(|(id, data)| RxEntry {
                id,
                data: data.to_vec(),
                due: None,
                error: false,
            }));
        Ok(())
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<RawFrame>, TransportError> {
        let deadline = super::deadline_after(timeout);
        loop {
            let sleep_until = {
                let mut state = self.lock();
                if let Some(err) = state.recv_errors.pop_front() {
                    return Err(err);
                }
                let now = Instant::now();
                state.probe(now);
                while let Some(e) = state.pop_due(now) {
                    if e.error {
                        let was_bus_off = state.monitor.is_bus_off();
                        let s = state.monitor.on_error_frame_at(e.id, &e.data, now);
                        if s == BusState::BusOff && !was_bus_off {
                            return Err(TransportError::BusOff);
                        }
                        continue;
                    }
                    state.monitor.on_data_frame(now);
                    match full_frame_data(&e.data) {
                        Some(data) => return Ok(Some((e.id, data))),
                        None => state.monitor.note_dropped_frame(),
                    }
                }
                if now >= deadline {
                    return Ok(None);
                }
                match state.next_due() {
                    Some(due) => due.min(deadline),
                    None if state.blocking => deadline,
                    None => return Ok(None),
                }
            };
            let now = Instant::now();
            if sleep_until > now {
                std::thread::sleep(sleep_until - now);
            }
        }
    }

    fn bus_state(&self) -> BusState {
        self.lock().monitor.state()
    }

    fn stats(&self) -> TransportStats {
        self.lock().monitor.stats()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transport::BusState;
    use std::time::Duration;

    const T0: Duration = Duration::ZERO;

    #[test]
    fn records_sent_frames_in_order() {
        let mut mock = MockTransport::new();
        mock.send(0x0300_017F, &[1; 8]).unwrap();
        mock.send(0x0400_017F, &[2; 8]).unwrap();
        assert_eq!(
            mock.sent(),
            vec![(0x0300_017F, [1; 8]), (0x0400_017F, [2; 8])]
        );
        assert_eq!(mock.take_sent().len(), 2);
        assert!(mock.sent().is_empty());
    }

    #[test]
    fn rejects_ids_wider_than_29_bits() {
        let mut mock = MockTransport::new();
        let err = mock.send(0x2000_0000, &[0; 8]).unwrap_err();
        assert!(matches!(err, TransportError::InvalidId(0x2000_0000)));
        assert!(mock.sent().is_empty());
    }

    #[test]
    fn recv_returns_queued_frames_then_none() {
        let mut mock = MockTransport::new();
        mock.push_rx(1, [1; 8]);
        mock.push_rx(2, [2; 8]);
        assert_eq!(mock.pending_rx(), 2);
        assert_eq!(mock.recv(T0).unwrap(), Some((1, [1; 8])));
        assert_eq!(mock.recv(T0).unwrap(), Some((2, [2; 8])));
        assert_eq!(mock.recv(Duration::from_secs(5)).unwrap(), None);
    }

    #[test]
    fn one_shot_reply_is_queued_on_matching_send() {
        let mut mock = MockTransport::new();
        mock.reply_on_send(0x10, [(0x20, [9; 8])]);
        mock.send(0x11, &[0; 8]).unwrap();
        assert_eq!(mock.pending_rx(), 0);
        mock.send(0x10, &[0; 8]).unwrap();
        assert_eq!(mock.recv(T0).unwrap(), Some((0x20, [9; 8])));
        mock.send(0x10, &[0; 8]).unwrap();
        assert_eq!(mock.recv(T0).unwrap(), None);
    }

    #[test]
    fn masked_repeating_reply_matches_every_send() {
        let mut mock = MockTransport::new();
        // match any communication type 1 frame to motor 0x7F
        mock.reply_on_send_matching(0x0100_007F, 0x1F00_00FF, [(0x20, [1; 8])], true);
        mock.send(0x0112_347F, &[0; 8]).unwrap();
        mock.send(0x01AB_CD7F, &[0; 8]).unwrap();
        mock.send(0x01AB_CD7E, &[0; 8]).unwrap();
        assert_eq!(mock.pending_rx(), 2);
    }

    #[test]
    fn clones_share_state() {
        let mock = MockTransport::new();
        let mut boxed: Box<dyn CanTransport> = Box::new(mock.clone());
        boxed.send(0x42, &[0; 8]).unwrap();
        mock.push_rx(0x43, [0; 8]);
        assert_eq!(mock.sent(), vec![(0x42, [0; 8])]);
        assert_eq!(boxed.recv(T0).unwrap(), Some((0x43, [0; 8])));
    }

    #[test]
    fn delayed_frame_is_delivered_only_after_its_delay() {
        let mut mock = MockTransport::new();
        mock.push_rx_after(7, [7; 8], Duration::from_millis(300));
        assert_eq!(mock.pending_rx(), 1);
        // not ready yet, and a zero timeout never blocks
        assert_eq!(mock.recv(T0).unwrap(), None);
        // a short timeout expires before the frame is due
        let t = std::time::Instant::now();
        assert_eq!(mock.recv(Duration::from_millis(5)).unwrap(), None);
        assert!(
            t.elapsed() >= Duration::from_millis(5),
            "timeout not honoured: {:?}",
            t.elapsed()
        );
        // a long enough timeout waits for it
        assert_eq!(
            mock.recv(Duration::from_secs(5)).unwrap(),
            Some((7, [7; 8]))
        );
    }

    #[test]
    fn delayed_reply_on_send() {
        let mut mock = MockTransport::new();
        mock.reply_on_send_after(0x10, [(0x20, [1; 8])], Duration::from_millis(20));
        mock.send(0x10, &[0; 8]).unwrap();
        assert_eq!(mock.recv(T0).unwrap(), None);
        assert_eq!(
            mock.recv(Duration::from_millis(200)).unwrap(),
            Some((0x20, [1; 8]))
        );
    }

    #[test]
    fn blocking_mode_waits_for_the_full_timeout() {
        let mut mock = MockTransport::new();
        mock.set_blocking_recv(true);
        let t = std::time::Instant::now();
        assert_eq!(mock.recv(Duration::from_millis(10)).unwrap(), None);
        assert!(t.elapsed() >= Duration::from_millis(10));
    }

    #[test]
    fn push_front_reorders_frames() {
        let mut mock = MockTransport::new();
        mock.push_rx(1, [1; 8]);
        mock.push_rx_front(2, [2; 8]);
        assert_eq!(mock.recv(T0).unwrap(), Some((2, [2; 8])));
        assert_eq!(mock.recv(T0).unwrap(), Some((1, [1; 8])));
    }

    #[test]
    fn short_frames_are_dropped_and_counted() {
        let mut mock = MockTransport::new();
        mock.push_rx_raw(1, &[1, 2, 3]);
        mock.push_rx_raw(2, &[2; 8]);
        assert_eq!(mock.recv(T0).unwrap(), Some((2, [2; 8])));
        assert_eq!(mock.recv(T0).unwrap(), None);
        assert_eq!(mock.stats().dropped_frames, 1);
    }

    // C1: the cached bus state never refuses a send: the frame reaches the
    // transport (on SocketCAN the kernel's write fails if the controller
    // really is still bus-off).
    #[test]
    fn a_latched_bus_off_does_not_block_sends() {
        let mut mock = MockTransport::new();
        assert_eq!(mock.bus_state(), BusState::ErrorActive);
        mock.set_bus_state(BusState::BusOff);
        assert!(mock.send(1, &[0; 8]).is_ok());
        assert_eq!(mock.sent(), vec![(1, [0; 8])]);
        assert_eq!(mock.bus_state(), BusState::BusOff);
        // a received data frame ends it (the controller is back on the bus)
        mock.push_rx(2, [2; 8]);
        assert_eq!(mock.recv(T0).unwrap(), Some((2, [2; 8])));
        assert_eq!(mock.bus_state(), BusState::ErrorActive);
    }

    // C1: the MCP2515 sequence: a bus-off error frame (reported once by
    // `recv`), no restart frame, then data frames.
    #[test]
    fn error_frames_drive_the_bus_state_like_socketcan() {
        use crate::transport::bus::{CAN_ERR_BUSOFF, CAN_ERR_CRTL, CAN_ERR_CRTL_TX_PASSIVE};
        let mut mock = MockTransport::new();
        mock.push_rx_error(CAN_ERR_BUSOFF, [0; 8]);
        mock.push_rx(1, [1; 8]);
        assert!(matches!(mock.recv(T0), Err(TransportError::BusOff)));
        assert_eq!(mock.bus_state(), BusState::BusOff);
        assert_eq!(mock.recv(T0).unwrap(), Some((1, [1; 8])));
        assert_eq!(mock.bus_state(), BusState::ErrorActive);
        let st = mock.stats();
        assert_eq!((st.bus_off_events, st.restarts, st.error_frames), (1, 1, 1));
        // error-passive is not an error from recv; it decays once data flows
        mock.set_error_decay(Duration::from_millis(20));
        mock.push_rx_error(CAN_ERR_CRTL, [0, CAN_ERR_CRTL_TX_PASSIVE, 0, 0, 0, 0, 0, 0]);
        assert_eq!(mock.recv(T0).unwrap(), None);
        assert_eq!(mock.bus_state(), BusState::ErrorPassive);
        mock.push_rx(1, [1; 8]);
        mock.recv(T0).unwrap();
        assert_eq!(mock.bus_state(), BusState::ErrorPassive);
        std::thread::sleep(Duration::from_millis(25));
        mock.push_rx(1, [1; 8]);
        mock.recv(T0).unwrap();
        assert_eq!(mock.bus_state(), BusState::ErrorActive);
    }

    // The netlink probe of the SocketCAN transport, simulated.
    #[test]
    fn a_probed_state_is_authoritative() {
        let mut mock = MockTransport::new();
        mock.set_bus_state(BusState::BusOff);
        mock.set_probed_state(Some(BusState::ErrorActive));
        mock.recv(T0).unwrap();
        assert_eq!(mock.bus_state(), BusState::ErrorActive);
    }

    #[test]
    fn responder_answers_every_send_from_its_payload() {
        let mut mock = MockTransport::new();
        // echo the payload back with id + 1
        mock.set_responder(|id, data| vec![(id + 1, *data)]);
        mock.send(0x10, &[3; 8]).unwrap();
        mock.send(0x20, &[4; 8]).unwrap();
        assert_eq!(mock.recv(T0).unwrap(), Some((0x11, [3; 8])));
        assert_eq!(mock.recv(T0).unwrap(), Some((0x21, [4; 8])));
        mock.clear_responder();
        mock.send(0x30, &[5; 8]).unwrap();
        assert_eq!(mock.recv(T0).unwrap(), None);
    }

    #[test]
    fn injected_errors_are_returned_once() {
        let mut mock = MockTransport::new();
        mock.fail_next_send(TransportError::TxQueueFull);
        mock.fail_next_recv(TransportError::BusOff);
        assert!(matches!(
            mock.send(1, &[0; 8]),
            Err(TransportError::TxQueueFull)
        ));
        assert!(mock.send(1, &[0; 8]).is_ok());
        assert!(matches!(mock.recv(T0), Err(TransportError::BusOff)));
        assert!(matches!(mock.recv(T0), Ok(None)));
    }
}
