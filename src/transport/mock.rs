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

use super::{BusState, CanTransport, TransportError, TransportStats, full_frame_data};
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
}

/// Computes replies from each sent frame (see [`MockTransport::set_responder`]).
pub type Responder = Box<dyn FnMut(u32, &[u8; 8]) -> Vec<RawFrame> + Send>;

#[derive(Default)]
struct MockState {
    sent: Vec<RawFrame>,
    rx: VecDeque<RxEntry>,
    rules: Vec<ReplyRule>,
    send_errors: VecDeque<TransportError>,
    recv_errors: VecDeque<TransportError>,
    blocking: bool,
    /// `None` = error-active (the default).
    bus_state: Option<BusState>,
    stats: TransportStats,
    responder: Option<Responder>,
}

impl std::fmt::Debug for MockState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MockState")
            .field("sent", &self.sent)
            .field("rx", &self.rx)
            .field("rules", &self.rules)
            .field("bus_state", &self.bus_state)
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

    fn bus_state(&self) -> BusState {
        self.bus_state.unwrap_or(BusState::ErrorActive)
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
        });
    }

    /// Queue a frame ahead of everything already queued (reordering).
    pub fn push_rx_front(&self, id: u32, data: [u8; 8]) {
        self.lock().rx.push_front(RxEntry {
            id,
            data: data.to_vec(),
            due: None,
        });
    }

    /// Queue a frame that only becomes receivable after `delay`.
    pub fn push_rx_after(&self, id: u32, data: [u8; 8], delay: Duration) {
        self.lock().rx.push_back(RxEntry {
            id,
            data: data.to_vec(),
            due: Some(super::deadline_after(delay)),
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

    /// Simulate a controller state change. [`BusState::BusOff`] is sticky:
    /// every `send`/`recv` fails with [`TransportError::BusOff`] until the
    /// state is set to something else (the controller restarted).
    pub fn set_bus_state(&self, state: BusState) {
        let mut s = self.lock();
        if state == BusState::BusOff && s.bus_state() != BusState::BusOff {
            s.stats.bus_off_events += 1;
        }
        s.bus_state = Some(state);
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
        if state.bus_state() == BusState::BusOff {
            return Err(TransportError::BusOff);
        }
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
                if state.bus_state() == BusState::BusOff {
                    return Err(TransportError::BusOff);
                }
                let now = Instant::now();
                while let Some(e) = state.pop_due(now) {
                    match full_frame_data(&e.data) {
                        Some(data) => return Ok(Some((e.id, data))),
                        None => state.stats.dropped_frames += 1,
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
        self.lock().bus_state()
    }

    fn stats(&self) -> TransportStats {
        self.lock().stats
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

    #[test]
    fn injected_bus_off_is_sticky_until_recovered() {
        let mut mock = MockTransport::new();
        assert_eq!(mock.bus_state(), BusState::ErrorActive);
        mock.set_bus_state(BusState::BusOff);
        mock.push_rx(1, [1; 8]);
        for _ in 0..3 {
            assert!(matches!(mock.recv(T0), Err(TransportError::BusOff)));
            assert!(matches!(mock.send(1, &[0; 8]), Err(TransportError::BusOff)));
        }
        assert!(mock.sent().is_empty());
        mock.set_bus_state(BusState::ErrorActive);
        assert!(mock.send(1, &[0; 8]).is_ok());
        assert_eq!(mock.recv(T0).unwrap(), Some((1, [1; 8])));
        // error-passive is reported but frames still flow
        mock.set_bus_state(BusState::ErrorPassive);
        assert_eq!(mock.bus_state(), BusState::ErrorPassive);
        assert!(mock.send(1, &[0; 8]).is_ok());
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
