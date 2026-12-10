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

use super::{CanTransport, TransportError};
use crate::proto::{CanFrame, EXTENDED_ID_MASK};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

/// A raw `(id, data)` CAN frame.
pub type RawFrame = (u32, [u8; 8]);

#[derive(Debug, Clone)]
struct ReplyRule {
    id: u32,
    mask: u32,
    replies: Vec<RawFrame>,
    repeat: bool,
}

#[derive(Debug, Default)]
struct MockState {
    sent: Vec<RawFrame>,
    rx: VecDeque<RawFrame>,
    rules: Vec<ReplyRule>,
    send_errors: VecDeque<TransportError>,
    recv_errors: VecDeque<TransportError>,
}

/// Scriptable in-memory [`CanTransport`]. `recv` never sleeps.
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
        self.lock().rx.push_back((id, data));
    }

    /// Queue a protocol frame to be returned by `recv`.
    pub fn push_rx_frame(&self, frame: CanFrame) {
        self.push_rx(frame.id(), frame.data);
    }

    /// When a frame with exactly `id` is sent, queue `replies` (once).
    pub fn reply_on_send(&self, id: u32, replies: impl IntoIterator<Item = RawFrame>) {
        self.reply_on_send_matching(id, EXTENDED_ID_MASK, replies, false);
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
        self.lock().rules.push(ReplyRule {
            id,
            mask,
            replies: replies.into_iter().collect(),
            repeat,
        });
    }

    /// Make the next `send` fail with `err` (the frame is not recorded).
    pub fn fail_next_send(&self, err: TransportError) {
        self.lock().send_errors.push_back(err);
    }

    /// Make the next `recv` fail with `err`.
    pub fn fail_next_recv(&self, err: TransportError) {
        self.lock().recv_errors.push_back(err);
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

    /// Number of frames waiting to be received.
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
            state.rx.extend(rule.replies);
        }
        Ok(())
    }

    fn recv(&mut self, _timeout: Duration) -> Result<Option<RawFrame>, TransportError> {
        let mut state = self.lock();
        if let Some(err) = state.recv_errors.pop_front() {
            return Err(err);
        }
        Ok(state.rx.pop_front())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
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
