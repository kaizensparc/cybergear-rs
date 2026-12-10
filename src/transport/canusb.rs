//! Waveshare USB-CAN-A serial dongle transport (feature `canusb`).
//!
//! The dongle speaks a small framing protocol over a 2 Mbaud serial link:
//! `0xAA, type, id (LE, 2 or 4 bytes), data (0-8 bytes), 0x55`, where
//! `type = 0b11 | ext << 5 | remote << 4 | dlc`.

use super::{CanTransport, TransportError};
use crate::proto::EXTENDED_ID_MASK;
use log::{debug, info, warn};
use serial::SerialPort;
use serial::unix::TTYPort;
use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::time::{Duration, Instant};

/// Serial baud rate used by the dongle.
pub const BAUD_RATE: usize = 2_000_000;

const HEADER: u8 = 0xAA;
const TRAILER: u8 = 0x55;
const TYPE_MARKER: u8 = 0xC0;
const TYPE_EXTENDED: u8 = 0x20;
const TYPE_REMOTE: u8 = 0x10;

/// Encode an extended data frame for the dongle.
pub fn encode_frame(id: u32, data: &[u8; 8]) -> Result<[u8; 15], TransportError> {
    if id & !EXTENDED_ID_MASK != 0 {
        return Err(TransportError::InvalidId(id));
    }
    let mut frame = [0u8; 15];
    frame[0] = HEADER;
    frame[1] = TYPE_MARKER | TYPE_EXTENDED | data.len() as u8;
    frame[2..6].copy_from_slice(&id.to_le_bytes());
    frame[6..14].copy_from_slice(data);
    frame[14] = TRAILER;
    Ok(frame)
}

/// Settings command: 1 Mbit/s, extended frames, normal mode.
pub fn init_payload() -> [u8; 20] {
    let mut frame = [0u8; 20];
    frame[..5].copy_from_slice(&[0xAA, 0x55, 0x12, 0x01, 0x02]); // header, 1 Mbit/s, extended
    frame[5..9].copy_from_slice(&[0xFF; 4]); // filter id
    frame[9..13].copy_from_slice(&[0xFF; 4]); // mask id
    frame[13] = 0x00; // normal mode
    frame[14] = 0x01; // automatic retransmission off
    // Checksum: low byte of the sum of bytes 2..19.
    let sum: u32 = frame[2..19].iter().map(|b| *b as u32).sum();
    frame[19] = (sum & 0xFF) as u8;
    frame
}

/// Incremental parser for the dongle's receive stream.
#[derive(Debug, Clone, Default)]
pub struct FrameParser {
    buf: VecDeque<u8>,
}

impl FrameParser {
    pub fn push(&mut self, bytes: &[u8]) {
        self.buf.extend(bytes);
    }

    /// Next complete extended data frame. Standard and remote frames are
    /// skipped; garbage is discarded byte by byte until the stream resyncs.
    pub fn next_frame(&mut self) -> Option<(u32, [u8; 8])> {
        loop {
            // Skip to the next header byte.
            while self.buf.front().is_some_and(|b| *b != HEADER) {
                self.buf.pop_front();
            }
            let kind = *self.buf.get(1)?;
            let dlc = (kind & 0x0F) as usize;
            if kind & TYPE_MARKER != TYPE_MARKER || dlc > 8 {
                self.buf.pop_front();
                continue;
            }
            let extended = kind & TYPE_EXTENDED != 0;
            let id_len = if extended { 4 } else { 2 };
            let len = 2 + id_len + dlc + 1;
            if self.buf.len() < len {
                return None;
            }
            if self.buf[len - 1] != TRAILER {
                debug!("canusb: bad trailer, resyncing");
                self.buf.pop_front();
                continue;
            }
            let frame: Vec<u8> = self.buf.drain(..len).collect();
            if !extended || kind & TYPE_REMOTE != 0 {
                debug!("canusb: ignoring standard/remote frame {frame:02X?}");
                continue;
            }
            let id =
                u32::from_le_bytes([frame[2], frame[3], frame[4], frame[5]]) & EXTENDED_ID_MASK;
            let mut data = [0u8; 8];
            data[..dlc].copy_from_slice(&frame[6..6 + dlc]);
            if dlc != 8 {
                warn!("canusb: frame {id:08X} has dlc {dlc}, zero-padding");
            }
            return Some((id, data));
        }
    }
}

/// [`CanTransport`] over a Waveshare USB-CAN-A dongle (`/dev/ttyUSB*`).
pub struct CanUsbTransport {
    port: TTYPort,
    parser: FrameParser,
}

impl std::fmt::Debug for CanUsbTransport {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CanUsbTransport")
            .field("parser", &self.parser)
            .finish_non_exhaustive()
    }
}

impl CanUsbTransport {
    /// Open and configure the dongle at `path` (1 Mbit/s, extended frames).
    pub fn open(path: &str) -> Result<Self, TransportError> {
        let mut port = TTYPort::open(std::path::Path::new(path)).map_err(io::Error::from)?;
        port.reconfigure(&|settings| {
            settings.set_baud_rate(serial::BaudOther(BAUD_RATE))?;
            settings.set_char_size(serial::Bits8);
            settings.set_parity(serial::ParityNone);
            settings.set_stop_bits(serial::Stop1);
            settings.set_flow_control(serial::FlowNone);
            Ok(())
        })
        .map_err(io::Error::from)?;
        port.set_timeout(Duration::from_millis(100))
            .map_err(io::Error::from)?;
        port.write_all(&init_payload())?;
        info!("CAN USB dongle initialized on {path}");

        Ok(Self {
            port,
            parser: FrameParser::default(),
        })
    }
}

impl CanTransport for CanUsbTransport {
    fn send(&mut self, id: u32, data: &[u8; 8]) -> Result<(), TransportError> {
        let frame = encode_frame(id, data)?;
        self.port.write_all(&frame)?;
        Ok(())
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(u32, [u8; 8])>, TransportError> {
        let deadline = super::deadline_after(timeout);
        let mut buf = [0u8; 64];
        loop {
            if let Some(frame) = self.parser.next_frame() {
                return Ok(Some(frame));
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            // The serial crate polls with this timeout; 0 performs a non-blocking check.
            self.port.set_timeout(remaining).map_err(io::Error::from)?;
            match self.port.read(&mut buf) {
                Ok(0) => {}
                Ok(n) => self.parser.push(&buf[..n]),
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::TimedOut
                            | io::ErrorKind::WouldBlock
                            | io::ErrorKind::Interrupted
                    ) => {}
                Err(e) => return Err(e.into()),
            }
            if Instant::now() >= deadline {
                return Ok(self.parser.next_frame());
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodes_extended_data_frame() {
        let frame = encode_frame(0x0300_017F, &[1, 2, 3, 4, 5, 6, 7, 8]).unwrap();
        assert_eq!(
            frame,
            [
                0xAA, 0xE8, 0x7F, 0x01, 0x00, 0x03, 1, 2, 3, 4, 5, 6, 7, 8, 0x55
            ]
        );
    }

    #[test]
    fn encode_rejects_wide_ids() {
        assert!(matches!(
            encode_frame(0x2000_0000, &[0; 8]),
            Err(TransportError::InvalidId(0x2000_0000))
        ));
    }

    #[test]
    fn init_payload_checksum_covers_bytes_after_header() {
        let init = init_payload();
        assert_eq!(init.len(), 20);
        assert_eq!(&init[..5], &[0xAA, 0x55, 0x12, 0x01, 0x02]);
        let sum: u32 = init[2..19].iter().map(|b| *b as u32).sum();
        assert_eq!(init[19], (sum & 0xFF) as u8);
    }

    #[test]
    fn parses_frame_split_across_reads() {
        let bytes = encode_frame(0x0280_7F01, &[9; 8]).unwrap();
        let mut parser = FrameParser::default();
        parser.push(&bytes[..6]);
        assert_eq!(parser.next_frame(), None);
        parser.push(&bytes[6..]);
        assert_eq!(parser.next_frame(), Some((0x0280_7F01, [9; 8])));
        assert_eq!(parser.next_frame(), None);
    }

    #[test]
    fn resynchronises_after_garbage() {
        let bytes = encode_frame(0x0280_7F01, &[9; 8]).unwrap();
        let mut parser = FrameParser::default();
        parser.push(&[0x00, 0x13, 0xAA, 0x01, 0x55]); // junk incl. a fake header
        parser.push(&bytes);
        parser.push(&bytes);
        assert_eq!(parser.next_frame(), Some((0x0280_7F01, [9; 8])));
        assert_eq!(parser.next_frame(), Some((0x0280_7F01, [9; 8])));
        assert_eq!(parser.next_frame(), None);
    }

    #[test]
    fn skips_standard_and_remote_frames() {
        let mut parser = FrameParser::default();
        // standard data frame, id 0x123, dlc 2
        parser.push(&[0xAA, 0xC2, 0x23, 0x01, 0xDE, 0xAD, 0x55]);
        // extended remote frame, dlc 0
        parser.push(&[0xAA, 0xF0, 1, 2, 3, 4, 0x55]);
        let ext = encode_frame(0x42, &[7; 8]).unwrap();
        parser.push(&ext);
        assert_eq!(parser.next_frame(), Some((0x42, [7; 8])));
    }

    #[test]
    fn short_extended_frames_are_zero_padded() {
        let mut parser = FrameParser::default();
        parser.push(&[0xAA, 0xE2, 0x01, 0x00, 0x00, 0x00, 0xAB, 0xCD, 0x55]);
        assert_eq!(
            parser.next_frame(),
            Some((1, [0xAB, 0xCD, 0, 0, 0, 0, 0, 0]))
        );
    }

    #[test]
    fn bad_trailer_is_dropped() {
        let mut bytes = encode_frame(0x42, &[7; 8]).unwrap();
        bytes[14] = 0x00;
        let mut parser = FrameParser::default();
        parser.push(&bytes);
        parser.push(&encode_frame(0x43, &[1; 8]).unwrap());
        assert_eq!(parser.next_frame(), Some((0x43, [1; 8])));
    }
}
