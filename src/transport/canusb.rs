//! Waveshare USB-CAN-A serial dongle transport (feature `canusb`).
//!
//! The dongle speaks a small framing protocol over a 2 Mbaud serial link:
//! `0xAA, type, id (LE, 2 or 4 bytes), data (0-8 bytes), 0x55`, where
//! `type = 0b11 | ext << 5 | remote << 4 | dlc`.

use super::{BusState, CanTransport, LogLimiter, TransportError, TransportStats};
use crate::proto::EXTENDED_ID_MASK;
use log::{debug, error, info, warn};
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
const FRAME_LEN: usize = 15;

/// Dongle settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CanUsbConfig {
    /// Let the dongle's CAN controller retransmit frames that were not
    /// acknowledged or lost arbitration (the CAN default). Default `true`.
    /// The proof of concept turned it off without a documented reason; with
    /// it off, a single bus error silently loses a command.
    pub auto_retransmit: bool,
    /// How long one `send` may block writing to the serial port. Default 10 ms.
    pub write_timeout: Duration,
}

impl Default for CanUsbConfig {
    fn default() -> Self {
        Self {
            auto_retransmit: true,
            write_timeout: Duration::from_millis(10),
        }
    }
}

/// Encode an extended data frame for the dongle.
pub fn encode_frame(id: u32, data: &[u8; 8]) -> Result<[u8; FRAME_LEN], TransportError> {
    if id & !EXTENDED_ID_MASK != 0 {
        return Err(TransportError::InvalidId(id));
    }
    let mut frame = [0u8; FRAME_LEN];
    frame[0] = HEADER;
    frame[1] = TYPE_MARKER | TYPE_EXTENDED | data.len() as u8;
    frame[2..6].copy_from_slice(&id.to_le_bytes());
    frame[6..14].copy_from_slice(data);
    frame[14] = TRAILER;
    Ok(frame)
}

/// Settings command with the default configuration (1 Mbit/s, extended
/// frames, normal mode, automatic retransmission on).
pub fn init_payload() -> [u8; 20] {
    init_payload_with(&CanUsbConfig::default())
}

/// Settings command: 1 Mbit/s, extended frames, normal mode.
pub fn init_payload_with(config: &CanUsbConfig) -> [u8; 20] {
    let mut frame = [0u8; 20];
    frame[..5].copy_from_slice(&[0xAA, 0x55, 0x12, 0x01, 0x02]); // header, 1 Mbit/s, extended
    frame[5..9].copy_from_slice(&[0xFF; 4]); // filter id
    frame[9..13].copy_from_slice(&[0xFF; 4]); // mask id
    frame[13] = 0x00; // normal mode
    // automatic retransmission: 0x00 = on, 0x01 = off
    frame[14] = if config.auto_retransmit { 0x00 } else { 0x01 };
    // Checksum: low byte of the sum of bytes 2..19.
    let sum: u32 = frame[2..19].iter().map(|b| *b as u32).sum();
    frame[19] = (sum & 0xFF) as u8;
    frame
}

/// Incremental parser for the dongle's receive stream.
#[derive(Debug, Clone, Default)]
pub struct FrameParser {
    buf: VecDeque<u8>,
    dropped: u64,
    drop_log: LogLimiter,
}

impl FrameParser {
    pub fn push(&mut self, bytes: &[u8]) {
        self.buf.extend(bytes);
    }

    /// Extended data frames dropped because their DLC was not 8.
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Next complete extended data frame with 8 data bytes. Standard and
    /// remote frames are skipped, frames with another DLC are dropped
    /// (counted); garbage is discarded byte by byte until the stream resyncs.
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
            if dlc != 8 {
                self.dropped += 1;
                if let Some(suppressed) = self.drop_log.ready() {
                    warn!(
                        "canusb: dropping frame {id:08X} with DLC {dlc} (expected 8); \
                         {suppressed} similar suppressed"
                    );
                }
                continue;
            }
            let mut data = [0u8; 8];
            data.copy_from_slice(&frame[6..14]);
            return Some((id, data));
        }
    }
}

/// Byte link to the dongle: the serial port, or a fake in tests.
pub trait SerialLink: Read + Write {
    /// Timeout of the next reads and writes.
    fn set_link_timeout(&mut self, timeout: Duration) -> io::Result<()>;
}

impl SerialLink for TTYPort {
    fn set_link_timeout(&mut self, timeout: Duration) -> io::Result<()> {
        SerialPort::set_timeout(self, timeout).map_err(io::Error::from)
    }
}

/// [`CanTransport`] over a Waveshare USB-CAN-A dongle (`/dev/ttyUSB*`).
///
/// The dongle does not report controller errors, so
/// [`bus_state`](CanTransport::bus_state) is [`BusState::Unknown`]: rely on
/// feedback timeouts. End of file on the port (dongle unplugged) is
/// [`TransportError::Disconnected`].
pub struct CanUsbTransport<P: SerialLink = TTYPort> {
    port: P,
    parser: FrameParser,
    config: CanUsbConfig,
    /// A frame was only partly written: every call fails with
    /// [`TransportError::LinkBroken`] until the transport is reopened.
    broken: bool,
}

impl<P: SerialLink> std::fmt::Debug for CanUsbTransport<P> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CanUsbTransport")
            .field("parser", &self.parser)
            .field("config", &self.config)
            .field("broken", &self.broken)
            .finish_non_exhaustive()
    }
}

impl CanUsbTransport<TTYPort> {
    /// Open and configure the dongle at `path` (1 Mbit/s, extended frames,
    /// default [`CanUsbConfig`]).
    pub fn open(path: &str) -> Result<Self, TransportError> {
        Self::open_with(path, CanUsbConfig::default())
    }

    /// Open and configure the dongle at `path` with `config`.
    pub fn open_with(path: &str, config: CanUsbConfig) -> Result<Self, TransportError> {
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
        let t = Self::from_link(port, config)?;
        info!("CAN USB dongle initialized on {path}");
        Ok(t)
    }
}

impl<P: SerialLink> CanUsbTransport<P> {
    /// Use an already opened link: sends the settings command.
    pub fn from_link(mut port: P, config: CanUsbConfig) -> Result<Self, TransportError> {
        port.set_link_timeout(config.write_timeout.max(Duration::from_millis(100)))?;
        port.write_all(&init_payload_with(&config))?;
        Ok(Self {
            port,
            parser: FrameParser::default(),
            config,
            broken: false,
        })
    }

    pub fn config(&self) -> &CanUsbConfig {
        &self.config
    }

    /// The underlying link.
    pub fn link_mut(&mut self) -> &mut P {
        &mut self.port
    }

    /// Write `bytes`, returning how many were written before an error.
    fn write_counted(&mut self, bytes: &[u8]) -> (usize, io::Result<()>) {
        let mut written = 0;
        while written < bytes.len() {
            match self.port.write(&bytes[written..]) {
                Ok(0) => return (written, Err(io::ErrorKind::WriteZero.into())),
                Ok(n) => written += n,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return (written, Err(e)),
            }
        }
        (written, Ok(()))
    }
}

impl<P: SerialLink> CanTransport for CanUsbTransport<P> {
    fn send(&mut self, id: u32, data: &[u8; 8]) -> Result<(), TransportError> {
        let frame = encode_frame(id, data)?;
        if self.broken {
            return Err(TransportError::LinkBroken);
        }
        // `recv` changes the port timeout; never write with a zero or stale one.
        self.port.set_link_timeout(self.config.write_timeout)?;
        let (n, res) = self.write_counted(&frame);
        if let Err(e) = res {
            if n > 0 {
                // Completing the cut frame (e.g. with filler) could produce a
                // valid-looking frame with the right id and wrong data if the
                // dongle does not check the trailer: give up on the link.
                self.broken = true;
                error!(
                    "canusb: frame {id:08X} only partially written ({n}/{FRAME_LEN} bytes); \
                     link broken, reopen the transport"
                );
            }
            return Err(e.into());
        }
        Ok(())
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(u32, [u8; 8])>, TransportError> {
        if self.broken {
            return Err(TransportError::LinkBroken);
        }
        let deadline = super::deadline_after(timeout);
        let mut buf = [0u8; 64];
        loop {
            if let Some(frame) = self.parser.next_frame() {
                return Ok(Some(frame));
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            // The serial crate polls with this timeout; 0 performs a non-blocking check.
            self.port.set_link_timeout(remaining)?;
            match self.port.read(&mut buf) {
                // poll(2) said readable but there is nothing: end of file.
                Ok(0) => return Err(TransportError::Disconnected),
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

    fn bus_state(&self) -> BusState {
        BusState::Unknown
    }

    fn stats(&self) -> TransportStats {
        TransportStats {
            dropped_frames: self.parser.dropped(),
            ..TransportStats::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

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
    fn short_extended_frames_are_dropped_and_counted() {
        let mut parser = FrameParser::default();
        parser.push(&[0xAA, 0xE2, 0x01, 0x00, 0x00, 0x00, 0xAB, 0xCD, 0x55]);
        parser.push(&encode_frame(0x43, &[1; 8]).unwrap());
        assert_eq!(parser.next_frame(), Some((0x43, [1; 8])));
        assert_eq!(parser.dropped(), 1);
    }

    #[test]
    fn automatic_retransmission_is_on_by_default() {
        assert_eq!(init_payload()[14], 0x00);
        assert_eq!(init_payload_with(&CanUsbConfig::default())[14], 0x00);
        let off = CanUsbConfig {
            auto_retransmit: false,
            ..CanUsbConfig::default()
        };
        let p = init_payload_with(&off);
        assert_eq!(p[14], 0x01);
        let sum: u32 = p[2..19].iter().map(|b| *b as u32).sum();
        assert_eq!(p[19], (sum & 0xFF) as u8);
    }

    /// Scripted serial link: `reads` are returned in order (then TimedOut);
    /// each write accepts at most `write_chunk` bytes, and fails with
    /// TimedOut once `write_budget` bytes were accepted.
    #[derive(Default)]
    struct FakeLink {
        reads: VecDeque<io::Result<Vec<u8>>>,
        written: Vec<u8>,
        write_chunk: usize,
        write_budget: Option<usize>,
        timeouts: Vec<Duration>,
    }

    impl Read for FakeLink {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            match self.reads.pop_front() {
                Some(Ok(bytes)) => {
                    buf[..bytes.len()].copy_from_slice(&bytes);
                    Ok(bytes.len())
                }
                Some(Err(e)) => Err(e),
                None => Err(io::ErrorKind::TimedOut.into()),
            }
        }
    }

    impl Write for FakeLink {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            let mut n = buf.len().min(self.write_chunk.max(1));
            if let Some(budget) = self.write_budget.as_mut() {
                if *budget == 0 {
                    return Err(io::ErrorKind::TimedOut.into());
                }
                n = n.min(*budget);
                *budget -= n;
            }
            self.written.extend_from_slice(&buf[..n]);
            Ok(n)
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    impl SerialLink for FakeLink {
        fn set_link_timeout(&mut self, timeout: Duration) -> io::Result<()> {
            self.timeouts.push(timeout);
            Ok(())
        }
    }

    fn transport(link: FakeLink) -> CanUsbTransport<FakeLink> {
        let mut t = CanUsbTransport::from_link(link, CanUsbConfig::default()).unwrap();
        t.link_mut().written.clear();
        t.link_mut().timeouts.clear();
        t
    }

    #[test]
    fn end_of_file_on_read_is_a_disconnect() {
        let mut t = transport(FakeLink {
            reads: [Ok(vec![])].into(),
            ..FakeLink::default()
        });
        assert!(matches!(
            t.recv(Duration::from_millis(5)),
            Err(TransportError::Disconnected)
        ));
    }

    #[test]
    fn send_sets_the_write_timeout_first() {
        let mut t = transport(FakeLink {
            write_chunk: 4,
            ..FakeLink::default()
        });
        t.send(0x42, &[7; 8]).unwrap();
        assert_eq!(t.link_mut().written, encode_frame(0x42, &[7; 8]).unwrap());
        assert_eq!(
            t.link_mut().timeouts.first(),
            Some(&CanUsbConfig::default().write_timeout)
        );
    }

    // Review 2: padding a cut frame with zeros can complete a real frame
    // (right id, zeroed data such as LocRef = 0) if the dongle does not check
    // the trailer. A partial write breaks the transport instead: every later
    // call fails until it is reopened (which re-sends the init command).
    #[test]
    fn partial_write_breaks_the_transport() {
        let mut t = transport(FakeLink {
            write_chunk: 15,
            ..FakeLink::default()
        });
        t.link_mut().write_budget = Some(6);
        assert!(t.send(0x42, &[7; 8]).is_err());
        assert_eq!(t.link_mut().written.len(), 6);
        // the link recovers, but nothing more is written on it
        t.link_mut().write_budget = None;
        assert!(matches!(
            t.send(0x43, &[1; 8]),
            Err(TransportError::LinkBroken)
        ));
        assert_eq!(
            t.link_mut().written.len(),
            6,
            "bytes written after a cut frame"
        );
        t.link_mut()
            .reads
            .push_back(Ok(encode_frame(0x44, &[2; 8]).unwrap().to_vec()));
        assert!(matches!(
            t.recv(Duration::from_millis(5)),
            Err(TransportError::LinkBroken)
        ));
    }

    #[test]
    fn a_write_error_before_any_byte_does_not_break_the_transport() {
        let mut t = transport(FakeLink {
            write_chunk: 15,
            ..FakeLink::default()
        });
        t.link_mut().write_budget = Some(0);
        assert!(t.send(0x42, &[7; 8]).is_err());
        t.link_mut().write_budget = None;
        t.send(0x43, &[1; 8]).unwrap();
        assert_eq!(t.link_mut().written, encode_frame(0x43, &[1; 8]).unwrap());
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
