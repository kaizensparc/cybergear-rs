//! Firmware version read-out and firmware update over CAN.
//!
//! # Protocol
//!
//! None of this is in the CyberGear manual (which lists communication types
//! 0-7, 17, 18, 21 and 22). It comes from:
//!
//! - the communication-type enum compiled into Xiaomi's own *CyberGear
//!   Debugger* (`CANCOM_ANNOUNCE_DEVID` = 0 ... `CANCOM_PARA_READ` = 9,
//!   `CANCOM_OTA_START` = 11, `CANCOM_OTA_INFO` = 12, `CANCOM_OTA_ING` = 13,
//!   `CANCOM_OTA_END` = 14, ... `CANCOM_FAULT_WARN` = 21);
//! - RobStride's published "OTA protocol description" and `OTA.py` (RobStride
//!   motors run the same firmware family and the same enum);
//! - the CyberGear bootloader itself (disassembled from Xiaomi's factory image
//!   `MCU_Motor_FAC_V1.2.0.0`), which dispatches exactly these four types;
//! - `CyberGear-with-python` (mukyokyo) for the type-9 string parameter read.
//!
//! Identifier layout is the usual one: bits 24-28 communication type, bits
//! 8-23 "data area", bits 0-7 target.
//!
//! | step | request id (type, data, target) | payload | reply |
//! |---|---|---|---|
//! | read UID | 0, host, motor | zero | type 0, data = motor, target 0xFE, payload = 64-bit MCU UID |
//! | read string param | 9, host, motor | index LE, zero | type 9, data = motor, target = host; 4 frames `[index LE, kind, ?, 4 bytes]` |
//! | start | 11, 0xFD, motor | MCU UID | after the bootloader erased the app: type 11 |
//! | info | 12, 0xFD, motor | image length u32 LE, packet count u32 LE | type 12 |
//! | data | 13, packet index, motor | 8 image bytes (0xFF padded) | type 13 |
//! | end | 14, 0, motor | packet count u32 LE, zero | type 14, then the motor boots the new app |
//!
//! OTA replies are addressed to host 0xFD whatever the host id (the
//! bootloader hard-codes it) and carry `status << 8 | motor` in the data
//! area: status 0x00 = accepted, 0x0F = refused; a refused data or end frame
//! carries the packet index the bootloader expects next in bytes 0-1 (the
//! host resumes from there).
//!
//! Version read-out: `BootCodeVersion` (0x1000) is the bootloader's raw
//! 16-byte block at 0x0800_0800, a binary [`VersionTag`] (`'V' 00 01 05 01`
//! and the build time: 0.1.5.1; the manual's table lists "0.1.5"); the app's
//! `AppCodeVersion` (0x1003) is text. Only the bootloader build of the
//! factory image is verified ([`KNOWN_BOOTLOADERS`], [`FirmwareInfo::ota_risks`]).
//!
//! What the bootloader does (factory image of 1.2.0.0, bootloader 0.1.5.1
//! built Jul 6 2023):
//!
//! - The running app accepts `start` only when the payload is the motor's
//!   UID; it then sets a RAM flag and resets into the bootloader.
//! - The bootloader keeps a backup copy of the current app (copied to the
//!   upper flash half when it differs), erases the 200 KiB app area and only
//!   then acknowledges `start` (seconds; Xiaomi's tool waits up to 60 s).
//! - Data packets are programmed in order: a packet whose index is not the
//!   next one is refused with the expected index. There is **no checksum**:
//!   integrity rests on CAN's CRC and on [`FirmwareImage::parse`].
//! - `end` with the right packet count writes the "valid app" marker and
//!   boots the new app. A wrong count makes it restore the backup and boot
//!   the old app.
//! - Without a valid app (interrupted update) the bootloader restores the
//!   backup at the next power-up. At power-up it also listens briefly for a
//!   `start` frame (any payload): that is the recovery path when the app no
//!   longer answers ([`OtaOptions::start_resend`]).
//! - While in the bootloader the motor is not driven (no FOC loop runs).

use std::fmt;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use thiserror::Error;

use crate::proto::{CanFrame, Frame, Message, ModeStatus, MotorFeedback};
use crate::transport::{CanTransport, TransportError, deadline_after};

/// Communication type 0: get device id (reply: 64-bit MCU UID).
pub const TYPE_GET_ID: u8 = 0;
/// Communication type 2: motor feedback.
pub const TYPE_FEEDBACK: u8 = 2;
/// Communication type 4: stop (disable) the motor.
pub const TYPE_STOP: u8 = 4;
/// Communication type 9: read a parameter of the vendor parameter table
/// (`0x0000..=0x302F`, strings included).
pub const TYPE_PARA_READ: u8 = 9;
/// Communication type 11: OTA start (payload: MCU UID).
pub const TYPE_OTA_START: u8 = 11;
/// Communication type 12: OTA image description.
pub const TYPE_OTA_INFO: u8 = 12;
/// Communication type 13: OTA data packet (identifier data area = packet index).
pub const TYPE_OTA_DATA: u8 = 13;
/// Communication type 14: OTA end.
pub const TYPE_OTA_END: u8 = 14;

/// Host id used in (and answered to by) every OTA frame.
pub const OTA_HOST_ID: u8 = 0xFD;
/// Target id of type-0 replies.
pub const GET_ID_REPLY_TARGET: u8 = 0xFE;
/// OTA reply status "refused" (bits 16-23 of the identifier).
pub const OTA_STATUS_REFUSED: u8 = 0x0F;

/// Flash address the app image is linked at (the bootloader owns the first 8 KiB).
pub const APP_BASE_ADDRESS: u32 = 0x0800_2000;
/// Size of the app area the bootloader erases.
pub const APP_REGION_LEN: usize = 0x3_2000;
/// Largest image accepted: the last word of the app area holds the
/// bootloader's "valid app" marker and must not be written by data packets.
pub const MAX_IMAGE_LEN: usize = APP_REGION_LEN - PACKET_LEN;
/// Bytes per data packet.
pub const PACKET_LEN: usize = 8;
/// Offset of the version block (`"1.2.1.5\0"`, tag, build date, build time) in an app image.
pub const VERSION_BLOCK_OFFSET: usize = 0x800;

/// Firmware version first able to read 0x7019-0x7020 (`mechPos` & co) and change the baud rate.
pub const MECHPOS_MIN_VERSION: FirmwareVersion = FirmwareVersion([1, 2, 1, 5]);

/// Parameter-table indexes of the version strings (read with type 9).
pub mod index {
    pub const BOOT_CODE_VERSION: u16 = 0x1000;
    pub const BOOT_BUILD_DATE: u16 = 0x1001;
    pub const BOOT_BUILD_TIME: u16 = 0x1002;
    pub const APP_CODE_VERSION: u16 = 0x1003;
    pub const APP_GIT_VERSION: u16 = 0x1004;
    pub const APP_BUILD_DATE: u16 = 0x1005;
    pub const APP_BUILD_TIME: u16 = 0x1006;
    pub const APP_CODE_NAME: u16 = 0x1007;
}

/// Type-9 value kind byte of a string parameter (16 bytes, sent as 4 frames).
pub const PARAM_KIND_STRING: u8 = 0x0A;

/// Build a 29-bit identifier from its three fields.
pub fn ext_id(ty: u8, data: u16, target: u8) -> u32 {
    (u32::from(ty & 0x1F) << 24) | (u32::from(data) << 8) | u32::from(target)
}

/// Split a 29-bit identifier into (type, data area, target).
pub fn split_id(id: u32) -> (u8, u16, u8) {
    (
        ((id >> 24) & 0x1F) as u8,
        ((id >> 8) & 0xFFFF) as u16,
        (id & 0xFF) as u8,
    )
}

/// A raw `(id, data)` frame.
pub type RawFrame = (u32, [u8; 8]);

/// Type-0 request: get the device id / MCU UID.
pub fn get_id_request(host: u8, motor: u8) -> RawFrame {
    (ext_id(TYPE_GET_ID, u16::from(host), motor), [0; 8])
}

/// The MCU UID of a type-0 reply from `motor`.
pub fn parse_get_id_reply(id: u32, data: &[u8; 8], motor: u8) -> Option<[u8; 8]> {
    let (ty, area, target) = split_id(id);
    (ty == TYPE_GET_ID && target == GET_ID_REPLY_TARGET && area & 0xFF == u16::from(motor))
        .then_some(*data)
}

/// Type-9 request: read parameter `index` of the vendor parameter table.
pub fn para_read_request(host: u8, motor: u8, index: u16) -> RawFrame {
    let i = index.to_le_bytes();
    (
        ext_id(TYPE_PARA_READ, u16::from(host), motor),
        [i[0], i[1], 0, 0, 0, 0, 0, 0],
    )
}

/// One frame of a type-9 reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParamChunk {
    pub index: u16,
    /// Value kind (0x0A = string, 0x06 = f32, ...).
    pub kind: u8,
    /// Byte 3 of the reply (meaning not documented).
    pub aux: u8,
    pub bytes: [u8; 4],
}

impl ParamChunk {
    /// The 8 data bytes of the frame as received.
    pub fn to_bytes(&self) -> [u8; 8] {
        let i = self.index.to_le_bytes();
        let b = self.bytes;
        [i[0], i[1], self.kind, self.aux, b[0], b[1], b[2], b[3]]
    }
}

/// A type-9 reply frame from `motor` to `host`.
pub fn parse_para_read_reply(id: u32, data: &[u8; 8], host: u8, motor: u8) -> Option<ParamChunk> {
    let (ty, area, target) = split_id(id);
    (ty == TYPE_PARA_READ && target == host && area == u16::from(motor)).then(|| ParamChunk {
        index: u16::from_le_bytes([data[0], data[1]]),
        kind: data[2],
        aux: data[3],
        bytes: [data[4], data[5], data[6], data[7]],
    })
}

/// Type-11 frame: ask the app at `motor` to reboot into its bootloader for an update.
pub fn ota_start_frame(motor: u8, uid: [u8; 8]) -> RawFrame {
    (ext_id(TYPE_OTA_START, u16::from(OTA_HOST_ID), motor), uid)
}

/// Type-12 frame: image length and packet count.
pub fn ota_info_frame(motor: u8, len: u32, packets: u32) -> RawFrame {
    let l = len.to_le_bytes();
    let p = packets.to_le_bytes();
    (
        ext_id(TYPE_OTA_INFO, u16::from(OTA_HOST_ID), motor),
        [l[0], l[1], l[2], l[3], p[0], p[1], p[2], p[3]],
    )
}

/// Type-13 frame: data packet `index`.
pub fn ota_data_frame(motor: u8, index: u16, bytes: [u8; 8]) -> RawFrame {
    (ext_id(TYPE_OTA_DATA, index, motor), bytes)
}

/// Type-14 frame: end of the transfer.
pub fn ota_end_frame(motor: u8, packets: u32) -> RawFrame {
    let p = packets.to_le_bytes();
    (
        ext_id(TYPE_OTA_END, 0, motor),
        [p[0], p[1], p[2], p[3], 0, 0, 0, 0],
    )
}

/// The bootloader's answer to an OTA frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OtaReply {
    Accepted,
    /// Refused; for data and end frames `expected` is the next packet index
    /// the bootloader wants.
    Refused {
        expected: u16,
    },
}

/// An OTA reply of communication type `ty` from `motor`.
pub fn parse_ota_reply(id: u32, data: &[u8; 8], ty: u8, motor: u8) -> Option<OtaReply> {
    let (rty, area, target) = split_id(id);
    if rty != ty || target != OTA_HOST_ID || area & 0xFF != u16::from(motor) {
        return None;
    }
    Some(if area >> 8 == 0 {
        OtaReply::Accepted
    } else {
        OtaReply::Refused {
            expected: u16::from_le_bytes([data[0], data[1]]),
        }
    })
}

/// Type-4 stop request.
pub fn stop_request(host: u8, motor: u8) -> RawFrame {
    (ext_id(TYPE_STOP, u16::from(host), motor), [0; 8])
}

/// A type-2 feedback frame from `motor` to `host`.
pub fn parse_feedback(id: u32, data: &[u8; 8], host: u8, motor: u8) -> Option<MotorFeedback> {
    let (ty, area, target) = split_id(id);
    if ty != TYPE_FEEDBACK || target != host || area & 0xFF != u16::from(motor) {
        return None;
    }
    match Frame::try_from(CanFrame::from_id(id, *data)) {
        Ok(Frame {
            message: Message::MotorFeedback(f),
            ..
        }) => Some(f),
        _ => None,
    }
}

/// A four-part firmware version (`1.2.1.5`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct FirmwareVersion(pub [u8; 4]);

impl FirmwareVersion {
    /// Parse `"a.b.c.d"` (decimal parts 0-255).
    pub fn parse(s: &str) -> Option<Self> {
        let mut parts = [0u8; 4];
        let mut it = s.trim().split('.');
        for p in &mut parts {
            let t = it.next()?;
            if t.is_empty() || !t.bytes().all(|b| b.is_ascii_digit()) {
                return None;
            }
            *p = t.parse().ok()?;
        }
        it.next().is_none().then_some(Self(parts))
    }
}

impl fmt::Display for FirmwareVersion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let [a, b, c, d] = self.0;
        write!(f, "{a}.{b}.{c}.{d}")
    }
}

/// Build time stored in a binary version tag (`year` big endian in the tag).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BuildStamp {
    pub year: u16,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
}

impl fmt::Display for BuildStamp {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{:04}-{:02}-{:02} {:02}:{:02}:{:02}",
            self.year, self.month, self.day, self.hour, self.minute, self.second
        )
    }
}

/// A binary version tag: `'V'`, four version bytes, then (optionally) the
/// build time as `year (u16 BE), month, day, hour, minute, second`.
///
/// Both the bootloader (at 0x0800_0800, served raw as `BootCodeVersion`
/// 0x1000) and the app (at offset 0x810, served as `AppGitVersion` 0x1004)
/// carry one, e.g. `56 00 01 05 01 07 e7 07 06 0f 22 15` = bootloader
/// 0.1.5.1 built 2023-07-06 15:34:21 in Xiaomi's factory image. Read as a
/// C string it is just `"V"`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VersionTag {
    pub version: FirmwareVersion,
    /// `None` when the bytes after the version are not a plausible date.
    pub stamp: Option<BuildStamp>,
}

impl VersionTag {
    /// Decode a tag; `None` if `b` is not one (too short, no `'V'`, or a
    /// printable text such as `"V1.2"`).
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() < 5 || b[0] != b'V' || b[1..5].iter().all(u8::is_ascii_graphic) {
            return None;
        }
        let version = FirmwareVersion([b[1], b[2], b[3], b[4]]);
        let stamp = (b.len() >= 12)
            .then(|| BuildStamp {
                year: u16::from_be_bytes([b[5], b[6]]),
                month: b[7],
                day: b[8],
                hour: b[9],
                minute: b[10],
                second: b[11],
            })
            .filter(|s| {
                (2000..=2099).contains(&s.year)
                    && (1..=12).contains(&s.month)
                    && (1..=31).contains(&s.day)
                    && s.hour < 24
                    && s.minute < 60
                    && s.second < 60
            });
        Some(Self { version, stamp })
    }
}

impl fmt::Display for VersionTag {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.version)?;
        if let Some(s) = self.stamp {
            write!(f, " (tag stamp {s})")?;
        }
        Ok(())
    }
}

/// A version parameter as the motor sent it (16 bytes): a binary tag or a
/// NUL-terminated string. Returns the display text and the tag if it was one.
pub fn decode_version_field(raw: &[u8; 16]) -> (String, Option<VersionTag>) {
    if let Some(tag) = VersionTag::parse(raw) {
        return (tag.version.to_string(), Some(tag));
    }
    let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
    (String::from_utf8_lossy(&raw[..end]).trim().to_owned(), None)
}

/// A bootloader build whose update code has been disassembled and checked
/// against this crate's OTA implementation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KnownBootloader {
    /// Where the disassembled copy came from.
    pub source: &'static str,
    pub version: FirmwareVersion,
    pub stamp: BuildStamp,
    /// `BootBuildDate` + `BootBuildTime` as the motor reports them.
    pub build: &'static str,
}

/// Bootloaders whose OTA handler is verified (only the one in Xiaomi's
/// factory image). A motor with any other build can be updated only with
/// an explicit override: its update code was never inspected.
pub const KNOWN_BOOTLOADERS: &[KnownBootloader] = &[KnownBootloader {
    source: "MCU_Motor_FAC_V1.2.0.0_20230717164815.bin, 0x0800_0000-0x0800_1FFF",
    version: FirmwareVersion([0, 1, 5, 1]),
    stamp: BuildStamp {
        year: 2023,
        month: 7,
        day: 6,
        hour: 15,
        minute: 34,
        second: 21,
    },
    build: "Jul  6 2023 15:34:21",
}];

/// Oldest app whose OTA-start handler (type 11: UID check, RAM flag, reset
/// into the bootloader) was disassembled: 1.2.0.0 and 1.2.1.5 were.
pub const OTA_VERIFIED_APP_MIN: FirmwareVersion = FirmwareVersion([1, 2, 0, 0]);

/// Why an update of this motor is not covered by what was verified.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OtaRisk {
    /// `BootCodeVersion` (0x1000) could not be read.
    BootloaderUnknown,
    /// The bootloader is not one of [`KNOWN_BOOTLOADERS`].
    BootloaderUnverified {
        version: String,
        build: Option<String>,
    },
    /// The app is older than [`OTA_VERIFIED_APP_MIN`] (or unknown): its
    /// handling of OTA start was never inspected.
    AppUnverified { version: Option<String> },
}

impl fmt::Display for OtaRisk {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let k = &KNOWN_BOOTLOADERS[0];
        match self {
            OtaRisk::BootloaderUnknown => write!(
                f,
                "the bootloader version could not be read: its update code is unknown"
            ),
            OtaRisk::BootloaderUnverified { version, build } => write!(
                f,
                "bootloader {version}{} is not the build whose update code was disassembled ({} built {}, \
                 from Xiaomi's factory image)",
                build
                    .as_deref()
                    .map(|b| format!(" built {b}"))
                    .unwrap_or_default(),
                k.version,
                k.build
            ),
            OtaRisk::AppUnverified { version } => write!(
                f,
                "app firmware {} is older than {OTA_VERIFIED_APP_MIN}: how it handles OTA start (type 11) was \
                 never inspected",
                version.as_deref().unwrap_or("(unknown version)")
            ),
        }
    }
}

/// Value kinds of the configuration table 0x2000-0x2019 (type-9 kind byte)
/// in apps 1.2.0.0 and 1.2.1.5 (from their parameter tables); the manual's
/// table (written against app 0.1.5, Apr 2022) lists the same 26 entries in
/// the same order. The app keeps these values in flash and, after an update,
/// loads the stored entries by position.
pub const CONFIG_TABLE_V12: [(&str, u8); 26] = [
    ("echoPara1", 2),
    ("echoPara2", 2),
    ("echoPara3", 2),
    ("echoPara4", 2),
    ("echoFreHz", 4),
    ("MechOffset", 6),
    ("MechPos_init", 6),
    ("limit_torque", 6),
    ("I_FW_MAX", 6),
    ("motor_index", 0),
    ("CAN_ID", 0),
    ("CAN_MASTER", 0),
    ("CAN_TIMEOUT", 4),
    ("motorOverTemp", 3),
    ("overTempTime", 4),
    ("GearRatio", 6),
    ("Tq_caliType", 0),
    ("cur_filt_gain", 6),
    ("cur_kp", 6),
    ("cur_ki", 6),
    ("spd_kp", 6),
    ("spd_ki", 6),
    ("loc_kp", 6),
    ("spd_filt_gain", 6),
    ("limit_spd", 6),
    ("limit_cur", 6),
];

/// First index of the configuration table.
pub const CONFIG_TABLE_BASE: u16 = 0x2000;

/// Decode a single-frame type-9 value (`kind` as in the reply's byte 2).
pub fn decode_param_value(kind: u8, b: [u8; 4]) -> String {
    match kind {
        0 => b[0].to_string(),
        1 => (b[0] as i8).to_string(),
        2 => u16::from_le_bytes([b[0], b[1]]).to_string(),
        3 => i16::from_le_bytes([b[0], b[1]]).to_string(),
        4 => u32::from_le_bytes(b).to_string(),
        5 => i32::from_le_bytes(b).to_string(),
        6 => f32::from_le_bytes(b).to_string(),
        _ => format!("? (kind {kind:#04x}, bytes {})", to_hex(&b)),
    }
}

/// A Xiaomi-published app image this crate has been checked against.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KnownImage {
    pub file_name: &'static str,
    pub version: FirmwareVersion,
    pub len: usize,
    pub crc32: u32,
    pub sha256: &'static str,
}

/// The app images in Xiaomi's CyberGear resource pack ("CyberGear微电机产品资源包").
pub const KNOWN_IMAGES: &[KnownImage] = &[
    KnownImage {
        file_name: "MCU_Motor_APP_V1.2.1.5_20231122.bin",
        version: FirmwareVersion([1, 2, 1, 5]),
        len: 49_348,
        crc32: 0xB767_E334,
        sha256: "3a3f767a87b64db0f7c341e93209379a69426b7d630e0520300d341b84f77601",
    },
    KnownImage {
        file_name: "MCU_Motor_APP_V1.2.0.0_20230706173914.bin",
        version: FirmwareVersion([1, 2, 0, 0]),
        len: 49_148,
        crc32: 0x3E5E_C22B,
        sha256: "ee2fbd71f9bdde1db63df25817bb64d2650ca29dc86341f5396519e85e10ee48",
    },
];

/// CRC-32 (IEEE 802.3, as `zlib.crc32`).
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

/// Why a file is not a CyberGear app image.
#[derive(Debug, Error, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum ImageError {
    #[error("the file is empty")]
    Empty,
    #[error("{len} bytes is too short for an app image (the version block ends at {min})")]
    TooShort { len: usize, min: usize },
    #[error("{len} bytes is larger than the {max}-byte app area")]
    TooLarge { len: usize, max: usize },
    #[error(
        "initial stack pointer {0:#010x} is not in RAM (0x2000_0000..0x2002_0000): not an app image"
    )]
    BadStackPointer(u32),
    #[error(
        "reset vector {0:#010x} is below the app base 0x0800_2000: this looks like the full factory image \
         (bootloader included), which can only be written with an ST-Link over SWD"
    )]
    FactoryImage(u32),
    #[error(
        "reset vector {vector:#010x} is not a Thumb address inside the image (0x0800_2000..{end:#010x})"
    )]
    BadResetVector { vector: u32, end: u32 },
    #[error("no version string at offset 0x800 (expected e.g. \"1.2.1.5\")")]
    NoVersion,
    #[error(
        "the version tag at offset 0x810 ({tag:02x?}) does not match the version string {version}"
    )]
    VersionTagMismatch {
        version: FirmwareVersion,
        tag: [u8; 5],
    },
}

/// A validated CyberGear app image (`MCU_Motor_APP_*.bin`).
#[derive(Clone, PartialEq, Eq)]
pub struct FirmwareImage {
    bytes: Vec<u8>,
    version: FirmwareVersion,
    build: String,
    crc32: u32,
    sha256: [u8; 32],
}

/// SHA-256 of `bytes`.
pub fn sha256(bytes: &[u8]) -> [u8; 32] {
    use sha2::Digest;
    sha2::Sha256::digest(bytes).into()
}

/// Lower-case hex of `bytes`.
pub fn to_hex(bytes: &[u8]) -> String {
    use fmt::Write;
    bytes.iter().fold(String::new(), |mut s, b| {
        let _ = write!(s, "{b:02x}");
        s
    })
}

impl fmt::Debug for FirmwareImage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("FirmwareImage")
            .field("len", &self.bytes.len())
            .field("version", &self.version)
            .field("build", &self.build)
            .field("crc32", &format_args!("{:#010x}", self.crc32))
            .finish()
    }
}

fn c_string(bytes: &[u8]) -> Option<&str> {
    let end = bytes.iter().position(|&b| b == 0)?;
    let s = std::str::from_utf8(&bytes[..end]).ok()?;
    s.bytes()
        .all(|b| b.is_ascii_graphic() || b == b' ')
        .then_some(s)
}

impl FirmwareImage {
    /// Validate an app image the way the bootloader will use it.
    ///
    /// Checks: size, vector table (stack pointer in RAM as the bootloader
    /// checks it, reset vector inside the image at 0x0800_2000), version
    /// string at 0x800 and the matching binary tag at 0x810. The protocol
    /// has no checksum: this is the only content check before flashing.
    pub fn parse(bytes: Vec<u8>) -> Result<Self, ImageError> {
        let len = bytes.len();
        let min = VERSION_BLOCK_OFFSET + 0x40;
        if len == 0 {
            return Err(ImageError::Empty);
        }
        if len < min {
            return Err(ImageError::TooShort { len, min });
        }
        let word =
            |o: usize| u32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]);
        let sp = word(0);
        if sp & 0x2FFE_0000 != 0x2000_0000 {
            return Err(ImageError::BadStackPointer(sp));
        }
        let reset = word(4);
        let end = APP_BASE_ADDRESS + len as u32;
        if reset < APP_BASE_ADDRESS {
            return Err(ImageError::FactoryImage(reset));
        }
        if reset & 1 == 0 || reset >= end {
            return Err(ImageError::BadResetVector { vector: reset, end });
        }
        if len > MAX_IMAGE_LEN {
            return Err(ImageError::TooLarge {
                len,
                max: MAX_IMAGE_LEN,
            });
        }
        let vb = VERSION_BLOCK_OFFSET;
        let version = c_string(&bytes[vb..vb + 0x10])
            .and_then(FirmwareVersion::parse)
            .ok_or(ImageError::NoVersion)?;
        let tag: [u8; 5] = bytes[vb + 0x10..vb + 0x15].try_into().expect("5 bytes");
        if tag[0] != b'V' || tag[1..] != version.0 {
            return Err(ImageError::VersionTagMismatch { version, tag });
        }
        let date = c_string(&bytes[vb + 0x20..vb + 0x30]).unwrap_or("?");
        let time = c_string(&bytes[vb + 0x30..vb + 0x40]).unwrap_or("?");
        let build = format!("{date} {time}");
        let crc32 = crc32(&bytes);
        let sha256 = sha256(&bytes);
        Ok(Self {
            bytes,
            version,
            build,
            crc32,
            sha256,
        })
    }

    pub fn version(&self) -> FirmwareVersion {
        self.version
    }

    /// Build date and time from the image (`"Nov 22 2023 16:34:14"`).
    pub fn build(&self) -> &str {
        &self.build
    }

    pub fn len(&self) -> usize {
        self.bytes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.bytes.is_empty()
    }

    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    pub fn crc32(&self) -> u32 {
        self.crc32
    }

    /// SHA-256 of the image.
    pub fn sha256(&self) -> [u8; 32] {
        self.sha256
    }

    /// Whether this is the image `k` describes (length, CRC-32 and SHA-256 equal).
    pub fn matches(&self, k: &KnownImage) -> bool {
        k.len == self.bytes.len()
            && k.crc32 == self.crc32
            && k.sha256.eq_ignore_ascii_case(&to_hex(&self.sha256))
    }

    /// The matching entry of [`KNOWN_IMAGES`] ([`matches`](Self::matches)).
    pub fn known(&self) -> Option<&'static KnownImage> {
        KNOWN_IMAGES.iter().find(|k| self.matches(k))
    }

    /// Number of 8-byte data packets.
    pub fn packet_count(&self) -> u32 {
        self.bytes.len().div_ceil(PACKET_LEN) as u32
    }

    /// Data packet `index` (the last one padded with 0xFF, like erased flash).
    pub fn packet(&self, index: u32) -> [u8; 8] {
        let mut p = [0xFF; 8];
        let start = index as usize * PACKET_LEN;
        if start < self.bytes.len() {
            let end = (start + PACKET_LEN).min(self.bytes.len());
            p[..end - start].copy_from_slice(&self.bytes[start..end]);
        }
        p
    }
}

/// Phase of an update, for error reports (what state the motor is in).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OtaStage {
    /// Before anything was sent: the motor runs its app, unchanged.
    Prepare,
    /// `start` sent, not acknowledged: the app may have ignored it (still
    /// running) or the bootloader may still be erasing.
    Start,
    /// Bootloader active, app area erased.
    Info,
    /// Bootloader active, `packet` packets acknowledged.
    Data { packet: u32 },
    /// All packets sent, `end` not acknowledged.
    End,
}

impl OtaStage {
    /// True once the app area may be erased (the motor sits in its bootloader).
    pub fn app_may_be_erased(&self) -> bool {
        !matches!(self, OtaStage::Prepare)
    }
}

impl fmt::Display for OtaStage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            OtaStage::Prepare => write!(f, "prepare"),
            OtaStage::Start => write!(f, "start"),
            OtaStage::Info => write!(f, "info"),
            OtaStage::Data { packet } => write!(f, "data (packet {packet})"),
            OtaStage::End => write!(f, "end"),
        }
    }
}

/// Errors of the firmware helpers.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum FirmwareError {
    /// The CAN interface failed; `stage` is set inside [`flash_image`] (the
    /// motor may then sit in its bootloader), `None` elsewhere.
    #[error(
        "{}CAN transport: {source}",
        .stage.map(|s| format!("stage {s}: ")).unwrap_or_default()
    )]
    Transport {
        stage: Option<OtaStage>,
        source: TransportError,
    },
    #[error("no reply to {what} within {timeout:?}")]
    Timeout { what: String, timeout: Duration },
    #[error("motor still reports mode {mode:?} after the stop request")]
    NotStopped { mode: ModeStatus },
    #[error("stage {stage}: no reply after {attempts} attempts")]
    NoAck { stage: OtaStage, attempts: u32 },
    #[error("stage {stage}: the bootloader refused the frame (expects packet {expected})")]
    Refused { stage: OtaStage, expected: u16 },
    #[error(
        "stage {stage}: the bootloader asked to resume from packet {expected}, beyond the {packets} packets"
    )]
    BadResume {
        stage: OtaStage,
        expected: u16,
        packets: u32,
    },
    #[error("stage {stage}: more than {max} resume requests from the bootloader")]
    TooManyResumes { stage: OtaStage, max: u32 },
    #[error("stage {stage}: aborted")]
    Aborted { stage: OtaStage },
    #[error("the image has {0} packets; the protocol's 16-bit packet index allows 65536")]
    ImageTooLarge(u32),
    #[error("parameter {index:#06x}: unexpected value kind {kind:#04x}")]
    UnexpectedKind { index: u16, kind: u8 },
}

impl From<TransportError> for FirmwareError {
    fn from(source: TransportError) -> Self {
        FirmwareError::Transport {
            stage: None,
            source,
        }
    }
}

impl FirmwareError {
    /// A transport error during `stage` of an update.
    pub fn transport_at(stage: OtaStage, source: TransportError) -> Self {
        FirmwareError::Transport {
            stage: Some(stage),
            source,
        }
    }

    /// The update stage the error happened in (`None` outside [`flash_image`]).
    pub fn stage(&self) -> Option<OtaStage> {
        match self {
            FirmwareError::Transport { stage, .. } => *stage,
            FirmwareError::NoAck { stage, .. }
            | FirmwareError::Refused { stage, .. }
            | FirmwareError::BadResume { stage, .. }
            | FirmwareError::TooManyResumes { stage, .. }
            | FirmwareError::Aborted { stage } => Some(*stage),
            _ => None,
        }
    }
}

/// Discard every frame already received. Returns how many were dropped.
pub fn drain<T: CanTransport + ?Sized>(t: &mut T) -> Result<usize, TransportError> {
    let mut n = 0;
    while n < 100_000 && t.recv(Duration::ZERO)?.is_some() {
        n += 1;
    }
    Ok(n)
}

/// Wait until `pick` accepts a received frame, or `deadline`.
fn wait_for<T, R>(
    t: &mut T,
    deadline: Instant,
    mut pick: impl FnMut(u32, &[u8; 8]) -> Option<R>,
) -> Result<Option<R>, TransportError>
where
    T: CanTransport + ?Sized,
{
    loop {
        let now = Instant::now();
        if now >= deadline {
            return Ok(None);
        }
        if let Some((id, data)) = t.recv(deadline - now)?
            && let Some(r) = pick(id, &data)
        {
            return Ok(Some(r));
        }
    }
}

/// Read the 64-bit MCU UID (communication type 0). Retries until `timeout`.
pub fn read_uid<T: CanTransport + ?Sized>(
    t: &mut T,
    host: u8,
    motor: u8,
    timeout: Duration,
) -> Result<[u8; 8], FirmwareError> {
    let deadline = deadline_after(timeout);
    loop {
        let (id, data) = get_id_request(host, motor);
        t.send(id, &data)?;
        let try_until = deadline_after(Duration::from_millis(100)).min(deadline);
        if let Some(uid) = wait_for(t, try_until, |id, d| parse_get_id_reply(id, d, motor))? {
            return Ok(uid);
        }
        if Instant::now() >= deadline {
            return Err(FirmwareError::Timeout {
                what: format!("get-id (type 0) to motor {motor}"),
                timeout,
            });
        }
    }
}

/// Read a string parameter of the vendor table (type 9, e.g. [`index::APP_CODE_VERSION`])
/// as text (up to the first NUL). See [`read_param_bytes`].
pub fn read_param_string<T: CanTransport + ?Sized>(
    t: &mut T,
    host: u8,
    motor: u8,
    index: u16,
    timeout: Duration,
) -> Result<String, FirmwareError> {
    let buf = read_param_bytes(t, host, motor, index, timeout)?;
    let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
    Ok(String::from_utf8_lossy(&buf[..end]).trim().to_owned())
}

/// Every type-9 reply frame for `index` received within `window` after one
/// request, in arrival order (evidence for `--raw`). Stops early once a
/// complete answer arrived (chunk 3 of a string, or a single-frame value).
pub fn read_param_raw<T: CanTransport + ?Sized>(
    t: &mut T,
    host: u8,
    motor: u8,
    index: u16,
    window: Duration,
) -> Result<Vec<ParamChunk>, FirmwareError> {
    drain(t)?;
    let (id, data) = para_read_request(host, motor, index);
    t.send(id, &data)?;
    let until = deadline_after(window);
    let mut got = Vec::new();
    while let Some(c) = wait_for(t, until, |id, d| {
        parse_para_read_reply(id, d, host, motor).filter(|c| c.index == index)
    })? {
        got.push(c);
        if c.kind != PARAM_KIND_STRING || c.aux == 3 {
            break;
        }
    }
    Ok(got)
}

/// Read the 16 raw bytes of a string parameter (type 9).
///
/// The reply is 4 frames of 4 bytes (16 bytes, NUL padded); byte 3 of each
/// frame is its chunk number (0-3). Chunks are taken in sequence: one out of
/// sequence (e.g. the tail of an earlier, timed-out answer) restarts the
/// assembly, at that chunk if it is chunk 0. Retries until `timeout`.
/// Version parameters can be binary ([`VersionTag`], [`decode_version_field`]).
pub fn read_param_bytes<T: CanTransport + ?Sized>(
    t: &mut T,
    host: u8,
    motor: u8,
    index: u16,
    timeout: Duration,
) -> Result<[u8; 16], FirmwareError> {
    let deadline = deadline_after(timeout);
    loop {
        let (id, data) = para_read_request(host, motor, index);
        t.send(id, &data)?;
        let try_until = deadline_after(Duration::from_millis(200)).min(deadline);
        let mut buf = [0u8; 16];
        let mut next = 0u8;
        while next < 4 {
            let chunk = wait_for(t, try_until, |id, d| {
                parse_para_read_reply(id, d, host, motor).filter(|c| c.index == index)
            })?;
            let Some(c) = chunk else { break };
            if c.kind != PARAM_KIND_STRING {
                return Err(FirmwareError::UnexpectedKind {
                    index,
                    kind: c.kind,
                });
            }
            next = if c.aux == next {
                next + 1
            } else if c.aux == 0 {
                1
            } else {
                0
            };
            if next > 0 {
                let o = usize::from(next - 1) * 4;
                buf[o..o + 4].copy_from_slice(&c.bytes);
            }
        }
        if next == 4 {
            return Ok(buf);
        }
        if Instant::now() >= deadline {
            return Err(FirmwareError::Timeout {
                what: format!("parameter {index:#06x} (type 9) from motor {motor}"),
                timeout,
            });
        }
    }
}

/// What a motor reports about its firmware.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FirmwareInfo {
    pub uid: [u8; 8],
    /// `AppCodeVersion` (0x1003), decoded as text or binary tag; `None` if
    /// the firmware does not answer type 9.
    pub app_version: Option<String>,
    /// `AppBuildDate` + `AppBuildTime`.
    pub app_build: Option<String>,
    /// `BootCodeVersion` (0x1000), decoded (it is a binary [`VersionTag`] on
    /// every motor seen so far, e.g. `0.1.5.1`).
    pub boot_version: Option<String>,
    /// The bootloader's tag when 0x1000 was binary.
    pub boot_tag: Option<VersionTag>,
    /// `BootBuildDate` + `BootBuildTime`.
    pub boot_build: Option<String>,
}

impl FirmwareInfo {
    /// The parsed app version.
    pub fn app_version(&self) -> Option<FirmwareVersion> {
        self.app_version.as_deref().and_then(FirmwareVersion::parse)
    }

    /// Whether the app is known to support `mechPos` (0x7019) & co (`None` = unknown).
    pub fn supports_mechpos(&self) -> Option<bool> {
        self.app_version().map(|v| v >= MECHPOS_MIN_VERSION)
    }

    /// The verified bootloader this motor runs: tag version, tag stamp and
    /// the reported build date + time must all match.
    pub fn known_bootloader(&self) -> Option<&'static KnownBootloader> {
        let tag = self.boot_tag?;
        KNOWN_BOOTLOADERS.iter().find(|k| {
            tag.version == k.version
                && tag.stamp == Some(k.stamp)
                && self.boot_build.as_deref() == Some(k.build)
        })
    }

    /// What an update from this state relies on without having been verified
    /// (empty: bootloader and app are builds whose update code was checked).
    pub fn ota_risks(&self) -> Vec<OtaRisk> {
        let mut v = Vec::new();
        match &self.boot_version {
            None => v.push(OtaRisk::BootloaderUnknown),
            Some(b) if self.known_bootloader().is_none() => v.push(OtaRisk::BootloaderUnverified {
                version: b.clone(),
                build: self.boot_build.clone(),
            }),
            Some(_) => {}
        }
        if self.app_version().is_none_or(|a| a < OTA_VERIFIED_APP_MIN) {
            v.push(OtaRisk::AppUnverified {
                version: self.app_version.clone(),
            });
        }
        v
    }
}

/// Read the UID (required) and the version strings (optional: older firmware
/// may not answer type 9). Read-only; the motor's state is not changed.
pub fn read_firmware_info<T: CanTransport + ?Sized>(
    t: &mut T,
    host: u8,
    motor: u8,
    timeout: Duration,
) -> Result<FirmwareInfo, FirmwareError> {
    drain(t)?;
    let uid = read_uid(t, host, motor, timeout)?;
    let mut raw = |index: u16| -> Result<Option<[u8; 16]>, FirmwareError> {
        match read_param_bytes(t, host, motor, index, timeout) {
            Ok(v) => Ok(Some(v)),
            Err(FirmwareError::Timeout { .. } | FirmwareError::UnexpectedKind { .. }) => Ok(None),
            Err(e) => Err(e),
        }
    };
    let text = |b: Option<[u8; 16]>| b.map(|b| decode_version_field(&b).0);
    let app_version = text(raw(index::APP_CODE_VERSION)?);
    let app_build = if app_version.is_some() {
        join(
            text(raw(index::APP_BUILD_DATE)?),
            text(raw(index::APP_BUILD_TIME)?),
        )
    } else {
        None
    };
    let boot = if app_version.is_some() {
        raw(index::BOOT_CODE_VERSION)?.map(|b| decode_version_field(&b))
    } else {
        None
    };
    let boot_build = if boot.is_some() {
        join(
            text(raw(index::BOOT_BUILD_DATE)?),
            text(raw(index::BOOT_BUILD_TIME)?),
        )
    } else {
        None
    };
    let (boot_version, boot_tag) = match boot {
        Some((v, tag)) => (Some(v), tag),
        None => (None, None),
    };
    Ok(FirmwareInfo {
        uid,
        app_version,
        app_build,
        boot_version,
        boot_tag,
        boot_build,
    })
}

fn join(a: Option<String>, b: Option<String>) -> Option<String> {
    match (a, b) {
        (Some(a), Some(b)) => Some(format!("{a} {b}")),
        (a, b) => a.or(b),
    }
}

/// Send stop (type 4) until the motor's feedback reports [`ModeStatus::Reset`]
/// (not energised). Returns that feedback.
pub fn stop_confirmed<T: CanTransport + ?Sized>(
    t: &mut T,
    host: u8,
    motor: u8,
    timeout: Duration,
) -> Result<MotorFeedback, FirmwareError> {
    let deadline = deadline_after(timeout);
    let mut last = None;
    loop {
        let (id, data) = stop_request(host, motor);
        t.send(id, &data)?;
        let try_until = deadline_after(Duration::from_millis(50)).min(deadline);
        while let Some(f) = wait_for(t, try_until, |id, d| parse_feedback(id, d, host, motor))? {
            if f.mode == ModeStatus::Reset {
                return Ok(f);
            }
            last = Some(f.mode);
        }
        if Instant::now() >= deadline {
            return Err(match last {
                Some(mode) => FirmwareError::NotStopped { mode },
                None => FirmwareError::Timeout {
                    what: format!("stop (type 4) to motor {motor}"),
                    timeout,
                },
            });
        }
    }
}

/// Timing of [`flash_image`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OtaOptions {
    /// How long to wait for the `start` acknowledgement (the bootloader
    /// backs up and erases flash first; Xiaomi's tool waits 60 s).
    pub start_timeout: Duration,
    /// Interval between `start` frames while waiting. Normal update: about a
    /// second. Recovery (motor power-cycled while waiting, the bootloader
    /// listens only briefly at power-up): a few milliseconds.
    pub start_resend: Duration,
    /// Wait for the acknowledgement of an info or data frame.
    pub ack_timeout: Duration,
    /// Re-sends of one frame without an answer before giving up.
    pub max_retries: u32,
    /// Resume requests (refused data frames) tolerated in total.
    pub max_resumes: u32,
    /// Wait for the `end` acknowledgement.
    pub end_timeout: Duration,
}

impl Default for OtaOptions {
    fn default() -> Self {
        Self {
            start_timeout: Duration::from_secs(60),
            start_resend: Duration::from_secs(1),
            ack_timeout: Duration::from_millis(250),
            max_retries: 8,
            max_resumes: 200,
            end_timeout: Duration::from_secs(2),
        }
    }
}

/// Progress of [`flash_image`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OtaEvent {
    /// First `start` frame sent.
    StartSent,
    /// The bootloader acknowledged `start` (app area erased) after `elapsed`.
    BootloaderReady { elapsed: Duration },
    /// The image description was accepted.
    InfoAccepted { len: u32, packets: u32 },
    /// `done` of `total` packets acknowledged (reported every 1/50th and at the end).
    Progress { done: u32, total: u32 },
    /// No answer to a frame: re-sent.
    Retry { stage: OtaStage, attempt: u32 },
    /// The bootloader asked to resume from `expected` (we were at `at`).
    Resume { at: u32, expected: u32 },
    /// The bootloader accepted `end` and boots the new app.
    Finished,
}

/// Summary of a successful [`flash_image`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OtaReport {
    pub packets: u32,
    pub retries: u32,
    pub resumes: u32,
    pub elapsed: Duration,
}

/// Re-sends of an info, data or end frame refused with
/// [`TransportError::TxQueueFull`] before the update fails (a full queue
/// drains within a few frame times; a longer jam is a bus problem).
pub const TX_QUEUE_FULL_RETRIES: u32 = 5;

/// Send an OTA frame, retrying a briefly full transmit queue; errors carry `stage`.
fn send_ota<T: CanTransport + ?Sized>(
    t: &mut T,
    (id, data): RawFrame,
    stage: OtaStage,
) -> Result<(), FirmwareError> {
    let mut attempt = 0;
    loop {
        match t.send(id, &data) {
            Ok(()) => return Ok(()),
            Err(TransportError::TxQueueFull) if attempt < TX_QUEUE_FULL_RETRIES => {
                attempt += 1;
                std::thread::sleep(Duration::from_millis(2 * u64::from(attempt)));
            }
            Err(e) => return Err(FirmwareError::transport_at(stage, e)),
        }
    }
}

/// Write `image` to `motor` with the OTA protocol (see the module docs).
///
/// `uid` must be the motor's MCU UID ([`read_uid`]): the app ignores `start`
/// otherwise. The motor should be stopped first ([`stop_confirmed`]).
/// `abort` is checked between frames. On error, [`FirmwareError::stage`]
/// says what state the motor was left in (transport errors included).
///
/// One data frame is in flight. A refusal naming the packet just sent as the
/// expected one cannot answer that packet: it is the late answer to an
/// earlier re-send (its ack came after the ack timeout) and is skipped, so a
/// late ack never shifts the replies against the packets.
pub fn flash_image<T: CanTransport + ?Sized>(
    t: &mut T,
    motor: u8,
    uid: [u8; 8],
    image: &FirmwareImage,
    opts: &OtaOptions,
    abort: &AtomicBool,
    mut progress: impl FnMut(OtaEvent),
) -> Result<OtaReport, FirmwareError> {
    let began = Instant::now();
    let packets = image.packet_count();
    if packets > u32::from(u16::MAX) + 1 {
        return Err(FirmwareError::ImageTooLarge(packets));
    }
    let aborted = |stage| -> Result<(), FirmwareError> {
        if abort.load(Ordering::SeqCst) {
            Err(FirmwareError::Aborted { stage })
        } else {
            Ok(())
        }
    };
    let at = |stage| move |e| FirmwareError::transport_at(stage, e);
    aborted(OtaStage::Prepare)?;
    drain(t).map_err(at(OtaStage::Prepare))?;

    // start: the app resets into the bootloader, which erases and then acks
    let stage = OtaStage::Start;
    let deadline = deadline_after(opts.start_timeout);
    let mut first = true;
    loop {
        aborted(stage)?;
        let (id, data) = ota_start_frame(motor, uid);
        match t.send(id, &data) {
            Ok(()) => {}
            // recovery spam to a powered-off motor fills the queue: keep trying
            Err(TransportError::TxQueueFull | TransportError::BusOff) if !first => {}
            Err(e) => return Err(at(stage)(e)),
        }
        if first {
            progress(OtaEvent::StartSent);
            first = false;
        }
        let try_until = deadline_after(opts.start_resend).min(deadline);
        match wait_for(t, try_until, |id, d| {
            parse_ota_reply(id, d, TYPE_OTA_START, motor)
        })
        .map_err(at(stage))?
        {
            Some(OtaReply::Accepted) => break,
            Some(OtaReply::Refused { expected }) => {
                return Err(FirmwareError::Refused { stage, expected });
            }
            None if Instant::now() >= deadline => {
                return Err(FirmwareError::NoAck { stage, attempts: 0 });
            }
            None => {}
        }
    }
    progress(OtaEvent::BootloaderReady {
        elapsed: began.elapsed(),
    });

    let mut retries = 0u32;
    // info
    let stage = OtaStage::Info;
    let frame = ota_info_frame(motor, image.len() as u32, packets);
    let mut attempt = 0;
    loop {
        aborted(stage)?;
        send_ota(t, frame, stage)?;
        match wait_for(t, deadline_after(opts.ack_timeout), |id, d| {
            parse_ota_reply(id, d, TYPE_OTA_INFO, motor)
        })
        .map_err(at(stage))?
        {
            Some(OtaReply::Accepted) => break,
            Some(OtaReply::Refused { expected }) => {
                return Err(FirmwareError::Refused { stage, expected });
            }
            None => {
                attempt += 1;
                retries += 1;
                if attempt > opts.max_retries {
                    return Err(FirmwareError::NoAck {
                        stage,
                        attempts: attempt,
                    });
                }
                progress(OtaEvent::Retry { stage, attempt });
            }
        }
    }
    progress(OtaEvent::InfoAccepted {
        len: image.len() as u32,
        packets,
    });

    // data: one frame in flight; a refusal carries the index the bootloader expects
    let step = (packets / 50).max(1);
    let mut next = 0u32;
    let mut resumes = 0u32;
    let mut attempt = 0;
    while next < packets {
        let stage = OtaStage::Data { packet: next };
        aborted(stage)?;
        send_ota(
            t,
            ota_data_frame(motor, next as u16, image.packet(next)),
            stage,
        )?;
        // (a refusal expecting the packet just sent is a stale one: skipped)
        let stale = OtaReply::Refused {
            expected: next as u16,
        };
        match wait_for(t, deadline_after(opts.ack_timeout), |id, d| {
            parse_ota_reply(id, d, TYPE_OTA_DATA, motor).filter(|r| *r != stale)
        })
        .map_err(at(stage))?
        {
            Some(OtaReply::Accepted) => {
                next += 1;
                attempt = 0;
                if next.is_multiple_of(step) || next == packets {
                    progress(OtaEvent::Progress {
                        done: next,
                        total: packets,
                    });
                }
            }
            Some(OtaReply::Refused { expected }) => {
                let expected32 = u32::from(expected);
                if expected32 > packets {
                    return Err(FirmwareError::BadResume {
                        stage,
                        expected,
                        packets,
                    });
                }
                resumes += 1;
                if resumes > opts.max_resumes {
                    return Err(FirmwareError::TooManyResumes {
                        stage,
                        max: opts.max_resumes,
                    });
                }
                progress(OtaEvent::Resume {
                    at: next,
                    expected: expected32,
                });
                next = expected32;
                attempt = 0;
            }
            None => {
                attempt += 1;
                retries += 1;
                if attempt > opts.max_retries {
                    return Err(FirmwareError::NoAck {
                        stage,
                        attempts: attempt,
                    });
                }
                progress(OtaEvent::Retry { stage, attempt });
            }
        }
    }

    // end
    let stage = OtaStage::End;
    let frame = ota_end_frame(motor, packets);
    let mut attempt = 0;
    loop {
        aborted(stage)?;
        send_ota(t, frame, stage)?;
        match wait_for(t, deadline_after(opts.end_timeout), |id, d| {
            parse_ota_reply(id, d, TYPE_OTA_END, motor)
        })
        .map_err(at(stage))?
        {
            Some(OtaReply::Accepted) => break,
            Some(OtaReply::Refused { expected }) => {
                return Err(FirmwareError::Refused { stage, expected });
            }
            None => {
                attempt += 1;
                retries += 1;
                if attempt > opts.max_retries.min(3) {
                    return Err(FirmwareError::NoAck {
                        stage,
                        attempts: attempt,
                    });
                }
                progress(OtaEvent::Retry { stage, attempt });
            }
        }
    }
    progress(OtaEvent::Finished);
    Ok(OtaReport {
        packets,
        retries,
        resumes,
        elapsed: began.elapsed(),
    })
}

#[cfg(test)]
mod tests;
