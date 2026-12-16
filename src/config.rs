//! Communication-type-8 configuration writes (the `0x2xxx` parameter table
//! used by Xiaomi's PC tool), with persist-to-flash and read-back verify.
//!
//! See `docs/type8.md` for the reverse-engineered protocol and the firmware
//! evidence. In short, a type-8 write frame is:
//!
//! ```text
//! id   : bits 24-28 = 8 · bits 16-17 = mode · bits 8-15 = host · bits 0-7 = motor
//! data : [index u16 LE][kind][word seq][value u32 LE]
//! ```
//!
//! `mode` is `0` (write) or `1` (write+save). The firmware also defines mode
//! `2` (save only) and mode `3` (**factory reset + reboot**); this module can
//! represent **neither** — the mode byte is derived from a `bool`, so the only
//! values it can ever put on the wire are `0` and `1`.
//!
//! The CAN baud rate is **not** reachable here: it is not a `0x2xxx` register
//! (it is set by communication type 22, which this module never sends), and
//! the flash save re-persists the current baud byte unchanged. See
//! [`write_config_param`].

use crate::firmware::{
    CONFIG_TABLE_BASE, CONFIG_TABLE_V12, ext_id, para_read_request, parse_para_read_reply, split_id,
};
use crate::proto::ConfigValue;
use crate::transport::{CanTransport, TransportError, deadline_after};
use std::time::{Duration, Instant};
use thiserror::Error;

/// Communication type of a configuration write / its reply.
const COMM_CONFIG_WRITE: u8 = 8;
/// Communication type of a single-parameter read. App 1.2.1.5 answers it only for the runtime
/// parameters `0x7000..=0x7020`: for a `0x2xxx` register it replies with 0, so configuration
/// registers are read with the vendor table read (type 9, [`read_config_param`]).
#[cfg(test)]
const COMM_READ_PARAM: u8 = 17;

/// CAN_ID register (`0x200A`): changing it breaks communication — refused.
pub const INDEX_CAN_ID: u16 = 0x200A;
/// CAN_MASTER register (`0x200B`): changing it breaks communication — refused.
pub const INDEX_CAN_MASTER: u16 = 0x200B;
/// motor_index register (`0x2009`): its RAM slot (`0x20000295`) is the same byte as the baud code
/// written by type 22 (`param struct + 0xC9`), so saving it could change the CAN baud rate after a
/// reboot — refused.
pub const INDEX_MOTOR_INDEX: u16 = 0x2009;
/// CAN_TIMEOUT register (`0x200C`), uint32.
pub const INDEX_CAN_TIMEOUT: u16 = 0x200C;

/// Default wait for the type-8 write/save reply. Generous: a `save=true`
/// write erases and reprograms the parameter flash before replying.
pub const DEFAULT_WRITE_TIMEOUT: Duration = Duration::from_millis(500);
/// Default wait for the type-9 read-back reply.
pub const DEFAULT_READBACK_TIMEOUT: Duration = Duration::from_millis(100);

/// Why a [`write_config_param`] call failed.
#[derive(Error, Debug)]
#[non_exhaustive]
pub enum ConfigError {
    /// Transport error (bus-off, queue full, ...).
    #[error("transport error: {0}")]
    Transport(#[from] TransportError),
    /// The index is not a writable `0x2000..=0x2019` configuration register.
    #[error("index {0:#06x} is not a 0x2000..=0x2019 configuration register")]
    IndexOutOfRange(u16),
    /// A CAN identity register (`CAN_ID`/`CAN_MASTER`) that this writer refuses.
    #[error("register {0:#06x} is a CAN identity register and must not be changed here")]
    RefusedRegister(u16),
    /// The value's width/type does not match the register's declared kind.
    #[error("register {index:#06x} expects kind {expected} but value is kind {got}")]
    TypeMismatch { index: u16, expected: u8, got: u8 },
    /// A floating-point value that is NaN or infinite.
    #[error("register {0:#06x}: value is not finite")]
    NonFinite(u16),
    /// The motor rejected the write with a non-zero status (see [`ConfigStatus`]).
    #[error("register {index:#06x} write rejected by motor: {status}")]
    Rejected { index: u16, status: ConfigStatus },
    /// No reply arrived within the timeout.
    #[error("timed out waiting for the motor's reply")]
    Timeout,
    /// A type-9 reply whose kind byte is not the register's kind.
    #[error("register {index:#06x} read: kind {got}, expected kind {expected}")]
    UnexpectedKind { index: u16, expected: u8, got: u8 },
    /// The value read back differs from the value written.
    #[error("read-back mismatch: wrote {wrote:?}, read {read:?}")]
    VerifyMismatch { wrote: ConfigValue, read: ConfigValue },
}

/// Status returned in bits 18-21 of a type-8 reply (`fn config_write
/// @0x08009ae4`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ConfigStatus {
    /// Offset ≥ group bound (index out of range).
    OutOfRange,
    /// Read-only parameter group.
    ReadOnlyGroup,
    /// `data[2]` kind does not match the register's declared kind.
    KindMismatch,
    /// `data[3]` word sequence not the expected next one.
    SequenceMismatch,
    /// Word sequence ≥ the register's word count.
    SequenceOverflow,
    /// Applying the value failed.
    ApplyFailed,
    /// Write blocked because the motor is running.
    WriteBlockedWhileRunning,
    /// A flash save is already in progress.
    SaveBusy,
    /// The flash save failed.
    SaveFailed,
    /// The motor reported a bad mode (≥ 4).
    BadMode,
    /// A status code this crate does not recognise.
    Unknown(u8),
}

impl ConfigStatus {
    fn from_code(code: u8) -> Self {
        match code {
            1 => Self::OutOfRange,
            2 => Self::ReadOnlyGroup,
            3 => Self::KindMismatch,
            4 => Self::SequenceMismatch,
            5 => Self::SequenceOverflow,
            6 => Self::ApplyFailed,
            7 => Self::WriteBlockedWhileRunning,
            8 => Self::SaveBusy,
            9 => Self::SaveFailed,
            10 => Self::BadMode,
            other => Self::Unknown(other),
        }
    }
}

impl std::fmt::Display for ConfigStatus {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = match self {
            Self::OutOfRange => "index out of range",
            Self::ReadOnlyGroup => "read-only group",
            Self::KindMismatch => "kind mismatch",
            Self::SequenceMismatch => "word-sequence mismatch",
            Self::SequenceOverflow => "word-sequence overflow",
            Self::ApplyFailed => "apply failed",
            Self::WriteBlockedWhileRunning => "blocked (motor running)",
            Self::SaveBusy => "save busy",
            Self::SaveFailed => "save failed",
            Self::BadMode => "bad mode",
            Self::Unknown(c) => return write!(f, "unknown status {c}"),
        };
        f.write_str(s)
    }
}

/// The firmware kind byte of configuration register `index`, or `None` if the
/// index is not a `0x2000..=0x2019` register (from `CONFIG_TABLE_V12`).
pub fn config_register_kind(index: u16) -> Option<u8> {
    let offset = index.checked_sub(CONFIG_TABLE_BASE)? as usize;
    CONFIG_TABLE_V12.get(offset).map(|&(_, kind)| kind)
}

/// The firmware kind a [`ConfigValue`] variant encodes
/// (0=u8, 2=u16, 3=i16, 4=u32, 6=f32).
fn value_kind(value: &ConfigValue) -> u8 {
    match value {
        ConfigValue::U8(_) => 0,
        ConfigValue::U16(_) => 2,
        ConfigValue::I16(_) => 3,
        ConfigValue::U32(_) => 4,
        ConfigValue::F32(_) => 6,
    }
}

/// Decode read-back bytes 4-7 into a [`ConfigValue`] of the register's kind.
fn config_value_of_kind(kind: u8, b: [u8; 4]) -> Option<ConfigValue> {
    Some(match kind {
        0 => ConfigValue::U8(b[0]),
        2 => ConfigValue::U16(u16::from_le_bytes([b[0], b[1]])),
        3 => ConfigValue::I16(i16::from_le_bytes([b[0], b[1]])),
        4 => ConfigValue::U32(u32::from_le_bytes(b)),
        6 => ConfigValue::F32(f32::from_le_bytes(b)),
        _ => return None,
    })
}

/// Read a `0x2000..=0x2019` configuration register with the vendor table read
/// (communication type 9), decoded by the register's kind.
///
/// Type 17 cannot be used: app 1.2.1.5 answers it for `0x2xxx` with 0 (it only
/// serves the runtime parameters `0x7000..=0x7020`). The type-9 reply is a
/// sequence of frames `[index LE][kind][chunk][4 bytes]`; the value is in
/// chunk 0 (e.g. CAN_ID 64: `0a 20 00 00 40 01 fd 00`), the later chunks are
/// ignored. One request; waits up to `timeout` ([`ConfigError::Timeout`]).
pub fn read_config_param<T: CanTransport + ?Sized>(
    transport: &mut T,
    motor_id: u8,
    host_id: u8,
    index: u16,
    timeout: Duration,
) -> Result<ConfigValue, ConfigError> {
    let kind = config_register_kind(index).ok_or(ConfigError::IndexOutOfRange(index))?;
    let (id, data) = para_read_request(host_id, motor_id, index);
    transport.send(id, &data)?;
    let chunk = poll_until(transport, timeout, |rid, rdata| {
        parse_para_read_reply(rid, &rdata, host_id, motor_id).filter(|c| c.index == index && c.aux == 0)
    })?;
    if chunk.kind != kind {
        return Err(ConfigError::UnexpectedKind {
            index,
            expected: kind,
            got: chunk.kind,
        });
    }
    config_value_of_kind(kind, chunk.bytes).ok_or(ConfigError::IndexOutOfRange(index))
}

/// Write a `0x2xxx` configuration register over communication type 8, then
/// read it back (type 9, [`read_config_param`]) to confirm. See [`write_config_param_timeout`]; this
/// uses [`DEFAULT_WRITE_TIMEOUT`] / [`DEFAULT_READBACK_TIMEOUT`].
///
/// `save = true` persists the value to the motor's parameter flash (firmware
/// mode 1, write+save). `save = false` writes the live value only (mode 0).
///
/// Refuses anything outside `0x2000..=0x2019`, and the CAN identity registers
/// `CAN_ID`/`CAN_MASTER`. The CAN baud rate cannot be changed by this call.
/// Returns the value read back from the motor.
pub fn write_config_param<T: CanTransport>(
    transport: &mut T,
    motor_id: u8,
    host_id: u8,
    index: u16,
    value: ConfigValue,
    save: bool,
) -> Result<ConfigValue, ConfigError> {
    write_config_param_timeout(
        transport,
        motor_id,
        host_id,
        index,
        value,
        save,
        DEFAULT_WRITE_TIMEOUT,
        DEFAULT_READBACK_TIMEOUT,
    )
}

/// [`write_config_param`] with explicit reply timeouts.
#[allow(clippy::too_many_arguments)]
pub fn write_config_param_timeout<T: CanTransport>(
    transport: &mut T,
    motor_id: u8,
    host_id: u8,
    index: u16,
    value: ConfigValue,
    save: bool,
    write_timeout: Duration,
    readback_timeout: Duration,
) -> Result<ConfigValue, ConfigError> {
    // 1. Validate the index and the value's type *before* sending anything.
    let kind = config_register_kind(index).ok_or(ConfigError::IndexOutOfRange(index))?;
    if index == INDEX_CAN_ID || index == INDEX_CAN_MASTER || index == INDEX_MOTOR_INDEX {
        return Err(ConfigError::RefusedRegister(index));
    }
    let got_kind = value_kind(&value);
    if got_kind != kind {
        return Err(ConfigError::TypeMismatch {
            index,
            expected: kind,
            got: got_kind,
        });
    }
    if let ConfigValue::F32(v) = value
        && !v.is_finite()
    {
        return Err(ConfigError::NonFinite(index));
    }

    // 2. Build the type-8 frame. `mode` comes from a bool: it is only ever 0
    //    (write) or 1 (write+save) — never 2 (save-only) or 3 (factory reset).
    let mode = u8::from(save);
    let data_area = u16::from(host_id) | (u16::from(mode) << 8);
    let id = ext_id(COMM_CONFIG_WRITE, data_area, motor_id);
    let value_bytes = value.to_bytes();
    let index_bytes = index.to_le_bytes();
    let data = [
        index_bytes[0],
        index_bytes[1],
        kind,
        0, // first (and only) 32-bit word
        value_bytes[0],
        value_bytes[1],
        value_bytes[2],
        value_bytes[3],
    ];
    transport.send(id, &data)?;

    // 3. Wait for the type-8 reply and check its status (bits 18-21).
    let status = poll_until(transport, write_timeout, |rid, _| {
        let (ty, area, target) = split_id(rid);
        (ty == COMM_CONFIG_WRITE && target == host_id && (area & 0xFF) as u8 == motor_id)
            .then_some(((area >> 10) & 0xF) as u8)
    })?;
    if status != 0 {
        return Err(ConfigError::Rejected {
            index,
            status: ConfigStatus::from_code(status),
        });
    }

    // 4. Read the value back (type 9: type 17 answers 0 for 0x2xxx) and verify it.
    let read = read_config_param(transport, motor_id, host_id, index, readback_timeout)?;
    if read != value {
        return Err(ConfigError::VerifyMismatch { wrote: value, read });
    }
    Ok(read)
}

/// Receive frames until `pick` returns a value or the timeout expires.
fn poll_until<T: CanTransport + ?Sized, R>(
    transport: &mut T,
    timeout: Duration,
    mut pick: impl FnMut(u32, [u8; 8]) -> Option<R>,
) -> Result<R, ConfigError> {
    let deadline = deadline_after(timeout);
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if let Some((id, data)) = transport.recv(remaining)?
            && let Some(value) = pick(id, data)
        {
            return Ok(value);
        }
        if Instant::now() >= deadline {
            return Err(ConfigError::Timeout);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transport::mock::MockTransport;

    const HOST: u8 = 1;
    const MOTOR: u8 = 0x7F;
    const T: Duration = Duration::from_millis(20);

    fn setup() -> MockTransport {
        MockTransport::new()
    }

    /// A type-8 reply with the given mode/status, addressed to the host.
    fn write_reply(status: u8, mode: u8) -> (u32, [u8; 8]) {
        let id = (u32::from(COMM_CONFIG_WRITE) << 24)
            | (u32::from(status) << 18)
            | (u32::from(mode) << 16)
            | (u32::from(MOTOR) << 8)
            | u32::from(HOST);
        (id, [0; 8])
    }

    /// A type-17 read reply carrying `bytes` for `index`.
    fn read_reply(index: u16, bytes: [u8; 4]) -> (u32, [u8; 8]) {
        let id = ext_id(COMM_READ_PARAM, u16::from(MOTOR), HOST);
        let i = index.to_le_bytes();
        (id, [i[0], i[1], 0, 0, bytes[0], bytes[1], bytes[2], bytes[3]])
    }

    /// Answer reads of `index` like app 1.2.1.5 does: type 17 (runtime parameters only) with 0,
    /// type 9 with the 4-frame table read (chunk 0 holds the value; chunks 1-3 other bytes).
    fn answer_reads(mock: &MockTransport, index: u16, bytes: [u8; 4]) {
        mock.reply_on_send(
            ext_id(COMM_READ_PARAM, u16::from(HOST), MOTOR),
            [read_reply(index, [0; 4])],
        );
        mock.reply_on_send(ext_id(9, u16::from(HOST), MOTOR), type9_reply(index, bytes));
    }

    /// The type-9 frames for `index` (kind from the table), chunk 0 carrying `bytes`.
    fn type9_reply(index: u16, bytes: [u8; 4]) -> Vec<(u32, [u8; 8])> {
        let id = ext_id(9, u16::from(MOTOR), HOST);
        let i = index.to_le_bytes();
        let kind = config_register_kind(index).unwrap();
        let mut v = vec![(id, [i[0], i[1], kind, 0, bytes[0], bytes[1], bytes[2], bytes[3]])];
        for c in 1..4u8 {
            v.push((id, [i[0], i[1], kind, c, 0xA5, 0x5A, c, 0xFD]));
        }
        v
    }

    fn write_id(mode: u8) -> u32 {
        ext_id(COMM_CONFIG_WRITE, u16::from(HOST) | (u16::from(mode) << 8), MOTOR)
    }

    fn call(
        mock: &MockTransport,
        index: u16,
        value: ConfigValue,
        save: bool,
    ) -> Result<ConfigValue, ConfigError> {
        let mut bus = mock.clone();
        write_config_param_timeout(&mut bus, MOTOR, HOST, index, value, save, T, T)
    }

    #[test]
    fn write_without_save_builds_the_mode0_type8_frame() {
        let mock = setup();
        mock.reply_on_send(write_id(0), [write_reply(0, 0)]);
        answer_reads(&mock, INDEX_CAN_TIMEOUT, 20000u32.to_le_bytes());
        let got = call(&mock, INDEX_CAN_TIMEOUT, ConfigValue::U32(20000), false).unwrap();
        assert_eq!(got, ConfigValue::U32(20000));
        let sent = mock.sent();
        // index 0x200C, kind 4, seq 0, value 20000 = 0x4E20 LE
        assert_eq!(sent[0], (write_id(0), [0x0C, 0x20, 0x04, 0x00, 0x20, 0x4E, 0x00, 0x00]));
        // mode bits (id>>16)&3 must be 0
        assert_eq!((sent[0].0 >> 16) & 0x3, 0);
    }

    #[test]
    fn write_with_save_sets_mode_bit_1() {
        let mock = setup();
        mock.reply_on_send(write_id(1), [write_reply(0, 1)]);
        answer_reads(&mock, INDEX_CAN_TIMEOUT, 20000u32.to_le_bytes());
        let got = call(&mock, INDEX_CAN_TIMEOUT, ConfigValue::U32(20000), true).unwrap();
        assert_eq!(got, ConfigValue::U32(20000));
        let sent = mock.sent();
        assert_eq!((sent[0].0 >> 16) & 0x3, 1, "mode must be 1 (write+save)");
        // the read-back request (type 9: type 17 answers 0 for 0x2xxx) is the second frame
        assert_eq!(split_id(sent[1].0).0, 9);
        assert_eq!(sent[1].1[..2], [0x0C, 0x20]);
    }

    // The core safety property: no combination of inputs can ever emit a
    // save-only (mode 2) or factory-reset (mode 3) frame.
    #[test]
    fn no_frame_can_select_save_only_or_factory_reset() {
        for save in [false, true] {
            let mock = setup();
            let mode = u8::from(save);
            mock.reply_on_send(write_id(mode), [write_reply(0, mode)]);
            answer_reads(&mock, INDEX_CAN_TIMEOUT, 1u32.to_le_bytes());
            call(&mock, INDEX_CAN_TIMEOUT, ConfigValue::U32(1), save).unwrap();
            for (id, _) in mock.sent() {
                if split_id(id).0 == COMM_CONFIG_WRITE {
                    let m = (id >> 16) & 0x3;
                    assert!(m == 0 || m == 1, "mode {m} must be 0 or 1, never 2/3");
                }
            }
        }
    }

    #[test]
    fn save_busy_status_is_reported() {
        let mock = setup();
        mock.reply_on_send(write_id(1), [write_reply(8, 1)]);
        let r = call(&mock, INDEX_CAN_TIMEOUT, ConfigValue::U32(20000), true);
        assert!(
            matches!(
                r,
                Err(ConfigError::Rejected {
                    index: INDEX_CAN_TIMEOUT,
                    status: ConfigStatus::SaveBusy
                })
            ),
            "{r:?}"
        );
        // no read-back after a rejected write
        assert_eq!(mock.sent().len(), 1);
    }

    #[test]
    fn save_failed_status_is_reported() {
        let mock = setup();
        mock.reply_on_send(write_id(1), [write_reply(9, 1)]);
        let r = call(&mock, INDEX_CAN_TIMEOUT, ConfigValue::U32(20000), true);
        assert!(
            matches!(
                r,
                Err(ConfigError::Rejected {
                    index: INDEX_CAN_TIMEOUT,
                    status: ConfigStatus::SaveFailed
                })
            ),
            "{r:?}"
        );
    }

    #[test]
    fn kind_mismatch_and_other_statuses_map() {
        let mock = setup();
        mock.reply_on_send(write_id(0), [write_reply(3, 0)]);
        let r = call(&mock, INDEX_CAN_TIMEOUT, ConfigValue::U32(1), false);
        assert!(matches!(
            r,
            Err(ConfigError::Rejected {
                status: ConfigStatus::KindMismatch,
                ..
            })
        ));
    }

    #[test]
    fn refuses_can_id_and_can_master_without_sending() {
        for index in [INDEX_CAN_ID, INDEX_CAN_MASTER, INDEX_MOTOR_INDEX] {
            let mock = setup();
            let r = call(&mock, index, ConfigValue::U8(42), true);
            assert!(
                matches!(r, Err(ConfigError::RefusedRegister(i)) if i == index),
                "{r:?}"
            );
            assert!(mock.sent().is_empty(), "nothing must be sent for {index:#x}");
        }
    }

    #[test]
    fn refuses_indexes_outside_the_config_table() {
        for index in [0x1FFFu16, 0x201A, 0x7005, 0x7018, 0x3000] {
            let mock = setup();
            let r = call(&mock, index, ConfigValue::U32(1), true);
            assert!(
                matches!(r, Err(ConfigError::IndexOutOfRange(i)) if i == index),
                "{r:?}"
            );
            assert!(mock.sent().is_empty());
        }
    }

    #[test]
    fn rejects_wrong_value_type_for_the_register() {
        let mock = setup();
        // CAN_TIMEOUT is kind 4 (u32); an f32 must be refused
        let r = call(&mock, INDEX_CAN_TIMEOUT, ConfigValue::F32(1.0), true);
        assert!(
            matches!(
                r,
                Err(ConfigError::TypeMismatch {
                    index: INDEX_CAN_TIMEOUT,
                    expected: 4,
                    got: 6
                })
            ),
            "{r:?}"
        );
        assert!(mock.sent().is_empty());
    }

    #[test]
    fn rejects_non_finite_float_values() {
        let mock = setup();
        // 0x2005 MechOffset is kind 6 (f32)
        for v in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let r = call(&mock, 0x2005, ConfigValue::F32(v), false);
            assert!(matches!(r, Err(ConfigError::NonFinite(0x2005))), "{v}: {r:?}");
        }
        assert!(mock.sent().is_empty());
    }

    #[test]
    fn read_back_mismatch_is_reported() {
        let mock = setup();
        mock.reply_on_send(write_id(1), [write_reply(0, 1)]);
        // motor reports a different value than we wrote
        answer_reads(&mock, INDEX_CAN_TIMEOUT, 999u32.to_le_bytes());
        let r = call(&mock, INDEX_CAN_TIMEOUT, ConfigValue::U32(20000), true);
        assert!(
            matches!(
                r,
                Err(ConfigError::VerifyMismatch { wrote, read })
                    if wrote == ConfigValue::U32(20000) && read == ConfigValue::U32(999)
            ),
            "{r:?}"
        );
    }

    #[test]
    fn times_out_without_a_write_reply() {
        let mock = setup();
        let r = call(&mock, INDEX_CAN_TIMEOUT, ConfigValue::U32(20000), true);
        assert!(matches!(r, Err(ConfigError::Timeout)), "{r:?}");
        // the write frame went out; the read-back never did
        assert_eq!(mock.sent().len(), 1);
    }

    #[test]
    fn times_out_when_only_the_readback_is_missing() {
        let mock = setup();
        mock.reply_on_send(write_id(1), [write_reply(0, 1)]);
        let r = call(&mock, INDEX_CAN_TIMEOUT, ConfigValue::U32(20000), true);
        assert!(matches!(r, Err(ConfigError::Timeout)), "{r:?}");
        assert_eq!(mock.sent().len(), 2, "write and read-back both sent");
    }

    #[test]
    fn transport_send_error_is_propagated() {
        let mock = setup();
        let mut bus = mock.clone();
        mock.fail_next_send(TransportError::TxQueueFull);
        let r = write_config_param_timeout(
            &mut bus,
            MOTOR,
            HOST,
            INDEX_CAN_TIMEOUT,
            ConfigValue::U32(1),
            true,
            T,
            T,
        );
        assert!(
            matches!(r, Err(ConfigError::Transport(TransportError::TxQueueFull))),
            "{r:?}"
        );
    }

    #[test]
    fn a_reply_from_another_motor_is_ignored() {
        let mock = setup();
        // a type-8 reply from a different motor id, then the real one
        let other = {
            let id = (u32::from(COMM_CONFIG_WRITE) << 24)
                | (u32::from(0x40u8) << 8)
                | u32::from(HOST);
            (id, [0u8; 8])
        };
        mock.reply_on_send(write_id(1), [other, write_reply(0, 1)]);
        answer_reads(&mock, INDEX_CAN_TIMEOUT, 20000u32.to_le_bytes());
        let got = call(&mock, INDEX_CAN_TIMEOUT, ConfigValue::U32(20000), true).unwrap();
        assert_eq!(got, ConfigValue::U32(20000));
    }

    // the real motor (app 1.2.1.5): type 17 of 0x200A answers 0, type 9 answers
    // `0a 20 00 00 40 01 fd 00` = CAN_ID 64
    #[test]
    fn config_reads_use_type_9_and_decode_by_kind() {
        let mock = setup();
        answer_reads(&mock, INDEX_CAN_ID, [0x40, 0x01, 0xFD, 0x00]);
        let mut bus = mock.clone();
        assert_eq!(read_config_param(&mut bus, MOTOR, HOST, INDEX_CAN_ID, T).unwrap(), ConfigValue::U8(64));
        assert_eq!(mock.sent(), vec![(ext_id(9, u16::from(HOST), MOTOR), [0x0A, 0x20, 0, 0, 0, 0, 0, 0])]);
        answer_reads(&mock, INDEX_CAN_TIMEOUT, 20000u32.to_le_bytes());
        assert_eq!(
            read_config_param(&mut bus, MOTOR, HOST, INDEX_CAN_TIMEOUT, T).unwrap(),
            ConfigValue::U32(20000)
        );
        answer_reads(&mock, 0x200F, 7.75f32.to_le_bytes());
        assert_eq!(read_config_param(&mut bus, MOTOR, HOST, 0x200F, T).unwrap(), ConfigValue::F32(7.75));
        let b = (-5i16).to_le_bytes();
        answer_reads(&mock, 0x200D, [b[0], b[1], 0, 0]);
        assert_eq!(read_config_param(&mut bus, MOTOR, HOST, 0x200D, T).unwrap(), ConfigValue::I16(-5));
    }

    #[test]
    fn config_read_skips_later_chunks_other_indexes_and_motors() {
        let mock = setup();
        let mut frames = type9_reply(INDEX_CAN_TIMEOUT, [1, 0, 0, 0]);
        frames.remove(0); // stale chunks 1-3 of another read
        let other = ext_id(9, 0x40, HOST);
        frames.push((other, [0x0A, 0x20, 0, 0, 9, 0, 0, 0]));
        frames.extend(type9_reply(INDEX_CAN_ID, [0x40, 1, 0xFD, 0]));
        mock.reply_on_send(ext_id(9, u16::from(HOST), MOTOR), frames);
        let mut bus = mock.clone();
        assert_eq!(read_config_param(&mut bus, MOTOR, HOST, INDEX_CAN_ID, T).unwrap(), ConfigValue::U8(64));
    }

    #[test]
    fn config_read_errors() {
        let mock = setup();
        let mut bus = mock.clone();
        assert!(matches!(
            read_config_param(&mut bus, MOTOR, HOST, 0x7005, T),
            Err(ConfigError::IndexOutOfRange(0x7005))
        ));
        assert!(mock.sent().is_empty());
        assert!(matches!(read_config_param(&mut bus, MOTOR, HOST, INDEX_CAN_ID, T), Err(ConfigError::Timeout)));
        let id = ext_id(9, u16::from(MOTOR), HOST);
        mock.reply_on_send(ext_id(9, u16::from(HOST), MOTOR), [(id, [0x0A, 0x20, 4, 0, 64, 0, 0, 0])]);
        let r = read_config_param(&mut bus, MOTOR, HOST, INDEX_CAN_ID, T);
        assert!(
            matches!(r, Err(ConfigError::UnexpectedKind { index: INDEX_CAN_ID, expected: 0, got: 4 })),
            "{r:?}"
        );
    }

    #[test]
    fn can_timeout_kind_is_u32() {
        assert_eq!(config_register_kind(INDEX_CAN_TIMEOUT), Some(4));
        assert_eq!(config_register_kind(INDEX_CAN_ID), Some(0));
        assert_eq!(config_register_kind(0x2005), Some(6));
        assert_eq!(config_register_kind(0x201A), None);
    }
}
