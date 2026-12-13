use std::convert::{From, TryFrom};
use std::f32::consts::PI as PIf32;
use thiserror::Error;

/// Errors raised while decoding a CAN frame into a CyberGear [`Frame`].
#[derive(Error, Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ProtoError {
    #[error("unknown communication type {0}")]
    UnknownCommunicationType(u8),
    #[error("unknown parameter index {0:#06x}")]
    UnknownParameter(u16),
    #[error("invalid run mode {0}")]
    InvalidRunMode(u8),
    /// A parameter reply carries NaN or an infinity.
    #[error("parameter {0:#06x} has a non-finite value")]
    NonFiniteValue(u16),
    /// Feedback mode bits (22-23) hold the undefined value 3.
    #[error("invalid feedback mode {0}")]
    InvalidMode(u8),
}

/// A value outside what the motor accepts (see [`Parameter::validate`] and
/// [`MotionControl::validate`]).
#[derive(Error, Debug, Clone, Copy, PartialEq)]
#[error("{name} = {value} is invalid (must be finite, within {min}..={max})")]
pub struct ValueError {
    /// Field or parameter name.
    pub name: &'static str,
    /// Parameter index (`None` for motion-control fields).
    pub index: Option<u16>,
    pub value: f32,
    pub min: f32,
    pub max: f32,
}

fn check_range(
    name: &'static str,
    index: Option<u16>,
    value: f32,
    min: f32,
    max: f32,
) -> Result<(), ValueError> {
    if value.is_finite() && (min..=max).contains(&value) {
        Ok(())
    } else {
        Err(ValueError {
            name,
            index,
            value,
            min,
            max,
        })
    }
}

/// Mask of the valid bits of an extended (29-bit) CAN identifier.
pub const EXTENDED_ID_MASK: u32 = 0x1FFF_FFFF;

/// A raw extended CAN frame.
///
/// `ext_id` is the 29-bit identifier stored little-endian:
/// byte 0 = bits 0-7 (target id), bytes 1-2 = bits 8-23 (data area),
/// byte 3 = bits 24-28 (communication type).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CanFrame {
    pub ext_id: [u8; 4],
    pub data: [u8; 8],
}

impl CanFrame {
    /// The 29-bit extended CAN identifier of this frame.
    pub fn id(&self) -> u32 {
        u32::from_le_bytes(self.ext_id) & EXTENDED_ID_MASK
    }

    /// Build a frame from a 29-bit extended identifier (upper bits are masked off).
    pub fn from_id(id: u32, data: [u8; 8]) -> Self {
        Self {
            ext_id: (id & EXTENDED_ID_MASK).to_le_bytes(),
            data,
        }
    }
}

/// A decoded CyberGear frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub src_id: u8,
    pub dst_id: u8,
    pub message: Message,
}

impl From<Frame> for CanFrame {
    fn from(frame: Frame) -> Self {
        let mut ext_id = [
            frame.dst_id,
            frame.src_id,
            0,
            frame.message.communication_type(),
        ];
        // Some frames use the extended ID to carry additional information.
        match frame.message {
            // Bits 8-23 hold the torque setpoint (no source id).
            Message::MotionControl(ref mc) => {
                let ext_id_data = mc.to_ext_id_data();
                ext_id[1] = ext_id_data[0];
                ext_id[2] = ext_id_data[1];
            }
            // Bits 8-15 hold the motor id, bits 16-23 fault flags and mode.
            Message::MotorFeedback(ref mf) => {
                ext_id[2] = mf.to_ext_id_data()[0];
            }
            Message::SetCANID(new_can_id) => ext_id[2] = new_can_id,
            // Fault reports put the motor (source) id in bits 0-7.
            Message::ErrorReport { .. } => {
                ext_id[0] = frame.src_id;
                ext_id[1] = frame.dst_id;
            }
            _ => {}
        }

        CanFrame {
            ext_id,
            data: frame.message.to_can_data(),
        }
    }
}

impl TryFrom<CanFrame> for Frame {
    type Error = ProtoError;

    fn try_from(frame: CanFrame) -> Result<Self, Self::Error> {
        match frame.ext_id[3] {
            0 => Ok(Self {
                dst_id: frame.ext_id[0],
                src_id: frame.ext_id[1],
                message: Message::DeviceID(frame.data),
            }),
            1 => Ok(Self {
                dst_id: frame.ext_id[0],
                src_id: 0,
                message: Message::MotionControl(frame.into()),
            }),
            2 => Ok(Self {
                dst_id: frame.ext_id[0],
                src_id: frame.ext_id[1],
                message: Message::MotorFeedback(frame.try_into()?),
            }),
            3 => Ok(Self {
                dst_id: frame.ext_id[0],
                src_id: frame.ext_id[1],
                message: Message::EnableDevice,
            }),
            4 => Ok(Self {
                dst_id: frame.ext_id[0],
                src_id: frame.ext_id[1],
                message: if frame.data[0] == 1 {
                    Message::ClearFault
                } else {
                    Message::DisableDevice
                },
            }),
            6 => Ok(Self {
                dst_id: frame.ext_id[0],
                src_id: frame.ext_id[1],
                message: Message::SetMechanicalZeroPosition,
            }),
            7 => Ok(Self {
                dst_id: frame.ext_id[0],
                src_id: frame.ext_id[1],
                message: Message::SetCANID(frame.ext_id[2]),
            }),
            17 => Ok(Self {
                dst_id: frame.ext_id[0],
                src_id: frame.ext_id[1],
                message: Message::ReadSingleParam(frame.try_into()?),
            }),
            18 => Ok(Self {
                dst_id: frame.ext_id[0],
                src_id: frame.ext_id[1],
                message: Message::WriteSingleParam(frame.try_into()?),
            }),
            21 => Ok(Self {
                // Why did they invert src and dst???
                dst_id: frame.ext_id[1],
                src_id: frame.ext_id[0],
                message: Message::ErrorReport {
                    fault: u32::from_le_bytes([
                        frame.data[0],
                        frame.data[1],
                        frame.data[2],
                        frame.data[3],
                    ]),
                    warning: u32::from_le_bytes([
                        frame.data[4],
                        frame.data[5],
                        frame.data[6],
                        frame.data[7],
                    ]),
                },
            }),
            t => Err(ProtoError::UnknownCommunicationType(t)),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Message {
    DeviceID([u8; 8]),
    MotionControl(MotionControl),
    MotorFeedback(MotorFeedback),
    EnableDevice,
    DisableDevice,
    /// Stop and clear a latched fault (communication type 4 with `data[0] = 1`).
    ClearFault,
    SetMechanicalZeroPosition,
    SetCANID(u8),
    ReadSingleParam(Parameter),
    WriteSingleParam(Parameter),
    /// Fault feedback (communication type 21): raw fault and warning bitfields.
    ErrorReport {
        fault: u32,
        warning: u32,
    },
}

impl Message {
    pub fn communication_type(&self) -> u8 {
        match self {
            Message::DeviceID(_) => 0,
            Message::MotionControl(_) => 1,
            Message::MotorFeedback(_) => 2,
            Message::EnableDevice => 3,
            Message::DisableDevice | Message::ClearFault => 4,
            Message::SetMechanicalZeroPosition => 6,
            Message::SetCANID(_) => 7,
            Message::ReadSingleParam(_) => 17,
            Message::WriteSingleParam(_) => 18,
            Message::ErrorReport { .. } => 21,
        }
    }

    pub fn to_can_data(&self) -> [u8; 8] {
        match self {
            Message::DeviceID(di) => *di,
            Message::MotionControl(mc) => mc.to_can_data(),
            Message::MotorFeedback(mf) => mf.to_can_data(),
            Message::EnableDevice => [0; 8],
            Message::DisableDevice => [0; 8],
            Message::ClearFault => [1, 0, 0, 0, 0, 0, 0, 0],
            Message::SetMechanicalZeroPosition => [1, 0, 0, 0, 0, 0, 0, 0],
            Message::SetCANID(_) => [1, 0, 0, 0, 0, 0, 0, 0],
            Message::ReadSingleParam(rsp) => rsp.to_can_data(),
            Message::WriteSingleParam(wsp) => wsp.to_can_data(),
            Message::ErrorReport { fault, warning } => {
                let f = fault.to_le_bytes();
                let w = warning.to_le_bytes();
                [f[0], f[1], f[2], f[3], w[0], w[1], w[2], w[3]]
            }
        }
    }
}

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RunMode {
    OperationControl = 0,
    Position = 1,
    Speed = 2,
    Current = 3,
}

impl TryFrom<u8> for RunMode {
    type Error = ProtoError;

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::OperationControl),
            1 => Ok(Self::Position),
            2 => Ok(Self::Speed),
            3 => Ok(Self::Current),
            v => Err(ProtoError::InvalidRunMode(v)),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Parameter {
    RunMode(RunMode),
    IqRef(f32),
    SpdRef(f32),
    LimitTorque(f32),
    CurKp(f32),
    CurKi(f32),
    CurFiltGain(f32),
    LocRef(f32),
    LimitSpd(f32),
    LimitCur(f32),
    MechPos(f32),
    IqFilter(f32),
    MechVeloc(f32),
    Vbus(f32),
    Rotation(i16),
    LocKp(f32),
    SpdKp(f32),
    SpdKi(f32),
}

fn make_payload_i16(param_code: u16, param_value: &i16) -> [u8; 8] {
    let code = param_code.to_le_bytes();
    let value = param_value.to_le_bytes();
    [code[0], code[1], 0x00, 0x00, value[0], value[1], 0x00, 0x00]
}

fn make_payload_f32(param_code: u16, param_value: &f32) -> [u8; 8] {
    let code = param_code.to_le_bytes();
    let value = param_value.to_le_bytes();
    [
        code[0], code[1], 0x00, 0x00, value[0], value[1], value[2], value[3],
    ]
}

impl TryFrom<CanFrame> for Parameter {
    type Error = ProtoError;

    fn try_from(frame: CanFrame) -> Result<Self, Self::Error> {
        let index = u16::from_le_bytes([frame.data[0], frame.data[1]]);
        let float_param =
            f32::from_le_bytes([frame.data[4], frame.data[5], frame.data[6], frame.data[7]]);
        let i16_param = i16::from_le_bytes([frame.data[4], frame.data[5]]);
        let is_float = !matches!(index, 0x7005 | 0x701D);
        if is_float && (0x7005..=0x7020).contains(&index) && !float_param.is_finite() {
            return Err(ProtoError::NonFiniteValue(index));
        }

        match index {
            0x7005 => Ok(Self::RunMode(frame.data[4].try_into()?)),
            0x7006 => Ok(Self::IqRef(float_param)),
            0x700A => Ok(Self::SpdRef(float_param)),
            0x700B => Ok(Self::LimitTorque(float_param)),
            0x7010 => Ok(Self::CurKp(float_param)),
            0x7011 => Ok(Self::CurKi(float_param)),
            0x7014 => Ok(Self::CurFiltGain(float_param)),
            0x7016 => Ok(Self::LocRef(float_param)),
            0x7017 => Ok(Self::LimitSpd(float_param)),
            0x7018 => Ok(Self::LimitCur(float_param)),
            0x7019 => Ok(Self::MechPos(float_param)),
            0x701A => Ok(Self::IqFilter(float_param)),
            0x701B => Ok(Self::MechVeloc(float_param)),
            0x701C => Ok(Self::Vbus(float_param)),
            0x701D => Ok(Self::Rotation(i16_param)),
            0x701E => Ok(Self::LocKp(float_param)),
            0x701F => Ok(Self::SpdKp(float_param)),
            0x7020 => Ok(Self::SpdKi(float_param)),
            i => Err(ProtoError::UnknownParameter(i)),
        }
    }
}

impl Parameter {
    /// Check the value against the manual's limits (spec 4.1.12): every float
    /// must be finite; `iq_ref` ±23 A, `spd_ref` ±30 rad/s, `limit_torque`
    /// 0..12 N·m, `limit_spd` 0..30 rad/s, `limit_cur` 0..23 A,
    /// `cur_filt_gain` 0..1, gains ≥ 0. `loc_ref` has no documented range
    /// (it is a multi-turn position), so only finiteness is checked.
    pub fn validate(&self) -> Result<(), ValueError> {
        let i = Some(self.index());
        const ANY: f32 = f32::MAX;
        match *self {
            Self::RunMode(_) | Self::Rotation(_) => Ok(()),
            Self::IqRef(v) => check_range("iq_ref", i, v, -23.0, 23.0),
            Self::SpdRef(v) => check_range("spd_ref", i, v, -30.0, 30.0),
            Self::LimitTorque(v) => check_range("limit_torque", i, v, 0.0, 12.0),
            Self::CurKp(v) => check_range("cur_kp", i, v, 0.0, ANY),
            Self::CurKi(v) => check_range("cur_ki", i, v, 0.0, ANY),
            Self::CurFiltGain(v) => check_range("cur_filt_gain", i, v, 0.0, 1.0),
            Self::LocRef(v) => check_range("loc_ref", i, v, -ANY, ANY),
            Self::LimitSpd(v) => check_range("limit_spd", i, v, 0.0, 30.0),
            Self::LimitCur(v) => check_range("limit_cur", i, v, 0.0, 23.0),
            Self::MechPos(v) => check_range("mech_pos", i, v, -ANY, ANY),
            Self::IqFilter(v) => check_range("iqf", i, v, -ANY, ANY),
            Self::MechVeloc(v) => check_range("mech_vel", i, v, -ANY, ANY),
            Self::Vbus(v) => check_range("vbus", i, v, -ANY, ANY),
            Self::LocKp(v) => check_range("loc_kp", i, v, 0.0, ANY),
            Self::SpdKp(v) => check_range("spd_kp", i, v, 0.0, ANY),
            Self::SpdKi(v) => check_range("spd_ki", i, v, 0.0, ANY),
        }
    }

    /// The float value of the parameter (`None` for `RunMode`/`Rotation`).
    pub fn as_f32(&self) -> Option<f32> {
        match *self {
            Self::RunMode(_) | Self::Rotation(_) => None,
            Self::IqRef(v)
            | Self::SpdRef(v)
            | Self::LimitTorque(v)
            | Self::CurKp(v)
            | Self::CurKi(v)
            | Self::CurFiltGain(v)
            | Self::LocRef(v)
            | Self::LimitSpd(v)
            | Self::LimitCur(v)
            | Self::MechPos(v)
            | Self::IqFilter(v)
            | Self::MechVeloc(v)
            | Self::Vbus(v)
            | Self::LocKp(v)
            | Self::SpdKp(v)
            | Self::SpdKi(v) => Some(v),
        }
    }

    /// The parameter index (see spec 4.1.12).
    pub fn index(&self) -> u16 {
        let data = self.to_can_data();
        u16::from_le_bytes([data[0], data[1]])
    }

    pub fn to_can_data(&self) -> [u8; 8] {
        match self {
            Self::RunMode(runmode) => [0x05, 0x70, 0x00, 0x00, (*runmode) as u8, 0x00, 0x00, 0x00],
            Self::IqRef(f) => make_payload_f32(0x7006, f),
            Self::SpdRef(f) => make_payload_f32(0x700A, f),
            Self::LimitTorque(f) => make_payload_f32(0x700B, f),
            Self::CurKp(f) => make_payload_f32(0x7010, f),
            Self::CurKi(f) => make_payload_f32(0x7011, f),
            Self::CurFiltGain(f) => make_payload_f32(0x7014, f),
            Self::LocRef(f) => make_payload_f32(0x7016, f),
            Self::LimitSpd(f) => make_payload_f32(0x7017, f),
            Self::LimitCur(f) => make_payload_f32(0x7018, f),
            Self::MechPos(f) => make_payload_f32(0x7019, f),
            Self::IqFilter(f) => make_payload_f32(0x701A, f),
            Self::MechVeloc(f) => make_payload_f32(0x701B, f),
            Self::Vbus(f) => make_payload_f32(0x701C, f),
            Self::Rotation(i) => make_payload_i16(0x701D, i),
            Self::LocKp(f) => make_payload_f32(0x701E, f),
            Self::SpdKp(f) => make_payload_f32(0x701F, f),
            Self::SpdKi(f) => make_payload_f32(0x7020, f),
        }
    }
}

/// Index range of the 0x2xxx configuration registers (the "parameter table"
/// of the vendor tool: `CAN_TIMEOUT`, `limit_torque`, ...).
///
/// The CAN protocol section of the manual only documents single-parameter
/// read/write (types 17/18) for the 0x70xx parameters; the vendor tool and
/// community code use the same frame layout for 0x2xxx, but whether a given
/// firmware accepts the write (and persists it) must be verified on hardware.
pub const CONFIG_INDEX_RANGE: std::ops::RangeInclusive<u16> = 0x2000..=0x2FFF;

/// Value of a 0x2xxx configuration register (little-endian in bytes 4-7).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ConfigValue {
    U8(u8),
    U16(u16),
    I16(i16),
    U32(u32),
    F32(f32),
}

impl ConfigValue {
    /// Bytes 4-7 of the frame.
    pub fn to_bytes(&self) -> [u8; 4] {
        let mut b = [0u8; 4];
        match *self {
            Self::U8(v) => b[0] = v,
            Self::U16(v) => b[..2].copy_from_slice(&v.to_le_bytes()),
            Self::I16(v) => b[..2].copy_from_slice(&v.to_le_bytes()),
            Self::U32(v) => b.copy_from_slice(&v.to_le_bytes()),
            Self::F32(v) => b.copy_from_slice(&v.to_le_bytes()),
        }
        b
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotionControl {
    /// Torque control, within -12N.m and +12N.m, clamped
    pub torque: f32,
    /// Target angle in rad, within -4pi/+4pi, clamped
    pub angle: f32,
    /// Target velocity in rad/s, within -30/+30 rad/s, clamped
    pub velocity: f32,
    /// P factor, within 0.0/500.0, clamped
    pub kp: f32,
    /// D factor, within 0.0/5.0, clamped
    pub kd: f32,
}

fn u16_to_float(value: u16, min: f32, max: f32) -> f32 {
    (value as f32) * ((max - min) / u16::MAX as f32) + min
}

fn float_to_u16(value: f32, min: f32, max: f32) -> u16 {
    ((value.clamp(min, max) - min) * (u16::MAX as f32 / (max - min))) as u16
}

#[cfg(test)]
#[test]
fn test_float_u16() {
    assert!(float_to_u16(-10f32, -10f32, 10f32) == 0);
    assert!(float_to_u16(10f32, -10f32, 10f32) == u16::MAX);
    assert!(float_to_u16(0f32, -10f32, 10f32) == u16::MAX / 2);

    assert!(u16_to_float(0, 0f32, 10f32) == 0f32);
    assert!(u16_to_float(u16::MAX, 0f32, 10f32) == 10f32);

    assert!(
        (u16_to_float(float_to_u16(-10f32, -10f32, 10f32), -10f32, 10f32) + 10f32).abs() < 0.5f32
    );
}

impl From<CanFrame> for MotionControl {
    fn from(frame: CanFrame) -> Self {
        // Bits 8-23 of the identifier: little-endian across ext_id[1..3].
        let torque = u16::from_le_bytes([frame.ext_id[1], frame.ext_id[2]]);
        let angle = u16::from_be_bytes([frame.data[0], frame.data[1]]);
        let velocity = u16::from_be_bytes([frame.data[2], frame.data[3]]);
        let kp = u16::from_be_bytes([frame.data[4], frame.data[5]]);
        let kd = u16::from_be_bytes([frame.data[6], frame.data[7]]);

        let torque = u16_to_float(torque, -12f32, 12f32);
        let angle = u16_to_float(angle, -4f32 * PIf32, 4f32 * PIf32);
        let velocity = u16_to_float(velocity, -30f32, 30f32);
        let kp = u16_to_float(kp, 0f32, 500f32);
        let kd = u16_to_float(kd, 0f32, 5f32);

        Self {
            torque,
            angle,
            velocity,
            kp,
            kd,
        }
    }
}

impl MotionControl {
    /// Check every field is finite and within the encodable range (torque
    /// ±12 N·m, angle ±4π rad, velocity ±30 rad/s, kp 0..500, kd 0..5).
    /// The encoders clamp, so an out-of-range value would silently become a
    /// different setpoint (and NaN would become the full negative value).
    pub fn validate(&self) -> Result<(), ValueError> {
        check_range("torque", None, self.torque, -12.0, 12.0)?;
        check_range("angle", None, self.angle, -4.0 * PIf32, 4.0 * PIf32)?;
        check_range("velocity", None, self.velocity, -30.0, 30.0)?;
        check_range("kp", None, self.kp, 0.0, 500.0)?;
        check_range("kd", None, self.kd, 0.0, 5.0)
    }

    /// Torque setpoint as stored in bits 8-23 of the identifier (little-endian).
    pub fn to_ext_id_data(&self) -> [u8; 2] {
        float_to_u16(self.torque, -12f32, 12f32).to_le_bytes()
    }

    pub fn to_can_data(&self) -> [u8; 8] {
        let angle = float_to_u16(self.angle, -4f32 * PIf32, 4f32 * PIf32).to_be_bytes();
        let velocity = float_to_u16(self.velocity, -30f32, 30f32).to_be_bytes();
        let kp = float_to_u16(self.kp, 0f32, 500f32).to_be_bytes();
        let kd = float_to_u16(self.kd, 0f32, 5f32).to_be_bytes();

        [
            angle[0],
            angle[1],
            velocity[0],
            velocity[1],
            kp[0],
            kp[1],
            kd[0],
            kd[1],
        ]
    }
}

#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum ModeStatus {
    Reset = 0,
    Calibration = 1,
    Run = 2,
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct MotorFeedback {
    pub fault: bool,
    pub not_calibrated: bool,
    pub hall_encoding_failure: bool,
    pub magnetic_encoding_failure: bool,
    pub over_temperature: bool,
    pub over_current: bool,
    pub undervoltage_fault: bool,
    pub mode: ModeStatus,
    pub current_angle: f32,
    pub current_angular_velocity: f32,
    pub current_torque: f32,
    pub current_temperature: f32,
}

impl TryFrom<CanFrame> for MotorFeedback {
    type Error = ProtoError;

    fn try_from(frame: CanFrame) -> Result<Self, Self::Error> {
        let flt_byte = frame.ext_id[2];
        let mode = match (flt_byte & 0xC0) >> 6 {
            0 => ModeStatus::Reset,
            1 => ModeStatus::Calibration,
            2 => ModeStatus::Run,
            m => return Err(ProtoError::InvalidMode(m)),
        };
        let angle = u16_to_float(
            u16::from_be_bytes([frame.data[0], frame.data[1]]),
            -4f32 * PIf32,
            4f32 * PIf32,
        );
        let velocity = u16_to_float(
            u16::from_be_bytes([frame.data[2], frame.data[3]]),
            -30f32,
            30f32,
        );
        let torque = u16_to_float(
            u16::from_be_bytes([frame.data[4], frame.data[5]]),
            -12f32,
            12f32,
        );
        Ok(Self {
            fault: flt_byte & 0x3F != 0,
            not_calibrated: flt_byte & (1 << 5) != 0,
            hall_encoding_failure: flt_byte & (1 << 4) != 0,
            magnetic_encoding_failure: flt_byte & (1 << 3) != 0,
            over_temperature: flt_byte & (1 << 2) != 0,
            over_current: flt_byte & (1 << 1) != 0,
            undervoltage_fault: flt_byte & 1 != 0,
            mode,
            current_angle: angle,
            current_angular_velocity: velocity,
            current_torque: torque,
            current_temperature: (u16::from_be_bytes([frame.data[6], frame.data[7]]) as f32) / 10.0,
        })
    }
}

impl MotorFeedback {
    /// Bits 16-23 of the identifier: fault flags (bits 0-5) and mode (bits 6-7),
    /// followed by a padding byte. `fault` is derived from the individual flags.
    pub fn to_ext_id_data(&self) -> [u8; 2] {
        let flags = [
            self.undervoltage_fault,
            self.over_current,
            self.over_temperature,
            self.magnetic_encoding_failure,
            self.hall_encoding_failure,
            self.not_calibrated,
        ];
        let flt_byte = flags
            .iter()
            .enumerate()
            .fold(0u8, |acc, (bit, set)| acc | (u8::from(*set) << bit))
            | ((self.mode as u8) << 6);

        [flt_byte, 0]
    }

    pub fn to_can_data(&self) -> [u8; 8] {
        let angle = float_to_u16(self.current_angle, -4f32 * PIf32, 4f32 * PIf32).to_be_bytes();
        let velocity = float_to_u16(self.current_angular_velocity, -30f32, 30f32).to_be_bytes();
        let torque = float_to_u16(self.current_torque, -12f32, 12f32).to_be_bytes();
        let temperature = ((self.current_temperature * 10f32).round() as u16).to_be_bytes();

        [
            angle[0],
            angle[1],
            velocity[0],
            velocity[1],
            torque[0],
            torque[1],
            temperature[0],
            temperature[1],
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HOST: u8 = 0x01;
    const MOTOR: u8 = 0x7F;

    fn approx(a: f32, b: f32, tol: f32) -> bool {
        (a - b).abs() <= tol
    }

    fn roundtrip(frame: Frame) -> Frame {
        let can: CanFrame = frame.into();
        // Go through the raw 29-bit identifier like a real transport does.
        let can = CanFrame::from_id(can.id(), can.data);
        can.try_into().expect("frame should decode")
    }

    // --- 29-bit identifier mapping -------------------------------------

    #[test]
    fn id_is_little_endian_interpretation_of_ext_id() {
        let frame = CanFrame {
            ext_id: [0x7F, 0x01, 0x00, 0x03],
            data: [0; 8],
        };
        assert_eq!(frame.id(), 0x0300_017F);
    }

    #[test]
    fn from_id_splits_identifier_into_ext_id_bytes() {
        let frame = CanFrame::from_id(0x1234_5678, [1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(frame.ext_id, [0x78, 0x56, 0x34, 0x12]);
        assert_eq!(frame.data, [1, 2, 3, 4, 5, 6, 7, 8]);
    }

    #[test]
    fn from_id_masks_to_29_bits() {
        let frame = CanFrame::from_id(0xFFFF_FFFF, [0; 8]);
        assert_eq!(frame.id(), 0x1FFF_FFFF);
        assert_eq!(frame.ext_id[3], 0x1F);
    }

    #[test]
    fn enable_id_matches_spec_layout() {
        // Spec 4.1.4: bits 28-24 = 3, bits 15-8 = host CAN id, bits 7-0 = motor CAN id
        let can: CanFrame = Frame {
            src_id: HOST,
            dst_id: MOTOR,
            message: Message::EnableDevice,
        }
        .into();
        assert_eq!(can.id(), (3 << 24) | ((HOST as u32) << 8) | MOTOR as u32);
        assert_eq!(can.data, [0; 8]);
    }

    #[test]
    fn set_can_id_puts_new_id_in_bits_16_to_23() {
        let can: CanFrame = Frame {
            src_id: HOST,
            dst_id: MOTOR,
            message: Message::SetCANID(0x42),
        }
        .into();
        assert_eq!(
            can.id(),
            (7 << 24) | (0x42 << 16) | ((HOST as u32) << 8) | MOTOR as u32
        );
    }

    #[test]
    fn motion_control_torque_occupies_bits_8_to_23() {
        // Spec 4.1.2: bits 23-8 = torque as u16 over -12..12 Nm
        let can: CanFrame = Frame {
            src_id: HOST,
            dst_id: MOTOR,
            message: Message::MotionControl(MotionControl {
                torque: 12.0,
                angle: 0.0,
                velocity: 0.0,
                kp: 0.0,
                kd: 0.0,
            }),
        }
        .into();
        assert_eq!(can.id(), (1 << 24) | (0xFFFF << 8) | MOTOR as u32);

        let can: CanFrame = Frame {
            src_id: HOST,
            dst_id: MOTOR,
            message: Message::MotionControl(MotionControl {
                torque: -12.0 + 24.0 * (0x1234 as f32 + 0.5) / 65535.0,
                angle: 0.0,
                velocity: 0.0,
                kp: 0.0,
                kd: 0.0,
            }),
        }
        .into();
        assert_eq!((can.id() >> 8) & 0xFFFF, 0x1234);
    }

    #[test]
    fn motor_feedback_decodes_spec_identifier() {
        // Spec 4.1.3: bits 7-0 host id, bits 15-8 motor id, bits 21-16 faults,
        // bits 23-22 mode, bits 28-24 = 2
        let id =
            (2 << 24) | (0b10 << 22) | (1 << 16) | (1 << 19) | ((MOTOR as u32) << 8) | HOST as u32;
        let frame: Frame = CanFrame::from_id(id, [0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x01, 0x2C])
            .try_into()
            .unwrap();
        assert_eq!(frame.src_id, MOTOR);
        assert_eq!(frame.dst_id, HOST);
        let Message::MotorFeedback(fb) = frame.message else {
            panic!("expected feedback, got {:?}", frame.message);
        };
        assert!(matches!(fb.mode, ModeStatus::Run));
        assert!(fb.fault);
        assert!(fb.undervoltage_fault);
        assert!(fb.magnetic_encoding_failure);
        assert!(!fb.over_current);
        assert!(!fb.over_temperature);
        assert!(!fb.hall_encoding_failure);
        assert!(!fb.not_calibrated);
        assert!(approx(fb.current_temperature, 30.0, 1e-4));
    }

    #[test]
    fn motor_feedback_each_fault_bit_maps_to_its_flag() {
        type Getter = fn(&MotorFeedback) -> bool;
        let flags: [(u32, Getter); 6] = [
            (16, |f| f.undervoltage_fault),
            (17, |f| f.over_current),
            (18, |f| f.over_temperature),
            (19, |f| f.magnetic_encoding_failure),
            (20, |f| f.hall_encoding_failure),
            (21, |f| f.not_calibrated),
        ];
        for (bit, get) in flags {
            let id = (2 << 24) | (1 << bit) | ((MOTOR as u32) << 8) | HOST as u32;
            let fb = MotorFeedback::try_from(CanFrame::from_id(id, [0; 8])).unwrap();
            assert!(get(&fb), "bit {bit} not decoded");
            assert!(fb.fault, "bit {bit} should set fault");
        }
        let id = (2 << 24) | ((MOTOR as u32) << 8) | HOST as u32;
        let fb = MotorFeedback::try_from(CanFrame::from_id(id, [0; 8])).unwrap();
        assert!(!fb.fault);
        assert!(matches!(fb.mode, ModeStatus::Reset));
    }

    #[test]
    fn error_report_decodes_motor_as_source() {
        // Spec 4.1.10: bits 15-8 host id, bits 7-0 motor id
        let id = (21 << 24) | ((HOST as u32) << 8) | MOTOR as u32;
        let frame: Frame = CanFrame::from_id(id, [0x01, 0, 0, 0, 0x01, 0, 0, 0])
            .try_into()
            .unwrap();
        assert_eq!(frame.src_id, MOTOR);
        assert_eq!(frame.dst_id, HOST);
        assert!(matches!(
            frame.message,
            Message::ErrorReport {
                fault: 1,
                warning: 1
            }
        ));
    }

    #[test]
    fn clear_fault_is_type_4_with_data_0_set() {
        let can: CanFrame = Frame {
            src_id: HOST,
            dst_id: MOTOR,
            message: Message::ClearFault,
        }
        .into();
        assert_eq!(can.id(), (4 << 24) | ((HOST as u32) << 8) | MOTOR as u32);
        assert_eq!(can.data, [1, 0, 0, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn parameter_validation_uses_manual_limits() {
        for ok in [
            Parameter::LimitTorque(0.0),
            Parameter::LimitTorque(12.0),
            Parameter::LimitSpd(30.0),
            Parameter::LimitCur(23.0),
            Parameter::SpdRef(-30.0),
            Parameter::IqRef(23.0),
            Parameter::CurFiltGain(1.0),
            // loc_ref has no documented range (multi-turn position): finite only
            Parameter::LocRef(1000.0),
            Parameter::LocKp(30.0),
            Parameter::RunMode(RunMode::Speed),
            Parameter::Rotation(-3),
        ] {
            assert_eq!(ok.validate(), Ok(()), "{ok:?}");
        }
        for bad in [
            Parameter::LimitTorque(12.5),
            Parameter::LimitTorque(-0.1),
            Parameter::LimitSpd(31.0),
            Parameter::LimitCur(-5.0),
            Parameter::SpdRef(30.5),
            Parameter::IqRef(-24.0),
            Parameter::CurFiltGain(1.5),
            Parameter::LocKp(-1.0),
            Parameter::LocRef(f32::NAN),
            Parameter::LocRef(f32::INFINITY),
            Parameter::SpdKi(f32::NAN),
        ] {
            let err = bad.validate().unwrap_err();
            assert_eq!(err.index, Some(bad.index()), "{bad:?}");
        }
    }

    #[test]
    fn motion_control_validation() {
        let ok = MotionControl {
            torque: 12.0,
            angle: -4.0 * PIf32,
            velocity: 30.0,
            kp: 500.0,
            kd: 5.0,
        };
        assert_eq!(ok.validate(), Ok(()));
        for (i, bad) in [
            MotionControl {
                torque: f32::NAN,
                ..ok
            },
            MotionControl {
                angle: f32::INFINITY,
                ..ok
            },
            MotionControl {
                velocity: 31.0,
                ..ok
            },
            MotionControl { kp: -1.0, ..ok },
            MotionControl { kd: 5.5, ..ok },
            MotionControl {
                torque: -12.5,
                ..ok
            },
        ]
        .into_iter()
        .enumerate()
        {
            assert!(bad.validate().is_err(), "case {i}: {bad:?}");
        }
    }

    #[test]
    fn non_finite_parameter_reply_is_a_decode_error() {
        let id = (17 << 24) | ((MOTOR as u32) << 8) | HOST as u32;
        for v in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let b = v.to_le_bytes();
            let res: Result<Frame, _> =
                CanFrame::from_id(id, [0x19, 0x70, 0, 0, b[0], b[1], b[2], b[3]]).try_into();
            assert_eq!(res, Err(ProtoError::NonFiniteValue(0x7019)));
        }
    }

    // Every float parameter (not only MechPos) rejects NaN and ±inf replies.
    #[test]
    fn every_float_parameter_rejects_non_finite_replies() {
        let id = (17 << 24) | ((MOTOR as u32) << 8) | HOST as u32;
        for index in [
            0x7006u16, 0x700A, 0x700B, 0x7010, 0x7011, 0x7014, 0x7016, 0x7017, 0x7018, 0x7019,
            0x701A, 0x701B, 0x701C, 0x701E, 0x701F, 0x7020,
        ] {
            let i = index.to_le_bytes();
            for v in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
                let b = v.to_le_bytes();
                let res: Result<Frame, _> =
                    CanFrame::from_id(id, [i[0], i[1], 0, 0, b[0], b[1], b[2], b[3]]).try_into();
                assert_eq!(res, Err(ProtoError::NonFiniteValue(index)), "{index:#x} {v}");
            }
        }
    }

    #[test]
    fn invalid_feedback_mode_is_a_decode_error() {
        let id = (2 << 24) | (0b11 << 22) | ((MOTOR as u32) << 8) | HOST as u32;
        let res: Result<Frame, _> = CanFrame::from_id(id, [0; 8]).try_into();
        assert_eq!(res, Err(ProtoError::InvalidMode(3)));
    }

    #[test]
    fn unknown_communication_type_is_an_error() {
        let res: Result<Frame, _> = CanFrame::from_id(30 << 24, [0; 8]).try_into();
        assert!(matches!(res, Err(ProtoError::UnknownCommunicationType(30))));
    }

    // --- Round trips ----------------------------------------------------

    #[test]
    fn roundtrip_simple_messages() {
        let messages = [
            Message::DeviceID([1, 2, 3, 4, 5, 6, 7, 8]),
            Message::EnableDevice,
            Message::DisableDevice,
            Message::ClearFault,
            Message::SetMechanicalZeroPosition,
            Message::SetCANID(0x42),
            Message::ErrorReport {
                fault: 0x0001_0080,
                warning: 1,
            },
        ];
        for message in messages {
            let frame = Frame {
                src_id: HOST,
                dst_id: MOTOR,
                message,
            };
            let back = roundtrip(frame);
            assert_eq!(back, frame, "round trip of {message:?}");
        }
    }

    fn all_parameters() -> Vec<Parameter> {
        vec![
            Parameter::RunMode(RunMode::OperationControl),
            Parameter::RunMode(RunMode::Position),
            Parameter::RunMode(RunMode::Speed),
            Parameter::RunMode(RunMode::Current),
            Parameter::IqRef(1.5),
            Parameter::SpdRef(-2.25),
            Parameter::LimitTorque(12.0),
            Parameter::CurKp(0.125),
            Parameter::CurKi(0.0158),
            Parameter::CurFiltGain(0.1),
            Parameter::LocRef(-3.5),
            Parameter::LimitSpd(30.0),
            Parameter::LimitCur(23.0),
            Parameter::MechPos(5.5),
            Parameter::IqFilter(-1.0),
            Parameter::MechVeloc(10.0),
            Parameter::Vbus(24.1),
            Parameter::Rotation(-3),
            Parameter::Rotation(1234),
            Parameter::LocKp(30.0),
            Parameter::SpdKp(1.0),
            Parameter::SpdKi(0.002),
        ]
    }

    #[test]
    fn roundtrip_every_parameter_read_and_write() {
        for param in all_parameters() {
            for message in [
                Message::ReadSingleParam(param),
                Message::WriteSingleParam(param),
            ] {
                let frame = Frame {
                    src_id: HOST,
                    dst_id: MOTOR,
                    message,
                };
                assert_eq!(roundtrip(frame), frame, "round trip of {message:?}");
            }
        }
    }

    #[test]
    fn parameter_index_matches_spec() {
        let indices: Vec<u16> = all_parameters().iter().map(Parameter::index).collect();
        assert_eq!(
            indices,
            vec![
                0x7005, 0x7005, 0x7005, 0x7005, 0x7006, 0x700A, 0x700B, 0x7010, 0x7011, 0x7014,
                0x7016, 0x7017, 0x7018, 0x7019, 0x701A, 0x701B, 0x701C, 0x701D, 0x701D, 0x701E,
                0x701F, 0x7020
            ]
        );
    }

    #[test]
    fn parameter_payload_layout() {
        // index LE in bytes 0-1, value LE from byte 4
        assert_eq!(
            Parameter::LocRef(1.0).to_can_data(),
            [0x16, 0x70, 0, 0, 0x00, 0x00, 0x80, 0x3F]
        );
        assert_eq!(
            Parameter::RunMode(RunMode::Speed).to_can_data(),
            [0x05, 0x70, 0, 0, 2, 0, 0, 0]
        );
        assert_eq!(
            Parameter::Rotation(-2).to_can_data(),
            [0x1D, 0x70, 0, 0, 0xFE, 0xFF, 0, 0]
        );
    }

    #[test]
    fn unknown_parameter_index_is_an_error() {
        let id = (17 << 24) | ((MOTOR as u32) << 8) | HOST as u32;
        let res: Result<Frame, _> =
            CanFrame::from_id(id, [0x99, 0x70, 0, 0, 0, 0, 0, 0]).try_into();
        assert!(matches!(res, Err(ProtoError::UnknownParameter(0x7099))));
    }

    #[test]
    fn roundtrip_motion_control() {
        let mc = MotionControl {
            torque: -3.0,
            angle: 1.0,
            velocity: -12.5,
            kp: 42.0,
            kd: 0.75,
        };
        let back = roundtrip(Frame {
            src_id: HOST,
            dst_id: MOTOR,
            message: Message::MotionControl(mc),
        });
        assert_eq!(back.dst_id, MOTOR);
        let Message::MotionControl(got) = back.message else {
            panic!("expected motion control");
        };
        assert!(approx(got.torque, mc.torque, 24.0 / 65535.0 * 1.01));
        assert!(approx(got.angle, mc.angle, 8.0 * PIf32 / 65535.0 * 1.01));
        assert!(approx(got.velocity, mc.velocity, 60.0 / 65535.0 * 1.01));
        assert!(approx(got.kp, mc.kp, 500.0 / 65535.0 * 1.01));
        assert!(approx(got.kd, mc.kd, 5.0 / 65535.0 * 1.01));
    }

    #[test]
    fn roundtrip_motor_feedback() {
        let fb = MotorFeedback {
            fault: true,
            not_calibrated: false,
            hall_encoding_failure: true,
            magnetic_encoding_failure: false,
            over_temperature: true,
            over_current: false,
            undervoltage_fault: false,
            mode: ModeStatus::Calibration,
            current_angle: -2.0,
            current_angular_velocity: 7.5,
            current_torque: 1.25,
            current_temperature: 31.4,
        };
        let back = roundtrip(Frame {
            src_id: MOTOR,
            dst_id: HOST,
            message: Message::MotorFeedback(fb),
        });
        assert_eq!(back.src_id, MOTOR);
        assert_eq!(back.dst_id, HOST);
        let Message::MotorFeedback(got) = back.message else {
            panic!("expected feedback");
        };
        assert!(got.fault && got.hall_encoding_failure && got.over_temperature);
        assert!(!got.not_calibrated && !got.magnetic_encoding_failure);
        assert!(!got.over_current && !got.undervoltage_fault);
        assert!(matches!(got.mode, ModeStatus::Calibration));
        assert!(approx(
            got.current_angle,
            fb.current_angle,
            8.0 * PIf32 / 65535.0 * 1.01
        ));
        assert!(approx(
            got.current_angular_velocity,
            fb.current_angular_velocity,
            60.0 / 65535.0 * 1.01
        ));
        assert!(approx(
            got.current_torque,
            fb.current_torque,
            24.0 / 65535.0 * 1.01
        ));
        assert!(approx(got.current_temperature, 31.4, 0.1 + 1e-4));
    }

    // --- Scaling ----------------------------------------------------------

    fn u16_at(data: &[u8; 8], i: usize) -> u16 {
        u16::from_be_bytes([data[i], data[i + 1]])
    }

    #[test]
    fn motion_control_scaling_uses_documented_ranges() {
        let min = MotionControl {
            torque: -12.0,
            angle: -4.0 * PIf32,
            velocity: -30.0,
            kp: 0.0,
            kd: 0.0,
        };
        let data = min.to_can_data();
        assert_eq!(
            [
                u16_at(&data, 0),
                u16_at(&data, 2),
                u16_at(&data, 4),
                u16_at(&data, 6)
            ],
            [0; 4]
        );
        assert_eq!(min.to_ext_id_data(), [0, 0]);

        let max = MotionControl {
            torque: 12.0,
            angle: 4.0 * PIf32,
            velocity: 30.0,
            kp: 500.0,
            kd: 5.0,
        };
        let data = max.to_can_data();
        assert_eq!(
            [
                u16_at(&data, 0),
                u16_at(&data, 2),
                u16_at(&data, 4),
                u16_at(&data, 6)
            ],
            [0xFFFF; 4]
        );
        assert_eq!(max.to_ext_id_data(), [0xFF, 0xFF]);

        let mid = MotionControl {
            torque: 0.0,
            angle: 0.0,
            velocity: 0.0,
            kp: 250.0,
            kd: 2.5,
        };
        let data = mid.to_can_data();
        for i in [0, 2, 4, 6] {
            assert!(
                (0x7FFF..=0x8000).contains(&u16_at(&data, i)),
                "field at {i}"
            );
        }
    }

    #[test]
    fn motion_control_values_are_clamped() {
        let over = MotionControl {
            torque: 100.0,
            angle: 100.0,
            velocity: 100.0,
            kp: 1000.0,
            kd: 10.0,
        };
        let data = over.to_can_data();
        assert_eq!(
            [
                u16_at(&data, 0),
                u16_at(&data, 2),
                u16_at(&data, 4),
                u16_at(&data, 6)
            ],
            [0xFFFF; 4]
        );
        let under = MotionControl {
            torque: -100.0,
            angle: -100.0,
            velocity: -100.0,
            kp: -1.0,
            kd: -1.0,
        };
        assert_eq!(under.to_can_data(), [0; 8]);
        assert_eq!(under.to_ext_id_data(), [0, 0]);
    }

    #[test]
    fn motor_feedback_scaling_uses_documented_ranges() {
        let id = (2 << 24) | ((MOTOR as u32) << 8) | HOST as u32;
        let fb = MotorFeedback::try_from(CanFrame::from_id(
            id,
            [0xFF, 0xFF, 0x00, 0x00, 0xFF, 0xFF, 0x01, 0x90],
        ))
        .unwrap();
        assert!(approx(fb.current_angle, 4.0 * PIf32, 1e-4));
        assert!(approx(fb.current_angular_velocity, -30.0, 1e-4));
        assert!(approx(fb.current_torque, 12.0, 1e-4));
        assert!(approx(fb.current_temperature, 40.0, 1e-4));

        let fb = MotorFeedback::try_from(CanFrame::from_id(
            id,
            [0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00],
        ))
        .unwrap();
        assert!(approx(fb.current_angle, -4.0 * PIf32, 1e-4));
        assert!(approx(fb.current_angular_velocity, 30.0, 1e-4));
        assert!(approx(fb.current_torque, -12.0, 1e-4));
        assert!(approx(fb.current_temperature, 0.0, 1e-4));
    }

    #[test]
    fn motor_feedback_encodes_temperature_times_ten() {
        let fb = MotorFeedback {
            fault: false,
            not_calibrated: false,
            hall_encoding_failure: false,
            magnetic_encoding_failure: false,
            over_temperature: false,
            over_current: false,
            undervoltage_fault: false,
            mode: ModeStatus::Run,
            current_angle: 0.0,
            current_angular_velocity: 0.0,
            current_torque: 0.0,
            current_temperature: 40.0,
        };
        let data = fb.to_can_data();
        assert_eq!(u16_at(&data, 6), 400);
    }
}
