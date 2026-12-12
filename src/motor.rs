//! Per-motor state tracked by the [`Controller`](crate::controller::Controller).

use crate::proto::{Message, MotorFeedback, Parameter, ProtoError, ValueError};
use crate::transport::TransportError;
use std::collections::HashMap;
use std::time::{Duration, Instant};
use thiserror::Error;

/// Errors returned by the [`Controller`](crate::controller::Controller).
#[derive(Error, Debug)]
#[non_exhaustive]
pub enum MotorError {
    /// No reply to `request` was received from the motor in time.
    #[error("timeout waiting for motor {motor} to answer {request}")]
    Timeout { motor: u8, request: Request },
    /// No feedback frame has been received from the motor yet.
    #[error("no feedback received yet from motor {0}")]
    NoFeedback(u8),
    /// The motor id was not registered with the controller.
    #[error("motor {0} is not registered")]
    Unregistered(u8),
    /// Another registered motor already uses this CAN id.
    #[error("CAN id {0} is already used by a registered motor")]
    IdInUse(u8),
    /// The CAN transport failed.
    #[error("CAN transport error: {0}")]
    Transport(#[from] TransportError),
    /// The motor reported a fault (communication type 21) that was not
    /// cleared: it must be cleared ([`clear_fault`](crate::Controller::clear_fault))
    /// before the motor is enabled again.
    #[error("motor {motor} reports a fault ({report})")]
    Fault { motor: u8, report: FaultReport },
    /// The motor answered `request` with feedback (communication type 2), but
    /// none of its feedback frames showed the expected state (e.g. still in
    /// `Run` mode after a Disable). `feedback` is the last one received.
    #[error("motor {motor} did not confirm {request}: feedback mode {:?}, fault {}", feedback.mode, feedback.fault)]
    Unconfirmed {
        motor: u8,
        request: Request,
        feedback: MotorFeedback,
    },
    /// A parameter written with
    /// [`write_parameter_verified`](crate::Controller::write_parameter_verified)
    /// read back with a different value.
    #[error("motor {motor}: wrote {written:?} but read back {read:?}")]
    VerifyMismatch {
        motor: u8,
        written: Parameter,
        read: Parameter,
    },
    /// Not a 0x2xxx configuration register index.
    #[error("{0:#06x} is not a configuration register (0x2000..=0x2FFF)")]
    InvalidConfigIndex(u16),
    /// A value is non-finite or outside the motor's range; nothing was sent.
    #[error("invalid value: {0}")]
    InvalidValue(#[from] ValueError),
    /// The motor answered, but its reply could not be decoded.
    #[error("protocol error: {0}")]
    Protocol(#[from] ProtoError),
}

impl MotorError {
    /// The motor the error is about, when there is one.
    pub fn motor_id(&self) -> Option<u8> {
        match self {
            MotorError::Timeout { motor, .. }
            | MotorError::Fault { motor, .. }
            | MotorError::Unconfirmed { motor, .. }
            | MotorError::VerifyMismatch { motor, .. } => Some(*motor),
            MotorError::NoFeedback(m) | MotorError::Unregistered(m) => Some(*m),
            _ => None,
        }
    }
}

/// A request that expects an answer from a motor (carried by
/// [`MotorError::Timeout`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Request {
    /// Get device id (communication type 0).
    DeviceId,
    /// Enable (communication type 3).
    Enable,
    /// Stop / disable (communication type 4).
    Disable,
    /// Clear fault (communication type 4, `data[0] = 1`).
    ClearFault,
    /// Set mechanical zero (communication type 6).
    SetZero,
    /// Change CAN id (communication type 7) to the given id.
    SetCanId(u8),
    /// Read a parameter (communication type 17), by index.
    ReadParameter(u16),
    /// Write a parameter (communication type 18), by index.
    WriteParameter(u16),
    /// Read a 0x2xxx configuration register (communication type 17).
    ReadConfig(u16),
}

impl std::fmt::Display for Request {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Request::DeviceId => write!(f, "get-device-id (type 0)"),
            Request::Enable => write!(f, "enable (type 3)"),
            Request::Disable => write!(f, "disable (type 4)"),
            Request::ClearFault => write!(f, "clear-fault (type 4)"),
            Request::SetZero => write!(f, "set-zero (type 6)"),
            Request::SetCanId(id) => write!(f, "set-can-id {id} (type 7)"),
            Request::ReadParameter(i) => write!(f, "read of parameter {i:#06x} (type 17)"),
            Request::WriteParameter(i) => write!(f, "write of parameter {i:#06x} (type 18)"),
            Request::ReadConfig(i) => write!(f, "read of config register {i:#06x} (type 17)"),
        }
    }
}

/// Fault feedback (communication type 21) reported by a motor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FaultReport {
    /// Raw fault bitfield (0 = no fault).
    pub fault: u32,
    /// Raw warning bitfield (bit 0 = over-temperature warning).
    pub warning: u32,
}

impl FaultReport {
    /// Decoded fault bits.
    pub fn faults(&self) -> FaultFlags {
        FaultFlags(self.fault)
    }

    /// Decoded warning bits.
    pub fn warnings(&self) -> WarningFlags {
        WarningFlags(self.warning)
    }

    /// Whether any fault bit is set (warnings alone are not a fault).
    pub fn is_fault(&self) -> bool {
        self.fault != 0
    }
}

impl std::fmt::Display for FaultReport {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "faults: {}, warnings: {}",
            self.faults(),
            self.warnings()
        )
    }
}

macro_rules! flag_set {
    ($(#[$m:meta])* $name:ident { $($(#[$fm:meta])* $flag:ident = $bits:expr, $label:literal;)* }) => {
        $(#[$m])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
        pub struct $name(pub u32);

        impl $name {
            $($(#[$fm])* pub const $flag: Self = Self($bits);)*

            /// Every named flag with its label.
            pub const ALL: &'static [(Self, &'static str)] = &[$((Self::$flag, $label)),*];

            pub const fn bits(&self) -> u32 {
                self.0
            }

            pub const fn is_empty(&self) -> bool {
                self.0 == 0
            }

            /// Whether *any* bit of `other` is set (`OVERLOAD` spans 8 bits).
            pub const fn contains(&self, other: Self) -> bool {
                self.0 & other.0 != 0
            }

            /// Labels of the flags that are set.
            pub fn names(&self) -> Vec<&'static str> {
                Self::ALL
                    .iter()
                    .filter(|(f, _)| self.contains(*f))
                    .map(|(_, n)| *n)
                    .collect()
            }

            /// Bits that match no named flag.
            pub fn unknown_bits(&self) -> u32 {
                Self::ALL.iter().fold(self.0, |acc, (f, _)| acc & !f.0)
            }
        }

        impl std::fmt::Display for $name {
            fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                if self.is_empty() {
                    return write!(f, "none");
                }
                let mut names = self.names().join(", ");
                let unknown = self.unknown_bits();
                if unknown != 0 {
                    if !names.is_empty() {
                        names.push_str(", ");
                    }
                    names.push_str(&format!("unknown {unknown:#x}"));
                }
                write!(f, "{names}")
            }
        }
    };
}

flag_set! {
    /// Fault bits of a type-21 fault report (manual 4.1.10).
    FaultFlags {
        /// Motor over-temperature (default 80 °C).
        OVER_TEMPERATURE = 1 << 0, "motor over-temperature";
        /// Driver chip fault.
        DRIVER_CHIP = 1 << 1, "driver chip fault";
        UNDERVOLTAGE = 1 << 2, "undervoltage";
        OVERVOLTAGE = 1 << 3, "overvoltage";
        /// Phase B current sampling over-current.
        PHASE_B_OVERCURRENT = 1 << 4, "phase B over-current";
        /// Phase C current sampling over-current.
        PHASE_C_OVERCURRENT = 1 << 5, "phase C over-current";
        ENCODER_NOT_CALIBRATED = 1 << 7, "encoder not calibrated";
        /// Overload fault (bits 8-15).
        OVERLOAD = 0xFF << 8, "overload";
        /// Phase A current sampling over-current.
        PHASE_A_OVERCURRENT = 1 << 16, "phase A over-current";
    }
}

flag_set! {
    /// Warning bits of a type-21 fault report.
    WarningFlags {
        /// Motor over-temperature warning (default 75 °C).
        OVER_TEMPERATURE = 1 << 0, "motor over-temperature warning";
    }
}

/// A type-21 fault report, as received.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaultEvent {
    /// Motor that sent it.
    pub motor: u8,
    pub report: FaultReport,
    /// Receive sequence number for this motor (see [`CybergearMotor::rx_seq`]).
    pub seq: u64,
    /// When it was received.
    pub received_at: Instant,
}

/// Last known state of one CyberGear motor.
#[derive(Debug, Clone)]
pub struct CybergearMotor {
    pub can_id: u8,
    /// 64-bit MCU unique identifier (communication type 0 reply).
    pub device_id: Option<[u8; 8]>,
    /// Last motor feedback (communication type 2).
    pub feedback: Option<MotorFeedback>,
    /// When `feedback` was received.
    pub last_feedback_at: Option<Instant>,
    /// Last fault report (communication type 21).
    pub last_fault_report: Option<FaultReport>,
    /// Last parameter values read back from the motor, by index.
    pub parameters: HashMap<u16, Parameter>,
    /// Number of frames processed for this motor (receive sequence number).
    rx_seq: u64,
    /// Receive sequence number of each entry of `parameters`.
    parameter_seq: HashMap<u16, u64>,
    /// Last fault report with its sequence number.
    fault_event: Option<FaultEvent>,
    /// `rx_seq` when a clear-fault was last sent.
    fault_cleared_seq: u64,
    /// Sequence number of `feedback` (0 = none).
    feedback_seq: u64,
    /// Raw 0x2xxx configuration register values read back, with their sequence number.
    config: HashMap<u16, ([u8; 4], u64)>,
}

impl CybergearMotor {
    pub fn new(can_id: u8) -> Self {
        CybergearMotor {
            can_id,
            device_id: None,
            feedback: None,
            last_feedback_at: None,
            last_fault_report: None,
            parameters: HashMap::new(),
            rx_seq: 0,
            parameter_seq: HashMap::new(),
            fault_event: None,
            fault_cleared_seq: 0,
            feedback_seq: 0,
            config: HashMap::new(),
        }
    }

    /// Raw value of configuration register `index` if it was received after
    /// sequence number `seq`.
    pub fn config_since(&self, index: u16, seq: u64) -> Option<[u8; 4]> {
        self.config
            .get(&index)
            .filter(|(_, s)| *s > seq)
            .map(|(v, _)| *v)
    }

    /// Record a configuration register read reply (communication type 17,
    /// index 0x2xxx).
    pub fn process_config_reply(&mut self, index: u16, raw: [u8; 4]) {
        self.rx_seq += 1;
        self.config.insert(index, (raw, self.rx_seq));
    }

    /// Last feedback if it was received after sequence number `seq`.
    pub fn feedback_since(&self, seq: u64) -> Option<MotorFeedback> {
        self.feedback.filter(|_| self.feedback_seq > seq)
    }

    /// Last fault report received (whether or not it is still active).
    pub fn last_fault_event(&self) -> Option<FaultEvent> {
        self.fault_event
    }

    /// The last fault report, if it reports a fault and was received after
    /// the last [`mark_fault_cleared`](Self::mark_fault_cleared).
    pub fn active_fault(&self) -> Option<FaultEvent> {
        self.fault_event
            .filter(|e| e.report.is_fault() && e.seq > self.fault_cleared_seq)
    }

    /// Record that a clear-fault command was sent: reports received so far
    /// are no longer active.
    pub fn mark_fault_cleared(&mut self) {
        self.fault_cleared_seq = self.rx_seq;
    }

    /// Receive sequence number of the last frame processed for this motor
    /// (0 = none). Every processed frame increments it, so a value received
    /// "after" a request is one whose sequence number is greater than
    /// `rx_seq()` taken when the request was sent.
    pub fn rx_seq(&self) -> u64 {
        self.rx_seq
    }

    /// Value of parameter `index` if it was received after sequence number `seq`.
    pub fn parameter_since(&self, index: u16, seq: u64) -> Option<Parameter> {
        (*self.parameter_seq.get(&index)? > seq)
            .then(|| self.parameter(index))
            .flatten()
    }

    /// Last value read back for parameter `index`.
    pub fn parameter(&self, index: u16) -> Option<Parameter> {
        self.parameters.get(&index).copied()
    }

    /// Time elapsed between the last feedback and `now`.
    pub fn feedback_age(&self, now: Instant) -> Option<Duration> {
        self.last_feedback_at
            .map(|at| now.saturating_duration_since(at))
    }

    /// Update the state from a message sent by this motor.
    /// Returns `false` if the message type is not a motor-to-host message.
    pub fn process_incoming(&mut self, message: &Message) -> bool {
        self.process_incoming_at(message, Instant::now())
    }

    /// Same as [`process_incoming`](Self::process_incoming) with an explicit timestamp.
    pub fn process_incoming_at(&mut self, message: &Message, now: Instant) -> bool {
        let seq = self.rx_seq + 1;
        match message {
            Message::DeviceID(di) => self.device_id = Some(*di),
            Message::MotorFeedback(mf) => {
                self.feedback = Some(*mf);
                self.last_feedback_at = Some(now);
                self.feedback_seq = seq;
            }
            Message::ReadSingleParam(p) => {
                self.parameters.insert(p.index(), *p);
                self.parameter_seq.insert(p.index(), seq);
            }
            Message::ErrorReport { fault, warning } => {
                let report = FaultReport {
                    fault: *fault,
                    warning: *warning,
                };
                self.last_fault_report = Some(report);
                self.fault_event = Some(FaultEvent {
                    motor: self.can_id,
                    report,
                    seq,
                    received_at: now,
                });
            }
            Message::EnableDevice
            | Message::DisableDevice
            | Message::ClearFault
            | Message::SetMechanicalZeroPosition
            | Message::SetCANID(_)
            | Message::WriteSingleParam(_)
            | Message::MotionControl(_) => return false,
        };
        self.rx_seq = seq;
        true
    }
}
