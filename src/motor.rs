//! Per-motor state tracked by the [`Controller`](crate::controller::Controller).

use crate::proto::{Message, MotorFeedback, Parameter, ProtoError};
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
    /// The motor answered, but its reply could not be decoded.
    #[error("protocol error: {0}")]
    Protocol(#[from] ProtoError),
}

impl MotorError {
    /// The motor the error is about, when there is one.
    pub fn motor_id(&self) -> Option<u8> {
        match self {
            MotorError::Timeout { motor, .. } => Some(*motor),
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
        }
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
            }
            Message::ReadSingleParam(p) => {
                self.parameters.insert(p.index(), *p);
                self.parameter_seq.insert(p.index(), seq);
            }
            Message::ErrorReport { fault, warning } => {
                self.last_fault_report = Some(FaultReport {
                    fault: *fault,
                    warning: *warning,
                });
            }
            Message::EnableDevice
            | Message::DisableDevice
            | Message::SetMechanicalZeroPosition
            | Message::SetCANID(_)
            | Message::WriteSingleParam(_)
            | Message::MotionControl(_) => return false,
        };
        self.rx_seq = seq;
        true
    }
}
