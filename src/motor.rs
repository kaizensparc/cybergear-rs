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
    /// No reply was received from the motor within the response timeout.
    #[error("timeout waiting for a reply from motor {0}")]
    Timeout(u8),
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
    /// A frame could not be decoded.
    #[error("protocol error: {0}")]
    Protocol(#[from] ProtoError),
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
        }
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
        match message {
            Message::DeviceID(di) => self.device_id = Some(*di),
            Message::MotorFeedback(mf) => {
                self.feedback = Some(*mf);
                self.last_feedback_at = Some(now);
            }
            Message::ReadSingleParam(p) => {
                self.parameters.insert(p.index(), *p);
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
        true
    }
}
