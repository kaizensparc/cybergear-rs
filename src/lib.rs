//! Xiaomi CyberGear micromotor driver with pluggable CAN transports.
//!
//! - [`proto`]: CAN frame encoding/decoding of the CyberGear protocol.
//! - [`transport`]: the [`CanTransport`] trait and its implementations.
//! - [`controller`]: [`Controller`], drives motors over a transport.
//! - [`motor`]: per-motor state and [`MotorError`].

pub mod canusb;
pub mod controller;
pub mod motor;
pub mod proto;
pub mod transport;

pub use controller::Controller;
pub use motor::{CybergearMotor, FaultReport, MotorError};
pub use transport::{CanTransport, TransportError};
