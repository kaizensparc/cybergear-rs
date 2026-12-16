//! Xiaomi CyberGear micromotor driver with pluggable CAN transports.
//!
//! - [`proto`]: CAN frame encoding/decoding of the CyberGear protocol.
//! - [`transport`]: the [`CanTransport`] trait and its implementations.
//! - [`controller`]: [`Controller`], drives motors over a transport.
//! - [`motor`]: per-motor state and [`MotorError`].

pub mod config;
pub mod controller;
pub mod firmware;
pub mod motor;
pub mod proto;
pub mod transport;

pub use config::{
    ConfigError, ConfigStatus, read_config_param, write_config_param, write_config_param_timeout,
};
pub use controller::{Controller, ControllerStats};
pub use motor::{
    CybergearMotor, FaultEvent, FaultFlags, FaultReport, MotorError, Request, WarningFlags,
};
pub use transport::{BusState, CanTransport, TransportError, TransportStats};
