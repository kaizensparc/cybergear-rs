//! Regression tests for the 2026-12 error-handling review of cybergear-rs.
//!
//! Each test started life as a reviewer repro that *passed by demonstrating the
//! bug*; here they are inverted so they pass only with the fix.

use cybergear_rs::proto::{CanFrame, Frame, Message, MotionControl, Parameter, ProtoError};
use cybergear_rs::transport::mock::MockTransport;
use cybergear_rs::{Controller, MotorError};
use std::time::Duration;

const HOST: u8 = 1;
const M: u8 = 64;

fn reply(src: u8, dst: u8, message: Message) -> (u32, [u8; 8]) {
    let c: CanFrame = Frame {
        src_id: src,
        dst_id: dst,
        message,
    }
    .into();
    (c.id(), c.data)
}

fn read_req_id() -> u32 {
    0x1100_0000 | (HOST as u32) << 8 | M as u32
}

/// I1: a late reply to an earlier (timed-out) read still sitting in the RX
/// queue must not be accepted as the answer to the next read.
#[test]
fn stale_queued_reply_is_not_accepted_by_next_read() {
    let mock = MockTransport::new();
    let mut ctrl = Controller::new(mock.clone(), HOST, [M]);
    ctrl.set_response_timeout(Duration::from_millis(5));
    // read #1 times out (no reply yet)
    assert!(ctrl.read_parameter(M, Parameter::MechPos(0.0)).is_err());
    // late reply to read #1 arrives (old position 20.0), not yet processed
    let (i, d) = reply(M, HOST, Message::ReadSingleParam(Parameter::MechPos(20.0)));
    mock.push_rx(i, d);
    // read #2: the motor answers 1.0; the stale frame comes first in the queue
    let (i2, d2) = reply(M, HOST, Message::ReadSingleParam(Parameter::MechPos(1.0)));
    mock.reply_on_send(read_req_id(), [(i2, d2)]);
    let got = ctrl.read_parameter(M, Parameter::MechPos(0.0)).unwrap();
    assert_eq!(got, Parameter::MechPos(1.0), "stale value returned");
}

/// Minor: a reply addressed to another host is not ours.
#[test]
fn reply_to_other_host_is_ignored() {
    let mock = MockTransport::new();
    let mut ctrl = Controller::new(mock.clone(), HOST, [M]);
    ctrl.set_response_timeout(Duration::from_millis(5));
    let (i, d) = reply(
        M,
        0x33,
        Message::ReadSingleParam(Parameter::LimitTorque(9.0)),
    );
    mock.reply_on_send(read_req_id(), [(i, d)]);
    assert!(ctrl.read_parameter(M, Parameter::LimitTorque(0.0)).is_err());
}

/// I6: an undecodable reply of the expected type from the expected motor is a
/// protocol error, not a timeout.
#[test]
fn undecodable_reply_is_a_protocol_error() {
    let mock = MockTransport::new();
    let mut ctrl = Controller::new(mock.clone(), HOST, [M]);
    ctrl.set_response_timeout(Duration::from_millis(5));
    let id = (17u32 << 24) | (M as u32) << 8 | HOST as u32;
    // run_mode 7 is not a valid mode
    mock.reply_on_send(read_req_id(), [(id, [0x05, 0x70, 0, 0, 7, 0, 0, 0])]);
    let r = ctrl.read_parameter(
        M,
        Parameter::RunMode(cybergear_rs::proto::RunMode::Position),
    );
    assert!(matches!(r, Err(MotorError::Protocol(_))), "{r:?}");
}

/// I5: NaN motion-control values are rejected instead of encoding as raw 0
/// (= -12 N·m / -4π, full negative).
#[test]
fn nan_motion_control_is_rejected() {
    let mock = MockTransport::new();
    let mut ctrl = Controller::new(mock.clone(), HOST, [M]);
    let mc = MotionControl {
        torque: f32::NAN,
        angle: 0.0,
        velocity: 0.0,
        kp: 1.0,
        kd: 0.1,
    };
    assert!(matches!(
        ctrl.motion_control(M, mc),
        Err(MotorError::InvalidValue(_))
    ));
    assert!(mock.sent().is_empty(), "NaN setpoint reached the wire");
}

/// I5: parameter writes are finite- and range-checked.
#[test]
fn invalid_parameter_writes_are_rejected() {
    let mock = MockTransport::new();
    let mut ctrl = Controller::new(mock.clone(), HOST, [M]);
    assert!(
        ctrl.write_parameter(M, Parameter::LocRef(f32::NAN))
            .is_err()
    );
    assert!(
        ctrl.write_parameter(M, Parameter::LimitTorque(1000.0))
            .is_err()
    );
    assert!(matches!(
        ctrl.write_parameter(M, Parameter::LimitCur(-5.0)),
        Err(MotorError::InvalidValue(_))
    ));
    assert!(mock.sent().is_empty());
}

/// I3: a type-21 fault report blocks enabling.
#[test]
fn fault_report_blocks_enable() {
    let mock = MockTransport::new();
    let mut ctrl = Controller::new(mock.clone(), HOST, [M]);
    // overvoltage (bit 3) + driver chip fault (bit 1): not representable in type-2 bits
    let (i, d) = reply(
        M,
        HOST,
        Message::ErrorReport {
            fault: 0b1010,
            warning: 0,
        },
    );
    mock.push_rx(i, d);
    ctrl.poll().unwrap();
    assert!(
        ctrl.enable_motor(M).is_err(),
        "enabled despite a motor fault"
    );
    assert!(
        !mock.sent().iter().any(|(id, _)| id >> 24 == 3),
        "Enable frame sent"
    );
}

/// Minor: feedback mode bits 0b11 are invalid and must not decode as Reset.
#[test]
fn invalid_mode_bits_are_a_decode_error() {
    let id = (2u32 << 24) | (0b11 << 22) | (M as u32) << 8 | HOST as u32;
    let f: Result<Frame, _> = CanFrame::from_id(id, [0x80, 0, 0x80, 0, 0x80, 0, 0, 0]).try_into();
    assert_eq!(f, Err(ProtoError::InvalidMode(3)));
}

/// Minor: a parameter reply carrying NaN is not a value.
#[test]
fn nan_param_reply_is_rejected() {
    let mock = MockTransport::new();
    let mut ctrl = Controller::new(mock.clone(), HOST, [M]);
    ctrl.set_response_timeout(Duration::from_millis(5));
    let id = (17u32 << 24) | (M as u32) << 8 | HOST as u32;
    let v = f32::NAN.to_le_bytes();
    mock.reply_on_send(
        read_req_id(),
        [(id, [0x19, 0x70, 0, 0, v[0], v[1], v[2], v[3]])],
    );
    let r = ctrl.read_parameter(M, Parameter::MechPos(0.0));
    assert!(
        matches!(
            r,
            Err(MotorError::Protocol(ProtoError::NonFiniteValue(0x7019)))
        ),
        "{r:?}"
    );
}
