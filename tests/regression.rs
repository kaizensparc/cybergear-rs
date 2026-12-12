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

// ---- Second review (2026-12-12): MCP2515 bus-off recovery, stop paths ----

fn feedback(mode: cybergear_rs::proto::ModeStatus) -> (u32, [u8; 8]) {
    use cybergear_rs::proto::MotorFeedback;
    let f = MotorFeedback {
        fault: false,
        not_calibrated: false,
        hall_encoding_failure: false,
        magnetic_encoding_failure: false,
        over_temperature: false,
        over_current: false,
        undervoltage_fault: false,
        mode,
        current_angle: 0.0,
        current_angular_velocity: 0.0,
        current_torque: 0.0,
        current_temperature: 30.0,
    };
    reply(M, HOST, Message::MotorFeedback(f))
}

/// C1: on an MCP2515 with `restart-ms`, the kernel restarts the controller
/// after bus-off without a "restarted" frame and never reports error-active
/// again. Data frames received afterwards must end the bus-off state, and a
/// send attempted while bus-off is latched must reach the transport (the
/// kernel decides whether it can be sent).
#[test]
fn mcp2515_bus_off_recovery_without_restart_frame() {
    use cybergear_rs::transport::bus::CAN_ERR_BUSOFF;
    use cybergear_rs::{BusState, TransportError};
    let mock = MockTransport::new();
    let mut ctrl = Controller::new(mock.clone(), HOST, [M]);
    mock.push_rx_error(CAN_ERR_BUSOFF, [0; 8]);
    assert!(matches!(
        ctrl.poll(),
        Err(MotorError::Transport(TransportError::BusOff))
    ));
    assert_eq!(ctrl.bus_state(), BusState::BusOff);
    // while latched, a Disable still goes out
    ctrl.disable_motor(M).unwrap();
    assert_eq!(mock.sent().len(), 1, "send refused on the cached bus state");
    // the controller restarted on its own: feedback arrives
    let (i, d) = feedback(cybergear_rs::proto::ModeStatus::Reset);
    mock.push_rx(i, d);
    ctrl.poll().unwrap();
    assert_eq!(ctrl.bus_state(), BusState::ErrorActive);
    ctrl.enable_motor(M).unwrap();
    assert!(mock.sent().iter().any(|(id, _)| id >> 24 == 3));
}

/// Minor: if draining pending frames fails before a confirmed Disable or a
/// clear-fault, the stop frame is still sent before the error is returned.
#[test]
fn stop_frames_are_sent_even_if_the_drain_fails() {
    use cybergear_rs::TransportError;
    let mock = MockTransport::new();
    let mut ctrl = Controller::new(mock.clone(), HOST, [M]);
    let t = Duration::from_millis(5);
    let stops = |m: &MockTransport| m.sent().iter().filter(|(id, _)| id >> 24 == 4).count();
    mock.fail_next_recv(TransportError::BusOff);
    assert!(ctrl.disable_motor_confirmed(M, t).is_err());
    assert_eq!(stops(&mock), 1, "no Disable frame");
    mock.fail_next_recv(TransportError::BusOff);
    assert!(ctrl.clear_fault_confirmed(M, t).is_err());
    assert_eq!(stops(&mock), 2, "no clear-fault frame (confirmed)");
    mock.fail_next_recv(TransportError::BusOff);
    assert!(ctrl.clear_fault(M).is_err());
    assert_eq!(stops(&mock), 3, "no clear-fault frame");
    // an Enable is not sent after a failed drain
    mock.fail_next_recv(TransportError::BusOff);
    assert!(ctrl.enable_motor_confirmed(M, t).is_err());
    assert!(!mock.sent().iter().any(|(id, _)| id >> 24 == 3));
}
