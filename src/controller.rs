//! High-level controller for one or more CyberGear motors on a CAN bus.

use crate::motor::{CybergearMotor, MotorError};
use crate::proto::{CanFrame, Frame, Message, MotionControl, MotorFeedback, Parameter, RunMode};
use crate::transport::CanTransport;
use log::{debug, trace, warn};
use std::collections::HashMap;
use std::time::{Duration, Instant};

/// Drives CyberGear motors over a [`CanTransport`].
///
/// Command methods send one frame and then drain pending replies without
/// blocking. Only [`get_device_id`](Self::get_device_id) and
/// [`read_parameter`](Self::read_parameter) wait (up to the response timeout)
/// for a reply.
#[derive(Debug)]
pub struct Controller<T: CanTransport> {
    transport: T,
    host_can_id: u8,
    motors: HashMap<u8, CybergearMotor>,
    response_timeout: Duration,
}

impl<T: CanTransport> Controller<T> {
    /// Default time to wait for replies to requests.
    pub const DEFAULT_RESPONSE_TIMEOUT: Duration = Duration::from_millis(50);

    pub fn new(transport: T, host_can_id: u8, motor_ids: impl IntoIterator<Item = u8>) -> Self {
        let motors = motor_ids
            .into_iter()
            .map(|id| (id, CybergearMotor::new(id)))
            .collect();

        Self {
            transport,
            host_can_id,
            motors,
            response_timeout: Self::DEFAULT_RESPONSE_TIMEOUT,
        }
    }

    pub fn host_can_id(&self) -> u8 {
        self.host_can_id
    }

    pub fn response_timeout(&self) -> Duration {
        self.response_timeout
    }

    /// How long request/response operations wait for a reply.
    pub fn set_response_timeout(&mut self, timeout: Duration) {
        self.response_timeout = timeout;
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.transport
    }

    pub fn into_transport(self) -> T {
        self.transport
    }

    /// Register a motor (no-op if already registered).
    pub fn add_motor(&mut self, motor_id: u8) {
        self.motors
            .entry(motor_id)
            .or_insert_with(|| CybergearMotor::new(motor_id));
    }

    /// Registered motor ids, sorted.
    pub fn motor_ids(&self) -> Vec<u8> {
        let mut ids: Vec<u8> = self.motors.keys().copied().collect();
        ids.sort_unstable();
        ids
    }

    /// State of a registered motor.
    pub fn motor(&self, motor_id: u8) -> Option<&CybergearMotor> {
        self.motors.get(&motor_id)
    }

    /// Drain every frame currently available without blocking and update motor state.
    ///
    /// Returns the number of frames received (including ignored/undecodable ones).
    /// Transport errors (e.g. bus-off) are returned immediately.
    pub fn poll(&mut self) -> Result<usize, MotorError> {
        let mut count = 0;
        while let Some((id, data)) = self.transport.recv(Duration::ZERO)? {
            self.handle_frame(id, data);
            count += 1;
        }
        Ok(count)
    }

    /// Last feedback received from the motor.
    pub fn get_motor_feedback(&self, motor_id: u8) -> Result<MotorFeedback, MotorError> {
        self.registered(motor_id)?
            .feedback
            .ok_or(MotorError::NoFeedback(motor_id))
    }

    /// Time since the last feedback frame from the motor
    /// (`None` if unregistered or never received).
    pub fn last_feedback_age(&self, motor_id: u8) -> Option<Duration> {
        self.motors.get(&motor_id)?.feedback_age(Instant::now())
    }

    /// 64-bit MCU unique id of the motor (cached after the first successful request).
    pub fn get_device_id(&mut self, motor_id: u8) -> Result<[u8; 8], MotorError> {
        if let Some(did) = self.registered(motor_id)?.device_id {
            return Ok(did);
        }
        self.send(motor_id, Message::DeviceID([0; 8]))?;
        self.wait_for(motor_id, |m| m.device_id)
    }

    pub fn enable_motor(&mut self, motor_id: u8) -> Result<(), MotorError> {
        self.command(motor_id, Message::EnableDevice)
    }

    pub fn disable_motor(&mut self, motor_id: u8) -> Result<(), MotorError> {
        self.command(motor_id, Message::DisableDevice)
    }

    pub fn set_run_mode(&mut self, motor_id: u8, run_mode: RunMode) -> Result<(), MotorError> {
        self.write_parameter(motor_id, Parameter::RunMode(run_mode))
    }

    /// Set the current position as mechanical zero (lost on power cycle).
    pub fn set_zero_position(&mut self, motor_id: u8) -> Result<(), MotorError> {
        self.command(motor_id, Message::SetMechanicalZeroPosition)
    }

    /// Read a parameter and wait for the reply. The value carried by `param`
    /// is ignored; only its index matters (pass e.g. `Parameter::Vbus(0.0)`).
    ///
    /// Pending frames are drained first, and only a reply received after the
    /// request was sent is accepted, so a late reply to an earlier (timed-out)
    /// read that was already queued is never returned. A late reply that is
    /// still *on the wire* when the request goes out cannot be told apart
    /// (CyberGear replies carry no request tag).
    pub fn read_parameter(
        &mut self,
        motor_id: u8,
        param: Parameter,
    ) -> Result<Parameter, MotorError> {
        let index = param.index();
        self.registered(motor_id)?;
        self.poll()?;
        let since = self.registered(motor_id)?.rx_seq();
        self.send(motor_id, Message::ReadSingleParam(param))?;
        self.wait_for(motor_id, |m| m.parameter_since(index, since))
    }

    pub fn write_parameter(&mut self, motor_id: u8, param: Parameter) -> Result<(), MotorError> {
        self.command(motor_id, Message::WriteSingleParam(param))
    }

    /// Operation-control mode command (communication type 1).
    pub fn motion_control(&mut self, motor_id: u8, mc: MotionControl) -> Result<(), MotorError> {
        self.command(motor_id, Message::MotionControl(mc))
    }

    /// Change a motor's CAN id; the motor state is re-keyed under the new id.
    pub fn set_can_id(&mut self, old_can_id: u8, new_can_id: u8) -> Result<(), MotorError> {
        self.registered(old_can_id)?;
        if old_can_id != new_can_id && self.motors.contains_key(&new_can_id) {
            return Err(MotorError::IdInUse(new_can_id));
        }
        self.send(old_can_id, Message::SetCANID(new_can_id))?;

        if let Some(mut motor) = self.motors.remove(&old_can_id) {
            motor.can_id = new_can_id;
            self.motors.insert(new_can_id, motor);
        }
        self.poll()?;
        Ok(())
    }

    fn registered(&self, motor_id: u8) -> Result<&CybergearMotor, MotorError> {
        self.motors
            .get(&motor_id)
            .ok_or(MotorError::Unregistered(motor_id))
    }

    fn registered_mut(&mut self, motor_id: u8) -> Result<&mut CybergearMotor, MotorError> {
        self.motors
            .get_mut(&motor_id)
            .ok_or(MotorError::Unregistered(motor_id))
    }

    fn send(&mut self, motor_id: u8, message: Message) -> Result<(), MotorError> {
        self.registered(motor_id)?;
        let frame: CanFrame = Frame {
            src_id: self.host_can_id,
            dst_id: motor_id,
            message,
        }
        .into();
        trace!("tx {:08X} {:02X?}", frame.id(), frame.data);
        self.transport.send(frame.id(), &frame.data)?;
        Ok(())
    }

    /// Send then drain replies without blocking.
    fn command(&mut self, motor_id: u8, message: Message) -> Result<(), MotorError> {
        self.send(motor_id, message)?;
        self.poll()?;
        Ok(())
    }

    /// Process incoming frames until `extract` yields a value or the response timeout expires.
    fn wait_for<R>(
        &mut self,
        motor_id: u8,
        extract: impl Fn(&CybergearMotor) -> Option<R>,
    ) -> Result<R, MotorError> {
        let deadline = crate::transport::deadline_after(self.response_timeout);
        loop {
            if let Some(value) = self.motors.get(&motor_id).and_then(&extract) {
                return Ok(value);
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            match self.transport.recv(remaining)? {
                Some((id, data)) => self.handle_frame(id, data),
                None if remaining.is_zero() => return Err(MotorError::Timeout(motor_id)),
                // Transport returned early; retry until the deadline.
                None => {}
            }
            if Instant::now() >= deadline {
                return self
                    .motors
                    .get(&motor_id)
                    .and_then(&extract)
                    .ok_or(MotorError::Timeout(motor_id));
            }
        }
    }

    fn handle_frame(&mut self, id: u32, data: [u8; 8]) {
        trace!("rx {id:08X} {data:02X?}");
        let frame: Frame = match CanFrame::from_id(id, data).try_into() {
            Ok(frame) => frame,
            Err(e) => {
                debug!("ignoring CAN frame {id:08X}: {e}");
                return;
            }
        };

        // Replies to another host are not ours (fault reports are kept: a
        // fault is a fault whoever the motor last talked to).
        let to_host = match frame.message {
            Message::MotorFeedback(_) | Message::ReadSingleParam(_) => {
                frame.dst_id == self.host_can_id
            }
            _ => true,
        };
        if !to_host {
            trace!(
                "ignoring {:?} from {} addressed to host {}",
                frame.message, frame.src_id, frame.dst_id
            );
            return;
        }

        match self.motors.get_mut(&frame.src_id) {
            Some(motor) => {
                if !motor.process_incoming(&frame.message) {
                    trace!("ignoring {:?} from {}", frame.message, frame.src_id);
                }
            }
            None => match frame.message {
                // Commands from (other) hosts: not addressed to us.
                Message::MotionControl(_)
                | Message::EnableDevice
                | Message::DisableDevice
                | Message::SetMechanicalZeroPosition
                | Message::SetCANID(_)
                | Message::WriteSingleParam(_) => {}
                _ => warn!(
                    "frame from unregistered motor {}: {:?}",
                    frame.src_id, frame.message
                ),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motor::MotorError;
    use crate::proto::{
        CanFrame, Frame, Message, ModeStatus, MotionControl, MotorFeedback, Parameter, RunMode,
    };
    use crate::transport::TransportError;
    use crate::transport::mock::MockTransport;
    use std::time::Duration;

    const HOST: u8 = 1;
    const M1: u8 = 127;
    const M2: u8 = 64;

    fn setup() -> (MockTransport, Controller<MockTransport>) {
        let mock = MockTransport::new();
        let ctrl = Controller::new(mock.clone(), HOST, [M1, M2]);
        (mock, ctrl)
    }

    fn id(comm: u32, data: u32, target: u8) -> u32 {
        (comm << 24) | (data << 8) | target as u32
    }

    fn feedback(angle: f32) -> MotorFeedback {
        MotorFeedback {
            fault: false,
            not_calibrated: false,
            hall_encoding_failure: false,
            magnetic_encoding_failure: false,
            over_temperature: false,
            over_current: false,
            undervoltage_fault: false,
            mode: ModeStatus::Run,
            current_angle: angle,
            current_angular_velocity: 1.0,
            current_torque: -0.5,
            current_temperature: 35.0,
        }
    }

    fn reply(src: u8, message: Message) -> (u32, [u8; 8]) {
        let can: CanFrame = Frame {
            src_id: src,
            dst_id: HOST,
            message,
        }
        .into();
        (can.id(), can.data)
    }

    #[test]
    fn enable_sends_comm_type_3_to_the_motor() {
        let (mock, mut ctrl) = setup();
        ctrl.enable_motor(M1).unwrap();
        assert_eq!(mock.sent(), vec![(id(3, HOST as u32, M1), [0; 8])]);
    }

    #[test]
    fn disable_sends_comm_type_4() {
        let (mock, mut ctrl) = setup();
        ctrl.disable_motor(M2).unwrap();
        assert_eq!(mock.sent(), vec![(id(4, HOST as u32, M2), [0; 8])]);
    }

    #[test]
    fn commands_to_unregistered_motor_fail_without_sending() {
        let (mock, mut ctrl) = setup();
        assert!(matches!(
            ctrl.enable_motor(5),
            Err(MotorError::Unregistered(5))
        ));
        assert!(mock.sent().is_empty());
    }

    #[test]
    fn send_errors_are_propagated() {
        let (mock, mut ctrl) = setup();
        mock.fail_next_send(TransportError::TxQueueFull);
        assert!(matches!(
            ctrl.enable_motor(M1),
            Err(MotorError::Transport(TransportError::TxQueueFull))
        ));
    }

    #[test]
    fn set_zero_position_sends_comm_type_6() {
        let (mock, mut ctrl) = setup();
        ctrl.set_zero_position(M1).unwrap();
        assert_eq!(
            mock.sent(),
            vec![(id(6, HOST as u32, M1), [1, 0, 0, 0, 0, 0, 0, 0])]
        );
    }

    #[test]
    fn set_run_mode_writes_parameter_0x7005() {
        let (mock, mut ctrl) = setup();
        ctrl.set_run_mode(M1, RunMode::Speed).unwrap();
        assert_eq!(
            mock.sent(),
            vec![(id(18, HOST as u32, M1), [0x05, 0x70, 0, 0, 2, 0, 0, 0])]
        );
    }

    #[test]
    fn write_parameter_sends_comm_type_18() {
        let (mock, mut ctrl) = setup();
        ctrl.write_parameter(M2, Parameter::LocRef(1.0)).unwrap();
        assert_eq!(
            mock.sent(),
            vec![(
                id(18, HOST as u32, M2),
                [0x16, 0x70, 0, 0, 0, 0, 0x80, 0x3F]
            )]
        );
    }

    #[test]
    fn motion_control_puts_torque_in_the_identifier() {
        let (mock, mut ctrl) = setup();
        let mc = MotionControl {
            torque: 12.0,
            angle: 0.0,
            velocity: 0.0,
            kp: 500.0,
            kd: 5.0,
        };
        ctrl.motion_control(M1, mc).unwrap();
        let sent = mock.sent();
        assert_eq!(sent.len(), 1);
        assert_eq!(sent[0].0, id(1, 0xFFFF, M1));
        assert_eq!(sent[0].1, mc.to_can_data());
    }

    #[test]
    fn feedback_updates_motor_state() {
        let (mock, mut ctrl) = setup();
        assert!(matches!(
            ctrl.get_motor_feedback(M1),
            Err(MotorError::NoFeedback(M1))
        ));
        assert_eq!(ctrl.last_feedback_age(M1), None);

        mock.push_rx(
            reply(M1, Message::MotorFeedback(feedback(1.0))).0,
            reply(M1, Message::MotorFeedback(feedback(1.0))).1,
        );
        assert_eq!(ctrl.poll().unwrap(), 1);

        let fb = ctrl.get_motor_feedback(M1).unwrap();
        assert!((fb.current_angle - 1.0).abs() < 1e-3);
        assert!((fb.current_temperature - 35.0).abs() < 1e-3);
        assert_eq!(fb.mode, ModeStatus::Run);
        let age = ctrl.last_feedback_age(M1).unwrap();
        assert!(age < Duration::from_secs(1));
        // the other motor is untouched
        assert_eq!(ctrl.last_feedback_age(M2), None);
    }

    #[test]
    fn command_replies_are_processed_after_sending() {
        let (mock, mut ctrl) = setup();
        let (rid, rdata) = reply(M1, Message::MotorFeedback(feedback(2.0)));
        mock.reply_on_send(id(3, HOST as u32, M1), [(rid, rdata)]);
        ctrl.enable_motor(M1).unwrap();
        assert!((ctrl.get_motor_feedback(M1).unwrap().current_angle - 2.0).abs() < 1e-3);
    }

    #[test]
    fn poll_drains_all_available_frames() {
        let (mock, mut ctrl) = setup();
        let (a, ad) = reply(M1, Message::MotorFeedback(feedback(0.5)));
        let (b, bd) = reply(M2, Message::MotorFeedback(feedback(-0.5)));
        mock.push_rx(a, ad);
        mock.push_rx(b, bd);
        mock.push_rx(30 << 24, [0; 8]); // undecodable: counted, ignored
        let (c, cd) = reply(99, Message::MotorFeedback(feedback(0.0))); // unknown motor
        mock.push_rx(c, cd);
        let (a2, a2d) = reply(M1, Message::MotorFeedback(feedback(0.75)));
        mock.push_rx(a2, a2d);

        assert_eq!(ctrl.poll().unwrap(), 5);
        assert_eq!(mock.pending_rx(), 0);
        assert_eq!(ctrl.poll().unwrap(), 0);
        assert!((ctrl.get_motor_feedback(M1).unwrap().current_angle - 0.75).abs() < 1e-3);
        assert!((ctrl.get_motor_feedback(M2).unwrap().current_angle + 0.5).abs() < 1e-3);
        assert!(ctrl.motor(99).is_none());
    }

    #[test]
    fn poll_surfaces_transport_errors() {
        let (mock, mut ctrl) = setup();
        mock.fail_next_recv(TransportError::BusOff);
        assert!(matches!(
            ctrl.poll(),
            Err(MotorError::Transport(TransportError::BusOff))
        ));
    }

    #[test]
    fn get_device_id_waits_for_reply_and_caches_it() {
        let (mock, mut ctrl) = setup();
        let uid = [1, 2, 3, 4, 5, 6, 7, 8];
        // spec 4.1.1 reply: bits 15-8 motor id, bits 7-0 = 0xFE
        mock.reply_on_send(id(0, HOST as u32, M1), [(id(0, M1 as u32, 0xFE), uid)]);
        assert_eq!(ctrl.get_device_id(M1).unwrap(), uid);
        assert_eq!(ctrl.get_device_id(M1).unwrap(), uid);
        assert_eq!(mock.sent().len(), 1, "second call must hit the cache");
    }

    #[test]
    fn huge_response_timeout_does_not_overflow() {
        let (mock, mut ctrl) = setup();
        ctrl.set_response_timeout(Duration::MAX);
        let uid = [8; 8];
        mock.reply_on_send(id(0, HOST as u32, M1), [(id(0, M1 as u32, 0xFE), uid)]);
        assert_eq!(ctrl.get_device_id(M1).unwrap(), uid);
    }

    #[test]
    fn get_device_id_times_out_without_reply() {
        let (_mock, mut ctrl) = setup();
        ctrl.set_response_timeout(Duration::from_millis(5));
        assert!(matches!(
            ctrl.get_device_id(M1),
            Err(MotorError::Timeout(M1))
        ));
    }

    #[test]
    fn read_parameter_returns_the_motor_reply() {
        let (mock, mut ctrl) = setup();
        let (rid, rdata) = reply(M2, Message::ReadSingleParam(Parameter::LimitSpd(12.5)));
        mock.reply_on_send(id(17, HOST as u32, M2), [(rid, rdata)]);
        let value = ctrl.read_parameter(M2, Parameter::LimitSpd(0.0)).unwrap();
        assert_eq!(value, Parameter::LimitSpd(12.5));
        assert_eq!(mock.sent()[0].1[..2], [0x17, 0x70]);
        assert_eq!(
            ctrl.motor(M2).unwrap().parameter(0x7017),
            Some(Parameter::LimitSpd(12.5))
        );
    }

    #[test]
    fn read_parameter_ignores_stale_values() {
        let (mock, mut ctrl) = setup();
        mock.push_rx(
            reply(M2, Message::ReadSingleParam(Parameter::Vbus(24.0))).0,
            reply(M2, Message::ReadSingleParam(Parameter::Vbus(24.0))).1,
        );
        ctrl.poll().unwrap();
        ctrl.set_response_timeout(Duration::from_millis(5));
        // no new reply: must time out instead of returning the cached value
        assert!(matches!(
            ctrl.read_parameter(M2, Parameter::Vbus(0.0)),
            Err(MotorError::Timeout(M2))
        ));
    }

    #[test]
    fn set_can_id_sends_comm_type_7_and_rekeys_the_motor() {
        let (mock, mut ctrl) = setup();
        ctrl.set_can_id(M1, 42).unwrap();
        assert_eq!(
            mock.sent(),
            vec![(id(7, (42 << 8) | HOST as u32, M1), [1, 0, 0, 0, 0, 0, 0, 0])]
        );
        assert!(ctrl.motor(M1).is_none());
        assert_eq!(ctrl.motor(42).unwrap().can_id, 42);
    }

    #[test]
    fn set_can_id_refuses_an_id_already_in_use() {
        let (mock, mut ctrl) = setup();
        assert!(matches!(
            ctrl.set_can_id(M1, M2),
            Err(MotorError::IdInUse(M2))
        ));
        assert!(mock.sent().is_empty());
    }

    #[test]
    fn error_reports_are_recorded() {
        let (mock, mut ctrl) = setup();
        let (rid, rdata) = reply(
            M1,
            Message::ErrorReport {
                fault: 0x80,
                warning: 1,
            },
        );
        mock.push_rx(rid, rdata);
        ctrl.poll().unwrap();
        let report = ctrl.motor(M1).unwrap().last_fault_report.unwrap();
        assert_eq!((report.fault, report.warning), (0x80, 1));
    }
}
