//! High-level controller for one or more CyberGear motors on a CAN bus.

use crate::motor::{CybergearMotor, FaultEvent, MotorError, Request};
use crate::proto::{
    CONFIG_INDEX_RANGE, CanFrame, ConfigValue, Frame, Message, ModeStatus, MotionControl,
    MotorFeedback, Parameter, ProtoError, RunMode, ValueError,
};
use crate::transport::{BusState, CanTransport, LogLimiter, TransportStats};
use log::{debug, info, trace, warn};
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
    /// Fault reports not yet taken by the caller (oldest first, bounded).
    fault_events: std::collections::VecDeque<FaultEvent>,
    stats: ControllerStats,
    unknown_log: LogLimiter,
    foreign_log: LogLimiter,
}

/// Counters of received frames the controller ignored.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct ControllerStats {
    /// Frames that failed to decode.
    pub undecodable: u64,
    /// Motor frames from an unregistered CAN id.
    pub from_unregistered: u64,
    /// Commands sent by another host to one of our motors.
    pub foreign_commands: u64,
    /// Replies/feedback addressed to another host.
    pub to_other_host: u64,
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
            fault_events: Default::default(),
            stats: ControllerStats::default(),
            unknown_log: LogLimiter::default(),
            foreign_log: LogLimiter::default(),
        }
    }

    /// Counters of ignored frames.
    pub fn stats(&self) -> ControllerStats {
        self.stats
    }

    /// State of the CAN controller as reported by the transport
    /// ([`BusState::ErrorPassive`] typically means the motor does not
    /// acknowledge frames; [`BusState::BusOff`] means nothing gets through).
    pub fn bus_state(&self) -> BusState {
        self.transport.bus_state()
    }

    /// Error/drop counters of the transport.
    pub fn transport_stats(&self) -> TransportStats {
        self.transport.stats()
    }

    /// Write a 0x2xxx configuration register (e.g. `CAN_TIMEOUT`) with a
    /// communication-type-18 frame (fire-and-forget). See
    /// [`CONFIG_INDEX_RANGE`]: whether the firmware honours such a write must
    /// be verified (read it back with
    /// [`read_config_register`](Self::read_config_register)).
    pub fn write_config_register(
        &mut self,
        motor_id: u8,
        index: u16,
        value: ConfigValue,
    ) -> Result<(), MotorError> {
        if !CONFIG_INDEX_RANGE.contains(&index) {
            return Err(MotorError::InvalidConfigIndex(index));
        }
        if let ConfigValue::F32(v) = value
            && !v.is_finite()
        {
            return Err(MotorError::InvalidValue(ValueError {
                name: "config register",
                index: Some(index),
                value: v,
                min: f32::MIN,
                max: f32::MAX,
            }));
        }
        let v = value.to_bytes();
        let i = index.to_le_bytes();
        self.send_raw(motor_id, 18, [i[0], i[1], 0, 0, v[0], v[1], v[2], v[3]])?;
        self.poll()?;
        Ok(())
    }

    /// Read a 0x2xxx configuration register (communication type 17) and
    /// return its raw bytes 4-7 (decode them according to the register type).
    ///
    /// App 1.2.1.5 answers type 17 for `0x2xxx` with **0** (it serves only the
    /// runtime parameters `0x7000..=0x7020`): use
    /// [`config::read_config_param`](crate::config::read_config_param) (type 9).
    pub fn read_config_register(
        &mut self,
        motor_id: u8,
        index: u16,
        timeout: Duration,
    ) -> Result<[u8; 4], MotorError> {
        if !CONFIG_INDEX_RANGE.contains(&index) {
            return Err(MotorError::InvalidConfigIndex(index));
        }
        self.registered(motor_id)?;
        self.poll()?;
        let since = self.registered(motor_id)?.rx_seq();
        let i = index.to_le_bytes();
        self.send_raw(motor_id, COMM_READ_PARAM, [i[0], i[1], 0, 0, 0, 0, 0, 0])?;
        let expect =
            Expect::new(motor_id, Request::ReadConfig(index), COMM_READ_PARAM).with_index(index);
        self.wait_for(expect, timeout, |m| m.config_since(index, since))
    }

    fn send_raw(&mut self, motor_id: u8, comm_type: u8, data: [u8; 8]) -> Result<(), MotorError> {
        self.registered(motor_id)?;
        let frame = CanFrame {
            ext_id: [motor_id, self.host_can_id, 0, comm_type],
            data,
        };
        trace!("tx {:08X} {:02X?}", frame.id(), frame.data);
        self.transport.send(frame.id(), &frame.data)?;
        Ok(())
    }

    /// At most this many untaken fault events are kept (the oldest are dropped).
    pub const MAX_FAULT_EVENTS: usize = 64;

    /// Fault reports (communication type 21) received since the last call,
    /// oldest first. Feed them to your safety logic: a motor fault must stop
    /// the application. [`poll`](Self::poll) and every other method that
    /// receives frames collect them.
    pub fn take_fault_events(&mut self) -> Vec<FaultEvent> {
        self.fault_events.drain(..).collect()
    }

    /// The motor's last fault report if it reports a fault and arrived after
    /// the last [`clear_fault`](Self::clear_fault). While one is active,
    /// [`enable_motor`](Self::enable_motor) fails with [`MotorError::Fault`].
    pub fn active_fault(&self, motor_id: u8) -> Option<FaultEvent> {
        self.motors.get(&motor_id)?.active_fault()
    }

    /// Stop the motor and clear its latched fault (communication type 4 with
    /// `data[0] = 1`). Fault reports received before this call no longer
    /// block [`enable_motor`](Self::enable_motor); a new report does.
    pub fn clear_fault(&mut self, motor_id: u8) -> Result<(), MotorError> {
        self.registered(motor_id)?;
        // A stop frame goes out even if draining fails (e.g. the bus-off
        // report is read here); the drain error is returned afterwards.
        let drained = self.poll();
        self.send(motor_id, Message::ClearFault)?;
        self.registered_mut(motor_id)?.mark_fault_cleared();
        drained?;
        self.poll()?;
        Ok(())
    }

    fn refuse_if_faulted(&self, motor_id: u8) -> Result<(), MotorError> {
        match self.registered(motor_id)?.active_fault() {
            Some(ev) => Err(MotorError::Fault {
                motor: motor_id,
                report: ev.report,
            }),
            None => Ok(()),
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
            // Undecodable frames are logged (debug) and counted.
            let _ = self.handle_frame(id, data);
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
        let expect = Expect::new(motor_id, Request::DeviceId, COMM_DEVICE_ID);
        self.wait_for(expect, self.response_timeout, |m| m.device_id)
    }

    /// Enable the motor (fire-and-forget). Pending frames are drained first;
    /// fails with [`MotorError::Fault`] without sending anything while a fault
    /// report is active (see [`active_fault`](Self::active_fault)).
    pub fn enable_motor(&mut self, motor_id: u8) -> Result<(), MotorError> {
        self.registered(motor_id)?;
        self.poll()?;
        self.refuse_if_faulted(motor_id)?;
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
        self.read_parameter_timeout(motor_id, param, self.response_timeout)
    }

    /// [`read_parameter`](Self::read_parameter) with an explicit timeout.
    pub fn read_parameter_timeout(
        &mut self,
        motor_id: u8,
        param: Parameter,
        timeout: Duration,
    ) -> Result<Parameter, MotorError> {
        let index = param.index();
        self.registered(motor_id)?;
        self.poll()?;
        let since = self.registered(motor_id)?.rx_seq();
        self.send(motor_id, Message::ReadSingleParam(param))?;
        let expect =
            Expect::new(motor_id, Request::ReadParameter(index), COMM_READ_PARAM).with_index(index);
        self.wait_for(expect, timeout, |m| m.parameter_since(index, since))
    }

    /// Write a parameter (fire-and-forget). The value is checked first
    /// ([`Parameter::validate`]); an invalid one fails with
    /// [`MotorError::InvalidValue`] and nothing is sent.
    pub fn write_parameter(&mut self, motor_id: u8, param: Parameter) -> Result<(), MotorError> {
        param.validate()?;
        self.command(motor_id, Message::WriteSingleParam(param))
    }

    /// Write a parameter, then read it back (communication type 17) and check
    /// it matches within `tolerance` (exactly for `RunMode`/`Rotation`).
    /// Returns the value read back. Each of the two exchanges waits at most
    /// `timeout`. Fails with [`MotorError::VerifyMismatch`] on a different
    /// value, [`MotorError::Timeout`] if the read is not answered.
    ///
    /// Meant for configuration and enable paths, not for per-tick setpoints.
    pub fn write_parameter_verified(
        &mut self,
        motor_id: u8,
        param: Parameter,
        tolerance: f32,
        timeout: Duration,
    ) -> Result<Parameter, MotorError> {
        self.write_parameter(motor_id, param)?;
        let read = self.read_parameter_timeout(motor_id, param, timeout)?;
        let same = match (param.as_f32(), read.as_f32()) {
            (Some(w), Some(r)) => (w - r).abs() <= tolerance.abs(),
            _ => read == param,
        };
        if same {
            Ok(read)
        } else {
            Err(MotorError::VerifyMismatch {
                motor: motor_id,
                written: param,
                read,
            })
        }
    }

    /// Enable and wait (at most `timeout`) for a feedback frame received after
    /// the Enable that shows the motor in `Run` mode without a fault. Returns
    /// that feedback. Fails with [`MotorError::Fault`] if a fault is active
    /// (nothing is sent) or reported meanwhile, [`MotorError::Unconfirmed`] if
    /// feedback arrived but never showed `Run`, [`MotorError::Timeout`] if no
    /// feedback arrived.
    pub fn enable_motor_confirmed(
        &mut self,
        motor_id: u8,
        timeout: Duration,
    ) -> Result<MotorFeedback, MotorError> {
        self.registered(motor_id)?;
        self.poll()?;
        self.refuse_if_faulted(motor_id)?;
        self.confirmed(
            motor_id,
            Message::EnableDevice,
            Request::Enable,
            timeout,
            |f| f.mode == ModeStatus::Run && !f.fault,
        )
    }

    /// Disable (stop) and wait (at most `timeout`) for feedback received after
    /// the Disable that shows the motor in `Reset` mode. See
    /// [`enable_motor_confirmed`](Self::enable_motor_confirmed) for the errors
    /// (a fault report during the wait does not fail a Disable).
    pub fn disable_motor_confirmed(
        &mut self,
        motor_id: u8,
        timeout: Duration,
    ) -> Result<MotorFeedback, MotorError> {
        self.confirmed_no_fault_check(
            motor_id,
            Message::DisableDevice,
            Request::Disable,
            timeout,
            |f| f.mode == ModeStatus::Reset,
        )
    }

    /// Set the mechanical zero and wait (at most `timeout`) for feedback
    /// received after the command.
    pub fn set_zero_position_confirmed(
        &mut self,
        motor_id: u8,
        timeout: Duration,
    ) -> Result<MotorFeedback, MotorError> {
        self.confirmed(
            motor_id,
            Message::SetMechanicalZeroPosition,
            Request::SetZero,
            timeout,
            |_| true,
        )
    }

    /// [`clear_fault`](Self::clear_fault) and wait (at most `timeout`) for
    /// feedback received after it that shows `Reset` mode and no fault flag.
    pub fn clear_fault_confirmed(
        &mut self,
        motor_id: u8,
        timeout: Duration,
    ) -> Result<MotorFeedback, MotorError> {
        self.registered(motor_id)?;
        // Reports already queued are processed before the clear mark.
        let drained = self.poll();
        self.registered_mut(motor_id)?.mark_fault_cleared();
        if let Err(e) = drained {
            // the stop frame still goes out
            self.send(motor_id, Message::ClearFault)?;
            return Err(e);
        }
        self.confirmed(
            motor_id,
            Message::ClearFault,
            Request::ClearFault,
            timeout,
            |f| f.mode == ModeStatus::Reset && !f.fault,
        )
    }

    /// Send `message` and wait for type-2 feedback received after it that
    /// satisfies `ok`; a fault report received meanwhile fails the request.
    fn confirmed(
        &mut self,
        motor_id: u8,
        message: Message,
        request: Request,
        timeout: Duration,
        ok: impl Fn(&MotorFeedback) -> bool,
    ) -> Result<MotorFeedback, MotorError> {
        self.confirm_impl(motor_id, message, request, timeout, ok, true)
    }

    fn confirmed_no_fault_check(
        &mut self,
        motor_id: u8,
        message: Message,
        request: Request,
        timeout: Duration,
        ok: impl Fn(&MotorFeedback) -> bool,
    ) -> Result<MotorFeedback, MotorError> {
        self.confirm_impl(motor_id, message, request, timeout, ok, false)
    }

    fn confirm_impl(
        &mut self,
        motor_id: u8,
        message: Message,
        request: Request,
        timeout: Duration,
        ok: impl Fn(&MotorFeedback) -> bool,
        fail_on_fault: bool,
    ) -> Result<MotorFeedback, MotorError> {
        self.registered(motor_id)?;
        let drained = self.poll();
        // A Disable / clear-fault still goes out when draining fails (e.g. the
        // bus-off report is read here): the error is returned after the send.
        let is_stop = matches!(message, Message::DisableDevice | Message::ClearFault);
        if let Err(e) = drained {
            if is_stop {
                self.send(motor_id, message)?;
            }
            return Err(e);
        }
        let since = self.registered(motor_id)?.rx_seq();
        self.send(motor_id, message)?;
        let expect = Expect::new(motor_id, request, COMM_FEEDBACK);
        let result = self.wait_for(expect, timeout, |m| {
            if fail_on_fault && let Some(ev) = m.active_fault().filter(|e| e.seq > since) {
                return Some(Err(MotorError::Fault {
                    motor: m.can_id,
                    report: ev.report,
                }));
            }
            m.feedback_since(since).filter(|f| ok(f)).map(Ok)
        });
        match result {
            Ok(r) => r,
            Err(MotorError::Timeout { motor, request }) => {
                match self
                    .motors
                    .get(&motor)
                    .and_then(|m| m.feedback_since(since))
                {
                    Some(feedback) => Err(MotorError::Unconfirmed {
                        motor,
                        request,
                        feedback,
                    }),
                    None => Err(MotorError::Timeout { motor, request }),
                }
            }
            Err(e) => Err(e),
        }
    }

    /// Operation-control mode command (communication type 1). Every field is
    /// checked first ([`MotionControl::validate`]); an invalid one fails with
    /// [`MotorError::InvalidValue`] and nothing is sent.
    pub fn motion_control(&mut self, motor_id: u8, mc: MotionControl) -> Result<(), MotorError> {
        mc.validate()?;
        self.command(motor_id, Message::MotionControl(mc))
    }

    /// Change a motor's CAN id. The motor answers from its new id with a
    /// device-id frame (communication type 0); only once that reply arrived
    /// (within the response timeout) is the motor state re-keyed under the new
    /// id. On [`MotorError::Timeout`] the state stays under the old id: check
    /// the motor (it may or may not have changed id) and
    /// [`add_motor`](Self::add_motor) the new id if needed.
    pub fn set_can_id(&mut self, old_can_id: u8, new_can_id: u8) -> Result<(), MotorError> {
        self.registered(old_can_id)?;
        if old_can_id != new_can_id && self.motors.contains_key(&new_can_id) {
            return Err(MotorError::IdInUse(new_can_id));
        }
        self.poll()?;
        // Track the reply under a temporary entry for the new id.
        let probe_registered = old_can_id != new_can_id;
        if probe_registered {
            self.motors
                .insert(new_can_id, CybergearMotor::new(new_can_id));
        }
        let since = self.registered(new_can_id)?.rx_seq();
        let sent = self.send(old_can_id, Message::SetCANID(new_can_id));
        let reply = sent.and_then(|()| {
            let expect = Expect::new(new_can_id, Request::SetCanId(new_can_id), COMM_DEVICE_ID);
            self.wait_for(expect, self.response_timeout, |m| {
                (m.rx_seq() > since).then_some(m.device_id).flatten()
            })
        });
        if probe_registered {
            self.motors.remove(&new_can_id);
        }
        match reply {
            Ok(device_id) => {
                if let Some(mut motor) = self.motors.remove(&old_can_id) {
                    motor.can_id = new_can_id;
                    motor.device_id = Some(device_id);
                    self.motors.insert(new_can_id, motor);
                }
                Ok(())
            }
            Err(MotorError::Timeout { .. }) => Err(MotorError::Timeout {
                motor: old_can_id,
                request: Request::SetCanId(new_can_id),
            }),
            Err(e) => Err(e),
        }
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

    /// Process incoming frames until `extract` yields a value or `timeout` expires.
    ///
    /// Returns [`MotorError::Protocol`] as soon as a frame of the expected
    /// type from the expected motor (and for the expected parameter index)
    /// fails to decode, and [`MotorError::Timeout`] if nothing usable arrived.
    fn wait_for<R>(
        &mut self,
        expect: Expect,
        timeout: Duration,
        extract: impl Fn(&CybergearMotor) -> Option<R>,
    ) -> Result<R, MotorError> {
        let deadline = crate::transport::deadline_after(timeout);
        let timed_out = || MotorError::Timeout {
            motor: expect.motor,
            request: expect.request,
        };
        loop {
            if let Some(value) = self.motors.get(&expect.motor).and_then(&extract) {
                return Ok(value);
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            match self.transport.recv(remaining)? {
                Some((id, data)) => {
                    if let Err(bad) = self.handle_frame(id, data)
                        && expect.matches(&bad)
                    {
                        return Err(MotorError::Protocol(bad.error));
                    }
                }
                None if remaining.is_zero() => return Err(timed_out()),
                // Transport returned early; retry until the deadline.
                None => {}
            }
            if Instant::now() >= deadline {
                return self
                    .motors
                    .get(&expect.motor)
                    .and_then(&extract)
                    .ok_or_else(timed_out);
            }
        }
    }

    /// Decode and dispatch one received frame. Returns the decode error (with
    /// what is known about the frame) when it could not be decoded.
    fn handle_frame(&mut self, id: u32, data: [u8; 8]) -> Result<(), Undecodable> {
        trace!("rx {id:08X} {data:02X?}");
        let can = CanFrame::from_id(id, data);
        if self.handle_config_reply(&can) {
            return Ok(());
        }
        let frame: Frame = match can.try_into() {
            Ok(frame) => frame,
            Err(error) => {
                self.stats.undecodable += 1;
                debug!("ignoring CAN frame {id:08X}: {error}");
                return Err(Undecodable::new(can, error));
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
            self.stats.to_other_host += 1;
            trace!(
                "ignoring {:?} from {} addressed to host {}",
                frame.message, frame.src_id, frame.dst_id
            );
            return Ok(());
        }

        let is_command = matches!(
            frame.message,
            Message::MotionControl(_)
                | Message::EnableDevice
                | Message::DisableDevice
                | Message::ClearFault
                | Message::SetMechanicalZeroPosition
                | Message::SetCANID(_)
                | Message::WriteSingleParam(_)
        );
        if is_command {
            // A command from (another) host. Worth knowing if it targets one of our motors.
            if self.motors.contains_key(&frame.dst_id) {
                self.stats.foreign_commands += 1;
                if let Some(suppressed) = self.foreign_log.ready() {
                    warn!(
                        "another host ({}) is commanding motor {}: {:?}; {suppressed} similar \
                         suppressed",
                        frame.src_id, frame.dst_id, frame.message
                    );
                }
            }
            return Ok(());
        }

        match self.motors.get_mut(&frame.src_id) {
            Some(motor) => {
                if !motor.process_incoming(&frame.message) {
                    trace!("ignoring {:?} from {}", frame.message, frame.src_id);
                }
                if let (Message::ErrorReport { .. }, Some(ev)) =
                    (frame.message, motor.last_fault_event())
                {
                    if ev.report.is_fault() {
                        warn!("motor {}: fault report: {}", ev.motor, ev.report);
                    } else {
                        info!("motor {}: fault report: {}", ev.motor, ev.report);
                    }
                    if self.fault_events.len() >= Self::MAX_FAULT_EVENTS {
                        self.fault_events.pop_front();
                    }
                    self.fault_events.push_back(ev);
                }
            }
            None => {
                self.stats.from_unregistered += 1;
                if let Some(suppressed) = self.unknown_log.ready() {
                    warn!(
                        "frame from unregistered motor {}: {:?}; {suppressed} similar suppressed",
                        frame.src_id, frame.message
                    );
                }
            }
        }
        Ok(())
    }

    /// A type-17 reply for a 0x2xxx configuration register (not a
    /// [`Parameter`]): store its raw value. Returns whether it was one.
    fn handle_config_reply(&mut self, can: &CanFrame) -> bool {
        let index = u16::from_le_bytes([can.data[0], can.data[1]]);
        if can.ext_id[3] != COMM_READ_PARAM
            || !CONFIG_INDEX_RANGE.contains(&index)
            || can.ext_id[0] != self.host_can_id
        {
            return false;
        }
        if let Some(motor) = self.motors.get_mut(&can.ext_id[1]) {
            motor.process_config_reply(index, [can.data[4], can.data[5], can.data[6], can.data[7]]);
        }
        true
    }
}

const COMM_DEVICE_ID: u8 = 0;
const COMM_FEEDBACK: u8 = 2;
const COMM_READ_PARAM: u8 = 17;

/// What a waiting request expects back.
#[derive(Debug, Clone, Copy)]
struct Expect {
    motor: u8,
    request: Request,
    comm_type: u8,
    index: Option<u16>,
}

impl Expect {
    fn new(motor: u8, request: Request, comm_type: u8) -> Self {
        Self {
            motor,
            request,
            comm_type,
            index: None,
        }
    }

    fn with_index(mut self, index: u16) -> Self {
        self.index = Some(index);
        self
    }

    /// Whether an undecodable frame is (as far as one can tell) the awaited reply.
    fn matches(&self, bad: &Undecodable) -> bool {
        bad.comm_type == self.comm_type
            && bad.src_id == self.motor
            && (self.index.is_none() || bad.index == self.index)
    }
}

/// A received frame that failed to decode.
#[derive(Debug, Clone, Copy)]
struct Undecodable {
    comm_type: u8,
    src_id: u8,
    /// Parameter index (bytes 0-1) for parameter frames.
    index: Option<u16>,
    error: ProtoError,
}

impl Undecodable {
    fn new(can: CanFrame, error: ProtoError) -> Self {
        let comm_type = can.ext_id[3];
        Self {
            comm_type,
            // Fault reports carry the motor id in bits 0-7, everything else in bits 8-15.
            src_id: if comm_type == 21 {
                can.ext_id[0]
            } else {
                can.ext_id[1]
            },
            index: matches!(comm_type, 17 | 18)
                .then(|| u16::from_le_bytes([can.data[0], can.data[1]])),
            error,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motor::{FaultFlags, MotorError, Request, WarningFlags};
    use crate::proto::{
        CanFrame, Frame, Message, ModeStatus, MotionControl, MotorFeedback, Parameter, RunMode,
    };
    use crate::transport::mock::MockTransport;
    use crate::transport::{BusState, TransportError};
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
    fn invalid_values_are_rejected_before_sending() {
        let (mock, mut ctrl) = setup();
        let r = ctrl.write_parameter(M1, Parameter::LimitTorque(f32::NAN));
        assert!(
            matches!(r, Err(MotorError::InvalidValue(ref e)) if e.index == Some(0x700B)),
            "{r:?}"
        );
        let mc = MotionControl {
            torque: 0.0,
            angle: f32::INFINITY,
            velocity: 0.0,
            kp: 1.0,
            kd: 0.1,
        };
        assert!(matches!(
            ctrl.motion_control(M1, mc),
            Err(MotorError::InvalidValue(_))
        ));
        assert!(matches!(ctrl.set_run_mode(M1, RunMode::Speed), Ok(())));
        assert_eq!(
            mock.sent().len(),
            1,
            "only the valid run-mode write is sent"
        );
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
            Err(MotorError::Timeout { motor: M1, .. })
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
            Err(MotorError::Timeout { motor: M2, .. })
        ));
    }

    #[test]
    fn timeout_names_the_request() {
        let (_mock, mut ctrl) = setup();
        ctrl.set_response_timeout(Duration::from_millis(2));
        match ctrl.read_parameter(M2, Parameter::Vbus(0.0)) {
            Err(MotorError::Timeout { motor, request }) => {
                assert_eq!(motor, M2);
                assert_eq!(request, Request::ReadParameter(0x701C));
            }
            other => panic!("{other:?}"),
        }
        match ctrl.get_device_id(M1) {
            Err(MotorError::Timeout { motor, request }) => {
                assert_eq!((motor, request), (M1, Request::DeviceId));
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn undecodable_frames_from_others_do_not_end_the_wait() {
        let (mock, mut ctrl) = setup();
        ctrl.set_response_timeout(Duration::from_millis(5));
        let bad_mode = [0x05, 0x70, 0, 0, 7, 0, 0, 0];
        // same type from the other motor, and an undecodable type from ours
        mock.reply_on_send(
            id(17, HOST as u32, M2),
            [
                (id(17, M1 as u32, HOST), bad_mode),
                (id(30, M2 as u32, HOST), [0; 8]),
            ],
        );
        let r = ctrl.read_parameter(M2, Parameter::RunMode(RunMode::Position));
        assert!(matches!(r, Err(MotorError::Timeout { .. })), "{r:?}");
    }

    #[test]
    fn undecodable_reply_for_another_index_is_not_ours() {
        let (mock, mut ctrl) = setup();
        ctrl.set_response_timeout(Duration::from_millis(5));
        // unknown index 0x7099 from the right motor: not the reply to a 0x7005 read
        mock.reply_on_send(
            id(17, HOST as u32, M2),
            [(id(17, M2 as u32, HOST), [0x99, 0x70, 0, 0, 0, 0, 0, 0])],
        );
        let r = ctrl.read_parameter(M2, Parameter::RunMode(RunMode::Position));
        assert!(matches!(r, Err(MotorError::Timeout { .. })), "{r:?}");
    }

    // A parameter reply must be finite: NaN *and* ±inf are protocol errors, never a value.
    #[test]
    fn non_finite_parameter_reply_is_never_returned() {
        for v in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let (mock, mut ctrl) = setup();
            ctrl.set_response_timeout(Duration::from_millis(5));
            let b = v.to_le_bytes();
            mock.reply_on_send(
                id(17, HOST as u32, M2),
                [(id(17, M2 as u32, HOST), [0x19, 0x70, 0, 0, b[0], b[1], b[2], b[3]])],
            );
            let r = ctrl.read_parameter(M2, Parameter::MechPos(0.0));
            assert!(
                matches!(
                    r,
                    Err(MotorError::Protocol(ProtoError::NonFiniteValue(0x7019)))
                ),
                "{v}: {r:?}"
            );
            assert_eq!(ctrl.motor(M2).unwrap().parameter(0x7019), None, "{v}");
        }
    }

    // A valid reply for another index is never returned for the requested one.
    #[test]
    fn reply_for_another_index_is_not_the_answer() {
        let (mock, mut ctrl) = setup();
        ctrl.set_response_timeout(Duration::from_millis(5));
        mock.reply_on_send(
            id(17, HOST as u32, M2),
            [reply(M2, Message::ReadSingleParam(Parameter::LocRef(-5.0e10)))],
        );
        let r = ctrl.read_parameter(M2, Parameter::MechPos(0.0));
        assert!(
            matches!(r, Err(MotorError::Timeout { motor: M2, .. })),
            "{r:?}"
        );
    }

    // A reply for the requested index from another motor (or to another
    // host) is not the answer either.
    #[test]
    fn reply_from_another_motor_or_to_another_host_is_not_the_answer() {
        let (mock, mut ctrl) = setup();
        ctrl.set_response_timeout(Duration::from_millis(5));
        let other_host: CanFrame = Frame {
            src_id: M2,
            dst_id: HOST + 1,
            message: Message::ReadSingleParam(Parameter::MechPos(-7.0e10)),
        }
        .into();
        mock.reply_on_send(
            id(17, HOST as u32, M2),
            [
                reply(M1, Message::ReadSingleParam(Parameter::MechPos(-6.0e10))),
                (other_host.id(), other_host.data),
            ],
        );
        let r = ctrl.read_parameter(M2, Parameter::MechPos(0.0));
        assert!(
            matches!(r, Err(MotorError::Timeout { motor: M2, .. })),
            "{r:?}"
        );
    }

    fn fb_mode(angle: f32, mode: ModeStatus) -> (u32, [u8; 8]) {
        let mut f = feedback(angle);
        f.mode = mode;
        reply(M1, Message::MotorFeedback(f))
    }

    const T: Duration = Duration::from_millis(20);

    #[test]
    fn enable_confirmed_returns_the_feedback_sent_after_the_enable() {
        let (mock, mut ctrl) = setup();
        mock.reply_on_send(id(3, HOST as u32, M1), [fb_mode(0.5, ModeStatus::Run)]);
        let fb = ctrl.enable_motor_confirmed(M1, T).unwrap();
        assert_eq!(fb.mode, ModeStatus::Run);
        assert_eq!(mock.sent(), vec![(id(3, HOST as u32, M1), [0; 8])]);
    }

    #[test]
    fn enable_confirmed_times_out_without_feedback() {
        let (mock, mut ctrl) = setup();
        // feedback queued *before* the Enable must not confirm it
        let (i, d) = fb_mode(0.5, ModeStatus::Run);
        mock.push_rx(i, d);
        let r = ctrl.enable_motor_confirmed(M1, Duration::from_millis(5));
        assert!(
            matches!(
                r,
                Err(MotorError::Timeout {
                    motor: M1,
                    request: Request::Enable
                })
            ),
            "{r:?}"
        );
    }

    #[test]
    fn late_confirmation_is_a_timeout() {
        let (mock, mut ctrl) = setup();
        mock.reply_on_send_after(
            id(3, HOST as u32, M1),
            [fb_mode(0.5, ModeStatus::Run)],
            Duration::from_millis(300),
        );
        let r = ctrl.enable_motor_confirmed(M1, Duration::from_millis(5));
        assert!(matches!(r, Err(MotorError::Timeout { .. })), "{r:?}");
    }

    #[test]
    fn enable_confirmed_skips_in_flight_reset_feedback() {
        let (mock, mut ctrl) = setup();
        // the reply to an earlier write (still Reset) arrives first
        mock.reply_on_send(
            id(3, HOST as u32, M1),
            [
                fb_mode(0.5, ModeStatus::Reset),
                fb_mode(0.5, ModeStatus::Run),
            ],
        );
        assert_eq!(
            ctrl.enable_motor_confirmed(M1, T).unwrap().mode,
            ModeStatus::Run
        );
    }

    #[test]
    fn enable_not_taking_effect_is_unconfirmed() {
        let (mock, mut ctrl) = setup();
        mock.reply_on_send(id(3, HOST as u32, M1), [fb_mode(0.5, ModeStatus::Reset)]);
        let r = ctrl.enable_motor_confirmed(M1, Duration::from_millis(5));
        match r {
            Err(MotorError::Unconfirmed {
                motor,
                request,
                feedback,
            }) => {
                assert_eq!((motor, request), (M1, Request::Enable));
                assert_eq!(feedback.mode, ModeStatus::Reset);
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn enable_confirmed_fails_on_a_fault_report() {
        let (mock, mut ctrl) = setup();
        mock.reply_on_send(
            id(3, HOST as u32, M1),
            [fault_report(M1, FaultFlags::OVERVOLTAGE.bits(), 0)],
        );
        let r = ctrl.enable_motor_confirmed(M1, T);
        assert!(
            matches!(r, Err(MotorError::Fault { motor: M1, .. })),
            "{r:?}"
        );
    }

    #[test]
    fn disable_confirmed_requires_reset_mode() {
        let (mock, mut ctrl) = setup();
        mock.reply_on_send(id(4, HOST as u32, M1), [fb_mode(0.5, ModeStatus::Run)]);
        let r = ctrl.disable_motor_confirmed(M1, Duration::from_millis(5));
        assert!(
            matches!(
                r,
                Err(MotorError::Unconfirmed {
                    request: Request::Disable,
                    ..
                })
            ),
            "{r:?}"
        );
        mock.reply_on_send(id(4, HOST as u32, M1), [fb_mode(0.5, ModeStatus::Reset)]);
        assert_eq!(
            ctrl.disable_motor_confirmed(M1, T).unwrap().mode,
            ModeStatus::Reset
        );
    }

    #[test]
    fn set_zero_and_clear_fault_confirmed() {
        let (mock, mut ctrl) = setup();
        mock.reply_on_send(id(6, HOST as u32, M1), [fb_mode(0.0, ModeStatus::Reset)]);
        ctrl.set_zero_position_confirmed(M1, T).unwrap();
        assert_eq!(
            mock.sent()[0],
            (id(6, HOST as u32, M1), [1, 0, 0, 0, 0, 0, 0, 0])
        );
        let r = ctrl.set_zero_position_confirmed(M1, Duration::from_millis(5));
        assert!(
            matches!(
                r,
                Err(MotorError::Timeout {
                    request: Request::SetZero,
                    ..
                })
            ),
            "{r:?}"
        );

        let (i, d) = fault_report(M1, 1, 0);
        mock.push_rx(i, d);
        ctrl.poll().unwrap();
        mock.reply_on_send(id(4, HOST as u32, M1), [fb_mode(0.0, ModeStatus::Reset)]);
        ctrl.clear_fault_confirmed(M1, T).unwrap();
        assert!(ctrl.active_fault(M1).is_none());
        assert_eq!(mock.sent().last().unwrap().1, [1, 0, 0, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn clear_fault_confirmed_fails_while_feedback_still_shows_a_fault() {
        let (mock, mut ctrl) = setup();
        let mut f = feedback(0.0);
        f.mode = ModeStatus::Reset;
        f.fault = true;
        f.over_current = true;
        mock.reply_on_send(
            id(4, HOST as u32, M1),
            [reply(M1, Message::MotorFeedback(f))],
        );
        let r = ctrl.clear_fault_confirmed(M1, Duration::from_millis(5));
        assert!(
            matches!(
                r,
                Err(MotorError::Unconfirmed {
                    request: Request::ClearFault,
                    ..
                })
            ),
            "{r:?}"
        );
    }

    #[test]
    fn verified_write_reads_the_value_back() {
        let (mock, mut ctrl) = setup();
        let (ri, rd) = reply(M1, Message::ReadSingleParam(Parameter::LimitTorque(0.7)));
        mock.reply_on_send(id(17, HOST as u32, M1), [(ri, rd)]);
        let got = ctrl
            .write_parameter_verified(M1, Parameter::LimitTorque(0.7), 1e-4, T)
            .unwrap();
        assert_eq!(got, Parameter::LimitTorque(0.7));
        let sent = mock.sent();
        assert_eq!(sent[0].0, id(18, HOST as u32, M1));
        assert_eq!(sent[1].0, id(17, HOST as u32, M1));
        assert_eq!(sent[1].1[..2], [0x0B, 0x70]);
    }

    #[test]
    fn verified_write_reports_a_mismatch() {
        let (mock, mut ctrl) = setup();
        let (ri, rd) = reply(M1, Message::ReadSingleParam(Parameter::LimitTorque(12.0)));
        mock.reply_on_send(id(17, HOST as u32, M1), [(ri, rd)]);
        let r = ctrl.write_parameter_verified(M1, Parameter::LimitTorque(0.7), 1e-3, T);
        match r {
            Err(MotorError::VerifyMismatch {
                motor,
                written,
                read,
            }) => {
                assert_eq!(motor, M1);
                assert_eq!(written, Parameter::LimitTorque(0.7));
                assert_eq!(read, Parameter::LimitTorque(12.0));
            }
            other => panic!("{other:?}"),
        }
        // no read-back at all
        let r = ctrl.write_parameter_verified(
            M1,
            Parameter::RunMode(RunMode::Position),
            0.0,
            Duration::from_millis(5),
        );
        assert!(
            matches!(
                r,
                Err(MotorError::Timeout {
                    request: Request::ReadParameter(0x7005),
                    ..
                })
            ),
            "{r:?}"
        );
        // invalid values are refused before anything is sent
        let n = mock.sent().len();
        assert!(matches!(
            ctrl.write_parameter_verified(M1, Parameter::LimitCur(99.0), 0.1, T),
            Err(MotorError::InvalidValue(_))
        ));
        assert_eq!(mock.sent().len(), n);
    }

    #[test]
    fn set_can_id_waits_for_the_reply_from_the_new_id() {
        let (mock, mut ctrl) = setup();
        ctrl.set_response_timeout(Duration::from_millis(5));
        // no reply: not re-keyed
        let r = ctrl.set_can_id(M1, 42);
        assert!(
            matches!(
                r,
                Err(MotorError::Timeout {
                    motor: M1,
                    request: Request::SetCanId(42)
                })
            ),
            "{r:?}"
        );
        assert!(ctrl.motor(M1).is_some());
        assert!(ctrl.motor(42).is_none());
        // a type-0 reply from the *old* id does not count
        mock.reply_on_send(
            id(7, (42 << 8) | HOST as u32, M1),
            [(id(0, M1 as u32, 0xFE), [9; 8])],
        );
        assert!(ctrl.set_can_id(M1, 42).is_err());
        assert!(ctrl.motor(42).is_none());
    }

    #[test]
    fn set_can_id_sends_comm_type_7_and_rekeys_the_motor() {
        let (mock, mut ctrl) = setup();
        let uid = [1, 2, 3, 4, 5, 6, 7, 8];
        mock.reply_on_send(id(7, (42 << 8) | HOST as u32, M1), [(id(0, 42, 0xFE), uid)]);
        ctrl.set_can_id(M1, 42).unwrap();
        assert_eq!(
            mock.sent(),
            vec![(id(7, (42 << 8) | HOST as u32, M1), [1, 0, 0, 0, 0, 0, 0, 0])]
        );
        assert!(ctrl.motor(M1).is_none());
        assert_eq!(ctrl.motor(42).unwrap().can_id, 42);
        assert_eq!(ctrl.motor(42).unwrap().device_id, Some(uid));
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

    fn fault_report(src: u8, fault: u32, warning: u32) -> (u32, [u8; 8]) {
        reply(src, Message::ErrorReport { fault, warning })
    }

    #[test]
    fn fault_reports_are_returned_as_events() {
        let (mock, mut ctrl) = setup();
        let (rid, rdata) = fault_report(M1, 0b1010, 0);
        mock.push_rx(rid, rdata);
        ctrl.poll().unwrap();
        let events = ctrl.take_fault_events();
        assert_eq!(events.len(), 1);
        let ev = events[0];
        assert_eq!(ev.motor, M1);
        assert!(ev.seq > 0);
        let faults = ev.report.faults();
        assert!(faults.contains(FaultFlags::OVERVOLTAGE));
        assert!(faults.contains(FaultFlags::DRIVER_CHIP));
        assert!(!faults.contains(FaultFlags::UNDERVOLTAGE));
        assert!(ev.report.is_fault());
        assert!(ctrl.take_fault_events().is_empty(), "events are taken once");
        assert_eq!(ctrl.active_fault(M1).map(|e| e.seq), Some(ev.seq));
    }

    #[test]
    fn enable_is_refused_while_a_fault_is_active() {
        let (mock, mut ctrl) = setup();
        let (rid, rdata) = fault_report(M1, FaultFlags::OVERVOLTAGE.bits(), 0);
        mock.push_rx(rid, rdata);
        match ctrl.enable_motor(M1) {
            Err(MotorError::Fault { motor, report }) => {
                assert_eq!(motor, M1);
                assert!(report.faults().contains(FaultFlags::OVERVOLTAGE));
            }
            other => panic!("{other:?}"),
        }
        assert!(mock.sent().is_empty(), "Enable frame sent");
        // the other motor is unaffected
        ctrl.enable_motor(M2).unwrap();
    }

    #[test]
    fn clear_fault_sends_type_4_with_data_1_and_allows_enable() {
        let (mock, mut ctrl) = setup();
        let (rid, rdata) = fault_report(M1, 1, 0);
        mock.push_rx(rid, rdata);
        ctrl.poll().unwrap();
        ctrl.clear_fault(M1).unwrap();
        assert_eq!(
            mock.take_sent(),
            vec![(id(4, HOST as u32, M1), [1, 0, 0, 0, 0, 0, 0, 0])]
        );
        assert!(ctrl.active_fault(M1).is_none());
        ctrl.enable_motor(M1).unwrap();
        // a new report after the clear blocks again
        mock.push_rx(rid, rdata);
        assert!(matches!(
            ctrl.enable_motor(M1),
            Err(MotorError::Fault { .. })
        ));
    }

    #[test]
    fn fault_free_report_or_warning_does_not_block_enable() {
        let (mock, mut ctrl) = setup();
        let (rid, rdata) = fault_report(M1, 1, 0);
        mock.push_rx(rid, rdata);
        // the motor reports the fault gone, with an over-temperature warning
        let (rid, rdata) = fault_report(M1, 0, 1);
        mock.push_rx(rid, rdata);
        ctrl.poll().unwrap();
        let events = ctrl.take_fault_events();
        assert_eq!(events.len(), 2);
        assert!(
            events[1]
                .report
                .warnings()
                .contains(WarningFlags::OVER_TEMPERATURE)
        );
        assert!(!events[1].report.is_fault());
        ctrl.enable_motor(M1).unwrap();
    }

    #[test]
    fn ignored_frames_are_counted() {
        let (mock, mut ctrl) = setup();
        for _ in 0..3 {
            let (i, d) = reply(99, Message::MotorFeedback(feedback(0.0)));
            mock.push_rx(i, d);
        }
        mock.push_rx(30 << 24, [0; 8]);
        // another host commanding our motor
        mock.push_rx(id(3, 0x33, M1), [0; 8]);
        // feedback for another host
        let c: CanFrame = Frame {
            src_id: M1,
            dst_id: 0x33,
            message: Message::MotorFeedback(feedback(0.0)),
        }
        .into();
        mock.push_rx(c.id(), c.data);
        assert_eq!(ctrl.poll().unwrap(), 6);
        let st = ctrl.stats();
        assert_eq!(st.from_unregistered, 3);
        assert_eq!(st.undecodable, 1);
        assert_eq!(st.foreign_commands, 1);
        assert_eq!(st.to_other_host, 1);
    }

    #[test]
    fn bus_state_comes_from_the_transport() {
        let (mock, ctrl) = setup();
        assert_eq!(ctrl.bus_state(), BusState::ErrorActive);
        mock.set_bus_state(BusState::ErrorPassive);
        assert_eq!(ctrl.bus_state(), BusState::ErrorPassive);
    }

    #[test]
    fn config_register_write_uses_type_18_layout() {
        let (mock, mut ctrl) = setup();
        ctrl.write_config_register(M1, 0x200C, ConfigValue::U32(4000))
            .unwrap();
        let v = 4000u32.to_le_bytes();
        assert_eq!(
            mock.sent(),
            vec![(
                id(18, HOST as u32, M1),
                [0x0C, 0x20, 0, 0, v[0], v[1], v[2], v[3]]
            )]
        );
        // only 0x2000..=0x2FFF, finite floats
        assert!(matches!(
            ctrl.write_config_register(M1, 0x7016, ConfigValue::U32(1)),
            Err(MotorError::InvalidConfigIndex(0x7016))
        ));
        assert!(matches!(
            ctrl.write_config_register(M1, 0x2007, ConfigValue::F32(f32::NAN)),
            Err(MotorError::InvalidValue(_))
        ));
        assert_eq!(mock.sent().len(), 1);
    }

    #[test]
    fn config_register_read_returns_the_raw_value() {
        let (mock, mut ctrl) = setup();
        let v = 20000u32.to_le_bytes();
        mock.reply_on_send(
            id(17, HOST as u32, M1),
            [(
                id(17, M1 as u32, HOST),
                [0x0C, 0x20, 0, 0, v[0], v[1], v[2], v[3]],
            )],
        );
        let raw = ctrl.read_config_register(M1, 0x200C, T).unwrap();
        assert_eq!(u32::from_le_bytes(raw), 20000);
        assert_eq!(mock.sent()[0].1[..2], [0x0C, 0x20]);
        let r = ctrl.read_config_register(M1, 0x200C, Duration::from_millis(5));
        assert!(
            matches!(
                r,
                Err(MotorError::Timeout {
                    request: Request::ReadConfig(0x200C),
                    ..
                })
            ),
            "{r:?}"
        );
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
