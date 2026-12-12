# Changelog

## 0.2.0

Error-handling release: every failure of the bus or the motor is reported to
the caller instead of being logged and dropped.

### Breaking

- `MotorError::Timeout(u8)` is now `MotorError::Timeout { motor, request }`
  (`Request` names the unanswered command, e.g. `ReadParameter(0x7019)`).
- `MotorFeedback` implements `TryFrom<CanFrame>` instead of `From`: feedback
  mode bits `0b11` are `ProtoError::InvalidMode` (they used to decode as `Reset`).
- `Message::ClearFault` (communication type 4 with `data[0] = 1`) is a new variant.
- `enable_motor` fails with `MotorError::Fault` (and sends nothing) while a
  type-21 fault report received after the last `clear_fault` is active.
- `write_parameter` and `motion_control` reject non-finite or out-of-range values
  with `MotorError::InvalidValue` (nothing is sent). Ranges are the manual's:
  `limit_torque` 0..12, `limit_spd` 0..30, `limit_cur` 0..23, `spd_ref` ±30,
  `iq_ref` ±23, `cur_filt_gain` 0..1, gains ≥ 0; `loc_ref` finite only
  (multi-turn). Motion control: torque ±12, angle ±4π, velocity ±30, kp 0..500,
  kd 0..5.
- `set_can_id` waits for the type-0 reply from the new id before re-keying the
  motor; it returns `Timeout { request: SetCanId(new) }` without one.
- `CanUsbTransport` is generic over its link (`CanUsbTransport<P = TTYPort>`)
  and enables the dongle's automatic retransmission by default.
- SocketCAN `DEFAULT_TX_TIMEOUT` is 2 ms (was 10 ms); `set_tx_timeout` caps at 100 ms.
- Received frames whose DLC is not 8 are dropped (and counted) instead of
  zero-padded, on every transport.

### Fixed

- A late reply to an earlier, timed-out `read_parameter` that was already
  queued was returned by the next read. Reads now drain pending frames first
  and only accept a reply received after the request was sent.
- SocketCAN reported bus-off once, then carried on as if the bus worked. Bus-off
  is now sticky: every `send`/`recv` fails with `TransportError::BusOff` until
  the kernel reports the controller restarted. Error-passive is surfaced through
  `bus_state()`. The socket subscribes to missing-ACK and TX-timeout errors;
  `ENOBUFS` comes from `libc`.
- Type-21 fault reports were stored but never reported. They are decoded
  (`FaultFlags`, `WarningFlags`), queued as `FaultEvent`s (`take_fault_events`)
  and block `enable_motor` until `clear_fault`.
- An undecodable reply from the awaited motor was reported as a timeout; it is
  now `MotorError::Protocol`.
- Parameter replies carrying NaN/infinity are `ProtoError::NonFiniteValue`.
- Replies and feedback addressed to another host are ignored.
- The USB dongle: explicit write timeout, a partially written frame is padded
  before the next one so the dongle's framing resyncs, end of file on the port
  is `TransportError::Disconnected`.

### Added

- Confirmed commands for enable/disable/config paths:
  `enable_motor_confirmed`, `disable_motor_confirmed`,
  `set_zero_position_confirmed`, `clear_fault_confirmed` wait for a type-2
  feedback frame received after the command that shows the expected state
  (`Run` / `Reset` / no fault) and fail with `Timeout`, `Unconfirmed` or `Fault`.
  The fire-and-forget methods remain for per-tick setpoints.
- `write_parameter_verified` (write, read back via type 17, compare within a
  tolerance; `MotorError::VerifyMismatch`), `read_parameter_timeout`.
- `clear_fault`, `active_fault`, `take_fault_events`.
- `write_config_register` / `read_config_register` for the 0x2xxx registers
  (`CAN_TIMEOUT`, ...), `ConfigValue`.
- `CanTransport::bus_state()` / `stats()` (default methods), `BusState`,
  `TransportStats`, `BusMonitor`; `Controller::bus_state()`,
  `transport_stats()`, `stats()` (`ControllerStats`).
- Rate-limited warnings for frames from unknown motors and for other hosts
  commanding our motors.
- `MockTransport`: delayed replies (`push_rx_after`, `reply_on_send_after`),
  reordering (`push_rx_front`), short frames (`push_rx_raw`), blocking
  `recv` that honours its timeout (`set_blocking_recv`), bus-state injection
  (`set_bus_state`, sticky bus-off), and a `set_responder` closure that
  computes replies from each sent frame (to simulate a motor).
- `CanUsbConfig`, `CanUsbTransport::open_with`/`from_link`, `SerialLink`.

## 0.1.0

Initial library: protocol, `Controller`, `CanTransport` with SocketCAN, USB
dongle and mock transports.
