# Changelog

## Unreleased

- `firmware` module: firmware version read-out (type 0 MCU UID, type 9 string
  parameters such as `AppCodeVersion` 0x1003) and firmware update over CAN with
  the vendor OTA protocol (types 11-14: start, info, 8-byte data packets, end),
  image validation (`FirmwareImage`, known official images), `stop_confirmed`.
  Specified from Xiaomi's CyberGear Debugger, RobStride's published OTA
  protocol and the CyberGear bootloader's code; tested against a simulated
  bootloader only.
  - Transport errors carry the update stage (`FirmwareError::Transport { stage,
    source }`); a briefly full transmit queue is retried
    (`TX_QUEUE_FULL_RETRIES`).
  - A data refusal naming the packet just sent (the late answer to an earlier
    re-send) is skipped: an ack later than the ack timeout no longer shifts
    the replies against the packets.
  - Known images are matched by length, CRC-32 and SHA-256 (new dependency
    `sha2`).
  - Type-9 string replies are assembled by chunk number (byte 3), restarting
    on a chunk out of sequence.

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
- `ProtoError` is `#[non_exhaustive]` and has new variants `InvalidMode` and
  `NonFiniteValue`: exhaustive matches on it no longer compile.
- `TransportError` has a new variant `LinkBroken` (it was already
  `#[non_exhaustive]`).
- `TransportStats::discarded_while_bus_off` and
  `BusMonitor::note_discarded_while_bus_off` are gone (data frames are no
  longer discarded while bus-off, see below).
- `MockTransport::set_bus_state` no longer makes `send`/`recv` fail: the bus
  state never blocks traffic, like on SocketCAN.

### Changed after the second review (MCP2515 behaviour)

- **The bus state never refuses a send.** With `restart-ms` the MCP2515
  driver restarts the controller after bus-off without a "restarted" frame and
  reports the return to error-active with an error frame that carries no class
  bit (dropped by the error filter), so the 0.2.0 draft's sticky bus-off never
  ended. Now frames always go to the kernel, whose write fails if the
  controller really is still off the bus (SocketCAN maps a full TX queue while
  bus-off to `TransportError::BusOff`). `recv` returns `BusOff` once, when it
  reads the bus-off report; `bus_state()` stays `BusOff` until a data frame
  is received (the controller is back on the bus), a restart / error-active
  frame arrives, or netlink reports a better state.
- **Netlink controller state.** `SocketCanTransport` reads `IFLA_CAN_STATE`
  (socketcan's `netlink` feature, now enabled) every 100 ms while the state is
  not error-active and every second otherwise. If netlink is unavailable or
  fails, the error-frame / data-frame rules apply and it is retried after 5 s.
  A stopped or sleeping interface reads as `BusOff`.
- **The netlink read never runs in `send`/`recv`** (final review I-A). It is
  an `RTM_GETLINK` under the kernel's global RTNL lock with no timeout, and it
  used to run inside `send`/`recv` (the 200 Hz control loop). It now runs on a
  background thread owned by the transport (`bus::StateProbe`, also exported
  as `transport::StateProbe`), at the same rate (100 ms while not
  error-active, 1 s otherwise, 5 s after a failure; woken at once when an
  error frame degrades the state). The thread publishes the result through an
  atomic; `send`/`recv` only read it. A state read older than the last error
  frame (or frame-driven change) is ignored. The thread stops when the
  transport is dropped (a read stuck in the kernel is left behind after
  200 ms, `PROBE_STOP_TIMEOUT`). No receive timeout is set on the netlink
  socket: socketcan 4's `CanInterface` opens a fresh socket per query and does
  not expose it. The first result is logged at startup (info; a failure at
  warn, once until a read succeeds again).
- **A dead or stuck state-read thread is detected.** If the `StateProbe`
  thread has exited (e.g. the probe panicked) or has published nothing for
  three times its planned interval plus 5 s (`PROBE_RETRY`) — a read stuck in
  the kernel — `apply_to` treats it as a failed read: the netlink state stops
  being authoritative and the data-frame decay below applies again. Warned
  once; the probe counts again as soon as the thread publishes a new result.
- **Error-passive / error-warning decay.** Without a working netlink read,
  they end once a data frame arrives 250 ms (`ERROR_DECAY`,
  `set_error_decay`) after the last error frame, so a motor powered after the
  controller went error-passive no longer leaves it latched forever.
- `BusMonitor` gained `on_error_frame_at`, `on_data_frame`, `poll_probe`,
  `on_probe`, `probe_due`, `set_state`, `set_error_decay`;
  `TransportStats::restarts` counts every bus-off recovery.
- `disable_motor_confirmed`, `clear_fault` and `clear_fault_confirmed` send
  their stop frame even when draining the receive queue first fails (e.g. it
  reads the bus-off report); the drain error is returned after the send. An
  Enable is still not sent after a failed drain.
- USB dongle: a frame only partly written is no longer completed with zero
  filler (which could form a valid frame with the right id and zeroed data,
  e.g. `LocRef = 0`, on a dongle that ignores the trailer). The transport is
  marked broken: every later call fails with `TransportError::LinkBroken`
  until it is reopened (which re-sends the init command).
- `MockTransport`: `push_rx_error` (SocketCAN error frames processed by the
  same `BusMonitor`), `set_error_decay`, `set_probed_state` (simulated netlink
  read); received data frames update the bus state.

### Fixed

- A late reply to an earlier, timed-out `read_parameter` that was already
  queued was returned by the next read. Reads now drain pending frames first
  and only accept a reply received after the request was sent.
- SocketCAN reported bus-off once, then carried on as if the bus worked.
  Bus-off and error-passive are now tracked in `bus_state()` (see "Changed
  after the second review" for how they end). The socket subscribes to
  missing-ACK and TX-timeout errors; `ENOBUFS` comes from `libc`.
- Type-21 fault reports were stored but never reported. They are decoded
  (`FaultFlags`, `WarningFlags`), queued as `FaultEvent`s (`take_fault_events`)
  and block `enable_motor` until `clear_fault`.
- An undecodable reply from the awaited motor was reported as a timeout; it is
  now `MotorError::Protocol`.
- Parameter replies carrying NaN/infinity are `ProtoError::NonFiniteValue`.
- Replies and feedback addressed to another host are ignored.
- The USB dongle: explicit write timeout, end of file on the port is
  `TransportError::Disconnected`, a partial write breaks the link
  (`LinkBroken`).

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
  (`set_bus_state`, `push_rx_error`, `set_probed_state`), and a `set_responder` closure that
  computes replies from each sent frame (to simulate a motor).
- `CanUsbConfig`, `CanUsbTransport::open_with`/`from_link`, `SerialLink`.

## 0.1.0

Initial library: protocol, `Controller`, `CanTransport` with SocketCAN, USB
dongle and mock transports.
