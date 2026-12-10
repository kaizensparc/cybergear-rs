# cybergear-rs

Rust driver for the Xiaomi CyberGear micromotor (CAN protocol, 29-bit extended
frames at 1 Mbit/s) with pluggable CAN transports.

- `proto` — frame encoding/decoding (`CanFrame`, `Frame`, `Message`, `Parameter`,
  `MotionControl`, `MotorFeedback`, …)
- `transport` — the `CanTransport` trait and its implementations
- `controller` — `Controller<T: CanTransport>`, drives one or more motors
- `motor` — per-motor state (`CybergearMotor`) and `MotorError`

## Cargo features

| Feature     | Default | Description |
|-------------|---------|-------------|
| `socketcan` | yes     | `transport::socketcan::SocketCanTransport` (Linux SocketCAN). Compiles to nothing on non-Linux targets. |
| `canusb`    | no      | `transport::canusb::CanUsbTransport` for the Waveshare USB-CAN-A serial dongle (unix). |

`transport::mock::MockTransport` is always available for tests: it records sent
frames, replays scripted replies and can inject errors.

```toml
[dependencies]
cybergear-rs = { git = "https://github.com/kaizensparc/cybergear-rs", branch = "socketcan" }
# USB dongle instead / in addition:
# cybergear-rs = { git = "...", branch = "socketcan", features = ["canusb"] }
```

## Usage (SocketCAN)

```rust
use cybergear_rs::proto::{Parameter, RunMode};
use cybergear_rs::transport::socketcan::SocketCanTransport;
use cybergear_rs::Controller;
use std::time::Duration;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let bus = SocketCanTransport::open("can0")?;
    let mut motors = Controller::new(bus, 0x01 /* host CAN id */, [127, 64]);

    motors.set_run_mode(127, RunMode::Position)?;
    motors.enable_motor(127)?;
    motors.write_parameter(127, Parameter::LimitSpd(10.0))?;

    for _ in 0..500 {
        // The motor answers every command with a feedback frame (type 2).
        motors.write_parameter(127, Parameter::LocRef(1.57))?;
        motors.poll()?; // drain all pending frames, never blocks
        if let Ok(fb) = motors.get_motor_feedback(127) {
            println!("angle {:.3} rad, {:.1} °C", fb.current_angle, fb.current_temperature);
        }
        if motors.last_feedback_age(127) > Some(Duration::from_millis(100)) {
            eprintln!("motor 127 feedback is stale");
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    motors.disable_motor(127)?;
    Ok(())
}
```

CyberGear motors only send feedback in reply to a command, so a control loop
should send a setpoint (or any command) every cycle and then `poll()`.
Command methods (`enable_motor`, `write_parameter`, `motion_control`, …) send one
frame and then drain replies without blocking. `get_device_id` and
`read_parameter` wait for the reply up to `Controller::response_timeout()`
(default 50 ms, see `set_response_timeout`). All methods return
`Result<_, MotorError>`; a bus-off is reported as
`MotorError::Transport(TransportError::BusOff)`.

The demo (`examples/demo.rs`) runs a leader/follower loop with two motors:

```sh
cargo run --example demo -- can0                                # SocketCAN
cargo run --example demo --features canusb -- /dev/ttyUSB0      # USB dongle
```

Set `RUST_LOG=debug` (or `trace` to see every frame) for logs.

## Raspberry Pi 5 + Waveshare RS485 CAN HAT (MCP2515)

Enable SPI and the MCP2515 overlay in `/boot/firmware/config.txt`:

```
dtparam=spi=on
dtoverlay=mcp2515-can0,oscillator=12000000,interrupt=25,spimaxfrequency=2000000
```

The current Waveshare RS485 CAN HAT has a **12 MHz** crystal; older revisions
use **8 MHz** (`oscillator=8000000`). Check the crystal marking on the board.
Reboot, then bring the interface up at 1 Mbit/s with automatic bus-off recovery:

```sh
sudo ip link set can0 up type can bitrate 1000000 restart-ms 100
# optional: a longer TX queue avoids TxQueueFull bursts with several motors
sudo ip link set can0 txqueuelen 1000
ip -details -statistics link show can0
```

Debug with `can-utils`: `candump -x can0` (CyberGear uses extended ids, e.g.
`0300017F` = enable motor 127 from host 1).

Make sure the bus is terminated (120 Ω at both ends; the HAT has a jumper).

## Protocol notes

The 29-bit identifier is `type << 24 | data << 8 | target`. `CanFrame::ext_id`
stores it little-endian (`CanFrame::id()` / `CanFrame::from_id()` convert):

| byte       | bits  | content |
|------------|-------|---------|
| `ext_id[0]`| 0-7   | target CAN id |
| `ext_id[1]`| 8-15  | data area (usually host id / motor id) |
| `ext_id[2]`| 16-23 | data area (fault flags, new CAN id, torque high byte) |
| `ext_id[3]`| 24-28 | communication type |

Scaling (16-bit, big-endian in the data field): angle ±4π rad, velocity
±30 rad/s, torque ±12 Nm, kp 0..500, kd 0..5; temperature = raw / 10 °C.

## Tests

```sh
cargo test                       # protocol, controller (MockTransport)
cargo test --features canusb     # + USB dongle framing
cargo check --target aarch64-unknown-linux-gnu --features socketcan
```

## USB-CAN dongle

The Waveshare USB-CAN-A dongle (2 Mbaud serial, `/dev/ttyUSB0`) is still
supported behind the `canusb` feature, but proved unreliable; SocketCAN is the
recommended transport.
