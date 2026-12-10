//! Leader/follower demo for two CyberGear motors.
//!
//! Linux + SocketCAN (default):   cargo run --example demo -- can0
//! USB-CAN dongle:                cargo run --example demo --features canusb -- /dev/ttyUSB0

use anyhow::Result;
use std::time::Duration;

use cybergear_rs::controller::Controller;
use cybergear_rs::proto as cybergear_proto;
use cybergear_rs::transport::CanTransport;

type Motors = Controller<Box<dyn CanTransport>>;

const MOT_FRNT: u8 = 127;
const MOT_BACK: u8 = 64;

#[allow(unreachable_code, unused_variables)]
fn open_transport(path: &str) -> Result<Box<dyn CanTransport>> {
    #[cfg(feature = "canusb")]
    if path.starts_with("/dev/") {
        let t = cybergear_rs::transport::canusb::CanUsbTransport::open(path)?;
        return Ok(Box::new(t));
    }
    #[cfg(all(feature = "socketcan", target_os = "linux"))]
    {
        let t = cybergear_rs::transport::socketcan::SocketCanTransport::open(path)?;
        return Ok(Box::new(t));
    }
    anyhow::bail!(
        "no CAN transport available for {path:?} (enable feature `socketcan` on Linux or `canusb`)"
    )
}

fn main() -> Result<()> {
    env_logger::init();
    let path = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "can0".to_string());
    let can = open_transport(&path)?;
    println!("CAN transport {path} open");

    let mut motors = Controller::new(can, 1, [MOT_FRNT, MOT_BACK]);

    println!("Get device IDs");
    let device_id_front = motors.get_device_id(MOT_FRNT)?;
    let device_id_back = motors.get_device_id(MOT_BACK)?;
    println!(
        "Motor device ID: {:X?}, {:X?}",
        device_id_back, device_id_front
    );

    println!("Disable motors");
    motors.disable_motor(MOT_BACK)?;
    println!("Disable motors");
    motors.disable_motor(MOT_FRNT)?;

    println!("Calibrate zero");
    std::thread::sleep(Duration::from_secs(1));
    motors.set_zero_position(MOT_BACK)?;
    motors.set_zero_position(MOT_FRNT)?;
    std::thread::sleep(Duration::from_secs(1));

    println!("Enable motors");
    motors.enable_motor(MOT_BACK)?;
    motors.enable_motor(MOT_FRNT)?;

    println!("Go to origin");
    motors.set_run_mode(MOT_BACK, cybergear_proto::RunMode::Position)?;
    motors.set_run_mode(MOT_FRNT, cybergear_proto::RunMode::Position)?;
    motors.write_parameter(MOT_BACK, cybergear_proto::Parameter::LocRef(0f32))?;
    motors.write_parameter(MOT_FRNT, cybergear_proto::Parameter::LocRef(0f32))?;
    std::thread::sleep(Duration::from_secs(1));

    leader_follower_position(&mut motors)?;

    println!("Disable motors");
    motors.disable_motor(MOT_BACK)?;
    motors.disable_motor(MOT_FRNT)?;

    Ok(())
}

#[allow(dead_code)]
fn position(motors: &mut Motors) -> Result<()> {
    motors.write_parameter(MOT_BACK, cybergear_proto::Parameter::LimitSpd(30f32))?;
    motors.write_parameter(MOT_FRNT, cybergear_proto::Parameter::LimitSpd(30f32))?;
    loop {
        motors.write_parameter(MOT_BACK, cybergear_proto::Parameter::LocRef(0f32))?;
        motors.write_parameter(MOT_FRNT, cybergear_proto::Parameter::LocRef(0f32))?;
        std::thread::sleep(Duration::from_secs(1));
        motors.write_parameter(
            MOT_BACK,
            cybergear_proto::Parameter::LocRef(720f32.to_radians()),
        )?;
        motors.write_parameter(
            MOT_FRNT,
            cybergear_proto::Parameter::LocRef(720f32.to_radians()),
        )?;
        std::thread::sleep(Duration::from_secs(1));
        motors.write_parameter(
            MOT_BACK,
            cybergear_proto::Parameter::LocRef(-720f32.to_radians()),
        )?;
        motors.write_parameter(
            MOT_FRNT,
            cybergear_proto::Parameter::LocRef(-720f32.to_radians()),
        )?;
        std::thread::sleep(Duration::from_secs(1));
    }
}

#[allow(dead_code)]
fn speed(motors: &mut Motors) -> Result<()> {
    println!("Set speed mode");
    motors.write_parameter(MOT_BACK, cybergear_proto::Parameter::SpdRef(0f32))?;
    motors.write_parameter(MOT_FRNT, cybergear_proto::Parameter::SpdRef(0f32))?;
    motors.set_run_mode(MOT_BACK, cybergear_proto::RunMode::Speed)?;
    motors.set_run_mode(MOT_FRNT, cybergear_proto::RunMode::Speed)?;
    std::thread::sleep(Duration::from_secs(1));

    loop {
        motors.write_parameter(MOT_BACK, cybergear_proto::Parameter::SpdRef(30f32))?;
        motors.write_parameter(MOT_FRNT, cybergear_proto::Parameter::SpdRef(30f32))?;
        std::thread::sleep(Duration::from_secs(5));
        motors.write_parameter(MOT_BACK, cybergear_proto::Parameter::SpdRef(-30f32))?;
        motors.write_parameter(MOT_FRNT, cybergear_proto::Parameter::SpdRef(-30f32))?;
        std::thread::sleep(Duration::from_secs(5));
        motors.write_parameter(MOT_BACK, cybergear_proto::Parameter::SpdRef(0f32))?;
        motors.write_parameter(MOT_FRNT, cybergear_proto::Parameter::SpdRef(0f32))?;
        std::thread::sleep(Duration::from_secs(5));
    }
}

#[allow(dead_code)]
fn rotation(motors: &mut Motors) -> Result<()> {
    for i in 1..360 {
        motors.write_parameter(
            MOT_FRNT,
            cybergear_proto::Parameter::LocRef((i as f32).to_radians()),
        )?;
    }
    Ok(())
}

fn leader_follower_position(motors: &mut Motors) -> Result<()> {
    println!("Set current mode");
    motors.set_run_mode(MOT_BACK, cybergear_proto::RunMode::Current)?;
    motors.set_run_mode(MOT_FRNT, cybergear_proto::RunMode::Position)?;
    motors.write_parameter(MOT_FRNT, cybergear_proto::Parameter::LimitSpd(30f32))?;
    motors.write_parameter(MOT_FRNT, cybergear_proto::Parameter::LimitCur(3f32))?;
    std::thread::sleep(Duration::from_secs(1));

    println!("Operationnal");
    loop {
        motors.write_parameter(MOT_BACK, cybergear_proto::Parameter::LocRef(0f32))?;
        let mot_fb_back = motors.get_motor_feedback(MOT_BACK)?;
        if motors.last_feedback_age(MOT_BACK) > Some(Duration::from_millis(100)) {
            anyhow::bail!("stale feedback from leader motor");
        }

        motors.write_parameter(
            MOT_FRNT,
            cybergear_proto::Parameter::LocRef(mot_fb_back.current_angle),
        )?;
    }
}

#[allow(dead_code)]
fn leader_follower_current(motors: &mut Motors) -> Result<()> {
    println!("Set current mode");
    motors.set_run_mode(MOT_BACK, cybergear_proto::RunMode::Current)?;
    motors.set_run_mode(MOT_FRNT, cybergear_proto::RunMode::Current)?;
    std::thread::sleep(Duration::from_secs(1));

    println!("Operationnal");
    let mut currents = [0f32, 0f32];
    loop {
        motors.write_parameter(MOT_BACK, cybergear_proto::Parameter::IqRef(0f32))?;
        motors.write_parameter(MOT_FRNT, cybergear_proto::Parameter::IqRef(currents[1]))?;

        let mot_fb_front = motors.get_motor_feedback(MOT_FRNT)?;
        let mot_fb_back = motors.get_motor_feedback(MOT_BACK)?;
        currents[0] = (mot_fb_front.current_angle - mot_fb_back.current_angle) * 1f32;
        currents[1] = (mot_fb_back.current_angle - mot_fb_front.current_angle) * 1f32;

        currents[0] = currents[0].clamp(-3f32, 3f32);
        currents[1] = currents[1].clamp(-3f32, 3f32);
        //println!("{:?}", currents[0]);
        //motors.read_parameter(MOT_FRNT, cybergear_proto::Parameter::Rotation(0))?;
    }
}
