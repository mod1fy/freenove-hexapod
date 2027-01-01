//! The real robot: a Raspberry Pi 4B with PCB version 2.

use std::io;

use super::ads7830::BatterySensor;
use super::gpio::{OutputPin, Ultrasonic};
use super::i2c::PiBus;
use super::pca9685::ServoChips;
use super::{Camera, Hardware, Imu, LedCommand, Leds};
use crate::motion::ImuSample;

/// Opens all parts. Moves nothing, but cuts the servo power.
pub fn hardware() -> io::Result<Hardware> {
    // First the pins: this fails if another server is running, before anything
    // disturbs its servos.
    let servo_power = OutputPin::servo_power()?;
    let buzzer = OutputPin::buzzer()?;
    let sonar = Ultrasonic::open()?;
    Ok(Hardware {
        servos: Box::new(ServoChips::new(PiBus::open()?)?),
        imu: Box::new(Missing),
        servo_power: Box::new(servo_power),
        buzzer: Box::new(buzzer),
        battery: Box::new(BatterySensor(PiBus::open()?)),
        sonar: Box::new(sonar),
        leds: Box::new(Missing),
        camera: Box::new(Missing),
    })
}

/// A part without a driver. They follow in stage 4b.
struct Missing;

impl Missing {
    fn error() -> io::Error {
        io::Error::new(io::ErrorKind::Unsupported, "not supported yet")
    }
}

impl Imu for Missing {
    fn read(&mut self) -> io::Result<ImuSample> {
        Err(Self::error())
    }
}

impl Leds for Missing {
    fn command(&mut self, _: LedCommand) -> io::Result<()> {
        Err(Self::error())
    }
}

impl Camera for Missing {
    fn start(&mut self) -> io::Result<()> {
        Err(Self::error())
    }

    fn frame(&mut self) -> io::Result<Vec<u8>> {
        Err(Self::error())
    }

    fn stop(&mut self) {}
}
