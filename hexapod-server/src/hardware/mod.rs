//! What the server needs from the robot, the drivers for it, and a fake robot
//! for use on a PC.

pub mod ads7830;
pub mod fake;
pub mod gpio;
pub mod i2c;
pub mod pca9685;
pub mod robot;

use std::{fs, io};

use crate::motion::ImuSample;

/// All parts of the robot. Each part is used by one thread only.
pub struct Hardware {
    pub servos: Box<dyn Servos>,
    pub imu: Box<dyn Imu>,
    /// On: the servos have power. Python's GPIO 4 is the opposite, 1 is off.
    pub servo_power: Box<dyn Switch>,
    pub buzzer: Box<dyn Switch>,
    pub battery: Box<dyn Battery>,
    pub sonar: Box<dyn Sonar>,
    pub leds: Box<dyn Leds>,
    pub camera: Box<dyn Camera>,
}

/// A servo channel (0-31) and its PCA9685 "off" count, see
/// [`motion::servo`](crate::motion::servo).
pub type Pulse = (u8, u16);

pub trait Servos: Send {
    /// Sets these channels. A whole frame comes in one call, so that it can be
    /// written in blocks.
    fn write(&mut self, pulses: &[Pulse]) -> io::Result<()>;
}

pub trait Imu: Send {
    fn read(&mut self) -> io::Result<ImuSample>;
}

pub trait Switch: Send {
    fn set(&mut self, on: bool) -> io::Result<()>;
}

pub trait Battery: Send {
    /// Readings of ADS7830 channels 0 and 4. Must not block for long, because
    /// commands wait for it.
    fn read(&mut self) -> io::Result<[u8; 2]>;
}

pub trait Sonar: Send {
    /// Distance in metres, 3.0 if there is no echo. Must not block for long,
    /// because commands wait for it.
    fn read(&mut self) -> io::Result<f64>;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LedCommand {
    /// `CMD_LED`: sets the colour and restarts the current mode.
    Color([i32; 3]),
    /// `CMD_LED_MOD`
    Mode(u8),
}

pub trait Leds: Send {
    /// Starts an effect and returns without waiting for it.
    fn command(&mut self, command: LedCommand) -> io::Result<()>;
}

/// Started when a video client connects and stopped when it leaves. After an
/// error it is stopped and started again.
pub trait Camera: Send {
    fn start(&mut self) -> io::Result<()>;
    /// Waits for the next JPEG image. Gives up with an error after about a
    /// second, because shutting down waits for it.
    fn frame(&mut self) -> io::Result<Vec<u8>>;
    fn stop(&mut self);
}

/// On another computer, the same device files belong to other hardware, which
/// the drivers could damage.
fn check_board() -> io::Result<()> {
    let model = fs::read_to_string("/proc/device-tree/model").unwrap_or_default();
    if model.starts_with("Raspberry Pi") {
        Ok(())
    } else {
        Err(io::Error::new(io::ErrorKind::Unsupported, "this is not a Raspberry Pi"))
    }
}
