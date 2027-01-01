//! A robot that exists only in memory.

use std::collections::VecDeque;
use std::io;
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use super::{Battery, Camera, Hardware, Imu, LedCommand, Leds, Pulse, Servos, Sonar, Switch};
use crate::motion::ImuSample;

/// Something the server did to the robot.
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    Servos(Vec<Pulse>),
    ServoPower(bool),
    Buzzer(bool),
    Leds(LedCommand),
    Camera(bool),
}

/// Sensor values to return, one per reading. When a list is empty, a normal
/// value is used: 8 V, 50 cm, level and still.
#[derive(Debug, Clone, Default)]
pub struct Readings {
    pub battery: VecDeque<[u8; 2]>,
    pub metres: VecDeque<f64>,
    pub imu: VecDeque<ImuSample>,
}

type Observer = Arc<dyn Fn(Event) + Send + Sync>;

/// Creates a fake robot that reports everything done to it.
pub fn hardware(readings: Readings, observer: impl Fn(Event) + Send + Sync + 'static) -> Hardware {
    let observer: Observer = Arc::new(observer);
    let part = || Part(observer.clone());
    Hardware {
        servos: Box::new(part()),
        imu: Box::new(Values(readings.imu, ImuSample { accel: [0.0, 0.0, 9.8], gyro: [0.0; 3] })),
        servo_power: Box::new(FakeSwitch(part(), Event::ServoPower)),
        buzzer: Box::new(FakeSwitch(part(), Event::Buzzer)),
        battery: Box::new(Values(readings.battery, [136, 136])),
        sonar: Box::new(Values(readings.metres, 0.5)),
        leds: Box::new(part()),
        camera: Box::new(FakeCamera { part: part(), next: 0 }),
    }
}

struct Part(Observer);

impl Servos for Part {
    fn write(&mut self, pulses: &[Pulse]) -> io::Result<()> {
        (self.0)(Event::Servos(pulses.to_vec()));
        Ok(())
    }
}

impl Leds for Part {
    fn command(&mut self, command: LedCommand) -> io::Result<()> {
        (self.0)(Event::Leds(command));
        Ok(())
    }
}

struct FakeSwitch(Part, fn(bool) -> Event);

impl Switch for FakeSwitch {
    fn set(&mut self, on: bool) -> io::Result<()> {
        (self.0.0)(self.1(on));
        Ok(())
    }
}

/// Planned values, then always the same one.
struct Values<T>(VecDeque<T>, T);

impl<T: Copy> Values<T> {
    fn next(&mut self) -> T {
        self.0.pop_front().unwrap_or(self.1)
    }
}

impl Imu for Values<ImuSample> {
    fn read(&mut self) -> io::Result<ImuSample> {
        Ok(self.next())
    }
}

impl Battery for Values<[u8; 2]> {
    fn read(&mut self) -> io::Result<[u8; 2]> {
        Ok(self.next())
    }
}

impl Sonar for Values<f64> {
    fn read(&mut self) -> io::Result<f64> {
        Ok(self.next())
    }
}

/// A moving test picture of 400x300, made with FFmpeg's `testsrc`.
pub const VIDEO: [&[u8]; 10] = [
    include_bytes!("../../assets/test-video/1.jpg"),
    include_bytes!("../../assets/test-video/2.jpg"),
    include_bytes!("../../assets/test-video/3.jpg"),
    include_bytes!("../../assets/test-video/4.jpg"),
    include_bytes!("../../assets/test-video/5.jpg"),
    include_bytes!("../../assets/test-video/6.jpg"),
    include_bytes!("../../assets/test-video/7.jpg"),
    include_bytes!("../../assets/test-video/8.jpg"),
    include_bytes!("../../assets/test-video/9.jpg"),
    include_bytes!("../../assets/test-video/10.jpg"),
];

struct FakeCamera {
    part: Part,
    next: usize,
}

impl Camera for FakeCamera {
    fn start(&mut self) -> io::Result<()> {
        (self.part.0)(Event::Camera(true));
        Ok(())
    }

    fn frame(&mut self) -> io::Result<Vec<u8>> {
        thread::sleep(Duration::from_millis(100));
        let frame = VIDEO[self.next].to_vec();
        self.next = (self.next + 1) % VIDEO.len();
        Ok(frame)
    }

    fn stop(&mut self) {
        (self.part.0)(Event::Camera(false));
    }
}
