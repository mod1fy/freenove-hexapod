//! Parts that are connected to single pins.

use std::io;
use std::thread;
use std::time::{Duration, Instant};

use gpiocdev::Request;
use gpiocdev::line::{EdgeDetection, EdgeKind, Value};
use gpiocdev::request::Builder;

use super::{Sonar, Switch};

/// The pins of the header on a Raspberry Pi 4.
const CHIP: &str = "/dev/gpiochip0";

const SERVO_POWER: u32 = 4;
const BUZZER: u32 = 17;
const TRIGGER: u32 = 27;
const ECHO: u32 = 22;

/// A pin that switches something on and off. Only one program can use a pin.
pub struct OutputPin {
    request: Request,
    pin: u32,
}

impl OutputPin {
    /// Cuts the servo power until it is switched on.
    pub fn servo_power() -> io::Result<Self> {
        Self::open(SERVO_POWER, "servo power", |line| line.as_active_low())
    }

    pub fn buzzer() -> io::Result<Self> {
        Self::open(BUZZER, "buzzer", |line| line)
    }

    fn open(pin: u32, name: &str, configure: impl Fn(&mut Builder) -> &mut Builder) -> io::Result<Self> {
        let request = request(pin, name, |line| configure(line).as_output(Value::Inactive))?;
        Ok(Self { request, pin })
    }
}

impl Switch for OutputPin {
    fn set(&mut self, on: bool) -> io::Result<()> {
        let value = if on { Value::Active } else { Value::Inactive };
        self.request.set_value(self.pin, value).map_err(io::Error::other)
    }
}

fn request(pin: u32, name: &str, configure: impl Fn(&mut Builder) -> &mut Builder) -> io::Result<Request> {
    super::check_board()?;
    let mut builder = Request::builder();
    configure(builder.on_chip(CHIP).with_consumer("hexapod-server").with_line(pin));
    builder.request().map_err(|error| io::Error::other(format!("GPIO {pin} ({name}): {error}")))
}

/// In m/s, the value that gpiozero uses.
const SPEED_OF_SOUND: f64 = 343.26;
const MAX_METRES: f64 = 3.0;
/// Enough for an echo from [`MAX_METRES`], which takes 17.5 ms, and for the
/// sensor to react.
const TIMEOUT: Duration = Duration::from_millis(25);

/// The HC-SR04 distance sensor. Its echo pin is on for as long as the sound
/// travels.
pub struct Ultrasonic {
    trigger: OutputPin,
    echo: Request,
}

impl Ultrasonic {
    pub fn open() -> io::Result<Self> {
        let trigger = OutputPin::open(TRIGGER, "sonar trigger", |line| line)?;
        let echo = request(ECHO, "sonar echo", |line| line.with_edge_detection(EdgeDetection::BothEdges))?;
        Ok(Self { trigger, echo })
    }

    fn measure(&mut self) -> gpiocdev::Result<Option<Duration>> {
        // The end of an echo that came too late last time.
        while self.echo.has_edge_event()? {
            self.echo.read_edge_event()?;
        }
        if self.echo.value(ECHO)? == Value::Active {
            return Ok(None); // still waiting for the last one
        }
        self.trigger.request.set_value(TRIGGER, Value::Active)?;
        thread::sleep(Duration::from_micros(10));
        self.trigger.request.set_value(TRIGGER, Value::Inactive)?;

        // The kernel measures the time, so delays here do not matter.
        let end = Instant::now() + TIMEOUT;
        let mut started = None;
        while self.echo.wait_edge_event(end.saturating_duration_since(Instant::now()))? {
            let edge = self.echo.read_edge_event()?;
            match (edge.kind, started) {
                (EdgeKind::Rising, _) => started = Some(edge.timestamp_ns),
                (EdgeKind::Falling, Some(started)) => {
                    return Ok(Some(Duration::from_nanos(edge.timestamp_ns.saturating_sub(started))));
                }
                (EdgeKind::Falling, None) => {}
            }
        }
        Ok(None)
    }
}

impl Sonar for Ultrasonic {
    fn read(&mut self) -> io::Result<f64> {
        let echo = self.measure().map_err(|error| io::Error::other(format!("sonar: {error}")))?;
        Ok(echo.map_or(MAX_METRES, metres))
    }
}

fn metres(echo: Duration) -> f64 {
    // There and back.
    (echo.as_secs_f64() * SPEED_OF_SOUND / 2.0).min(MAX_METRES)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distances() {
        assert_eq!(metres(Duration::ZERO), 0.0);
        assert!((metres(Duration::from_micros(2913)) - 0.5).abs() < 0.0001);
        assert_eq!(metres(Duration::from_millis(18)), 3.0);
    }
}
