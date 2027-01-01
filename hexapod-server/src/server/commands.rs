use std::io::{self, Read, Write};
use std::net::TcpStream;
use std::sync::mpsc::Sender;

use super::port::Port;
use super::{buzzer, motion};
use crate::hardware::{Battery, LedCommand, Leds, Pulse, Sonar, Switch};
use crate::motion::servo;
use crate::protocol::{Command, LineBuffer, Reply, battery_volts, parse};
use crate::rounding::round_to;

/// The battery warning sounds below these voltages (servos, Raspberry Pi).
const LOW_BATTERY: [f64; 2] = [5.5, 6.0];

/// Parts that only the command thread uses.
pub struct Peripherals {
    pub servo_power: Box<dyn Switch>,
    pub battery: Box<dyn Battery>,
    pub sonar: Box<dyn Sonar>,
    pub leds: Box<dyn Leds>,
}

pub struct Session {
    pub motion: Sender<motion::Message>,
    pub buzzer: Sender<buzzer::Message>,
    pub peripherals: Peripherals,
}

/// Serves command clients until the port is closed.
pub fn serve(port: &Port, mut session: Session) {
    port.serve_each(|stream| {
        eprintln!("command client connected");
        match session.run(stream) {
            Ok(()) => eprintln!("command client disconnected"),
            Err(error) => eprintln!("command client lost: {error}"),
        }
        // Nobody is left who could stop the robot or the noise.
        let _ = session.motion.send(motion::Message::Abandon);
        let _ = session.buzzer.send(buzzer::Message::Set(false));
    });
}

impl Session {
    fn run(&mut self, mut stream: &TcpStream) -> io::Result<()> {
        let mut lines = LineBuffer::new();
        let mut data = [0; 1024];
        loop {
            let count = match stream.read(&mut data) {
                Ok(0) => return Ok(()),
                Ok(count) => count,
                Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
                Err(error) => return Err(error),
            };
            for line in lines.push(&data[..count]) {
                let line = match line {
                    Ok(line) => line,
                    Err(error) => {
                        eprintln!("command ignored: {error}");
                        continue;
                    }
                };
                match parse(&line) {
                    Ok(command) => {
                        if let Some(reply) = self.execute(command) {
                            stream.write_all(reply.to_string().as_bytes())?;
                        }
                    }
                    Err(error) => eprintln!("command ignored: {error} in {line:?}"),
                }
            }
        }
    }

    /// A hardware error is logged and leaves out the reply.
    fn execute(&mut self, command: Command) -> Option<Reply> {
        let Peripherals { servo_power, battery, sonar, leds } = &mut self.peripherals;
        let result = match command {
            Command::Motion(command) => {
                let _ = self.motion.send(motion::Message::Command(command));
                Ok(())
            }
            Command::Head { channel, angle } => {
                self.move_servos(&[(channel, angle)]);
                Ok(())
            }
            Command::Camera { x, y } => {
                self.move_servos(&[(0, x), (1, y)]);
                Ok(())
            }
            Command::Buzzer(on) => {
                let _ = self.buzzer.send(buzzer::Message::Set(on));
                Ok(())
            }
            Command::ServoPower(on) => {
                // First the power, which must not wait for anything.
                let result = servo_power.set(on);
                if !on {
                    // The robot must not walk on when the power returns.
                    let _ = self.motion.send(motion::Message::Abandon);
                }
                result
            }
            Command::LedColor(color) => leds.command(LedCommand::Color(color)),
            Command::LedMode(mode) => leds.command(LedCommand::Mode(mode)),
            Command::Power => match battery.read() {
                Ok(readings) => {
                    let volts = readings.map(|reading| round_to(battery_volts(reading), 2));
                    if volts[0] < LOW_BATTERY[0] || volts[1] < LOW_BATTERY[1] {
                        let _ = self.buzzer.send(buzzer::Message::LowBattery);
                    }
                    return Some(Reply::Power { volts });
                }
                Err(error) => Err(error),
            },
            Command::Sonic => match sonar.read() {
                Ok(metres) => return Some(Reply::Sonic { cm: metres * 100.0 }),
                Err(error) => Err(error),
            },
        };
        if let Err(error) = result {
            eprintln!("{command:?} failed: {error}");
        }
        None
    }

    fn move_servos(&self, angles: &[(u8, i32)]) {
        let pulses: Vec<Pulse> = angles
            .iter()
            .filter(|(channel, _)| *channel < 32)
            .map(|(channel, angle)| (*channel, servo::pulse(*angle)))
            .collect();
        if !pulses.is_empty() {
            let _ = self.motion.send(motion::Message::Servos(pulses));
        }
    }
}
