//! The servo power and the batteries.

use std::io;
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use super::errors::ErrorLog;
use super::{buzzer, motion};
use crate::hardware::{Battery, Switch};
use crate::protocol::{MotionCommand, battery_volts};

/// Each pack has two lithium cells in series without any protection of their
/// own. Below about 2.5 V a cell is ruined, and the two are never equally full,
/// so this leaves a margin: 3.2 V per cell.
const CUTOFF: f64 = 6.4;

/// How many low readings in a row count. The voltage also drops for a moment
/// when the servos work hard.
const LOW_READINGS: u32 = 5;

/// Enough for the longest landing, which takes 40.
const LANDING_TICKS: u32 = 80;

const REPEAT_WARNING: Duration = Duration::from_secs(30);

/// Used by the command thread and the battery monitor.
pub struct Power {
    battery: Mutex<Box<dyn Battery>>,
    // Separate, so that cutting the power never waits for a measurement.
    servos: Mutex<ServoPower>,
}

struct ServoPower {
    switch: Box<dyn Switch>,
    on: bool,
    /// Set by a low battery, until the client switches the power on again.
    low: bool,
}

impl ServoPower {
    fn set(&mut self, on: bool) -> io::Result<()> {
        self.switch.set(on)?;
        self.on = on;
        Ok(())
    }
}

impl Power {
    /// Switches the servo power on.
    pub fn new(battery: Box<dyn Battery>, switch: Box<dyn Switch>) -> io::Result<Self> {
        let mut servos = ServoPower { switch, on: false, low: false };
        servos.set(true)?;
        Ok(Self { battery: Mutex::new(battery), servos: Mutex::new(servos) })
    }

    pub fn read_battery(&self) -> io::Result<[u8; 2]> {
        self.battery.lock().unwrap().read()
    }

    /// Carries out `CMD_SERVOPOWER`. After a low battery this also allows
    /// movements again. If it is still low, the monitor soon notices.
    pub fn set_servos(&self, on: bool, motion: &Sender<motion::Message>) -> io::Result<()> {
        let mut servos = self.servos.lock().unwrap();
        // First the power, which must not wait for anything.
        let result = servos.set(on);
        if on {
            servos.low = false;
        } else {
            // The robot must not walk on when the power returns.
            let _ = motion.send(motion::Message::Abandon);
        }
        result
    }

    /// Passes a command on. With a low battery, it drops those that would keep
    /// the robot moving when the power returns.
    pub fn send_motion(&self, command: MotionCommand, motion: &Sender<motion::Message>) {
        // Locked until it is sent, so that no move can follow the landing.
        let servos = self.servos.lock().unwrap();
        if !servos.low || !matches!(command, MotionCommand::Move(_) | MotionCommand::Balance(true)) {
            let _ = motion.send(motion::Message::Command(command));
        }
    }
}

/// Lands the robot and cuts the servo power when a battery stays low, with or
/// without a client. It cannot switch off the Raspberry Pi, so it goes on
/// beeping. Runs until the sender of `stop` is gone.
pub fn monitor(
    power: &Arc<Power>,
    motion: &Sender<motion::Message>,
    buzzer: &Sender<buzzer::Message>,
    interval: Duration,
    tick: Duration,
    stop: &Receiver<()>,
) {
    let mut errors = ErrorLog::new("battery");
    let mut cut_errors = ErrorLog::new("cannot cut the servo power");
    let mut low_readings = [0; 2];
    let mut warned = Instant::now();
    while stop.recv_timeout(interval) == Err(RecvTimeoutError::Timeout) {
        let Some(readings) = errors.check(power.read_battery()) else { continue };
        let volts = readings.map(battery_volts);

        let landing = {
            let mut servos = power.servos.lock().unwrap();
            for (count, volts) in low_readings.iter_mut().zip(volts) {
                *count = if volts < CUTOFF { *count + 1 } else { 0 };
            }
            if !servos.on {
                // The board may measure this behind the switch.
                low_readings[0] = 0;
            }
            let starts = !servos.low && low_readings.iter().any(|&count| count >= LOW_READINGS);
            if starts {
                servos.low = true;
                let _ = motion.send(motion::Message::Abandon);
            }
            starts
        };
        if landing {
            eprintln!(
                "battery low: servos {:.1} V, Raspberry Pi {:.1} V. Cutting the servo power. \
                 Switch the robot off and charge the batteries.",
                volts[0], volts[1]
            );
        }
        let low = power.servos.lock().unwrap().low;
        if landing || low && warned.elapsed() >= REPEAT_WARNING {
            let _ = buzzer.send(buzzer::Message::LowBattery);
            warned = Instant::now();
        }
        if landing && stop.recv_timeout(tick * LANDING_TICKS) != Err(RecvTimeoutError::Timeout) {
            return;
        }
        // Also tries again if it failed. The client may have switched the
        // power off or on in the meantime.
        let mut servos = power.servos.lock().unwrap();
        if servos.low && servos.on {
            cut_errors.check(servos.set(false));
            low_readings = [0; 2];
        }
    }
}
