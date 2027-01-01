use std::sync::mpsc::{Receiver, RecvTimeoutError, TryRecvError};
use std::time::{Duration, Instant};

use super::errors::ErrorLog;
use super::points::PointsFile;
use crate::hardware::{Imu, Pulse, Servos};
use crate::motion::{CALIBRATION_SAMPLES, Calibration, Controller, Engine, Frame, ImuOffsets, Output, servo};
use crate::protocol::MotionCommand;

#[derive(Debug)]
pub enum Message {
    Command(MotionCommand),
    /// Head servos. Written at once, also during a movement.
    Servos(Vec<Pulse>),
    /// The client left or cut the servo power: end any movement and drop waiting
    /// commands, see [`Controller::abandon`].
    Abandon,
    Shutdown,
}

/// Owns the servos and the IMU. Runs until [`Message::Shutdown`].
pub fn run(
    calibration: Calibration,
    points: &PointsFile,
    servos: Box<dyn Servos>,
    mut imu: Box<dyn Imu>,
    tick: Duration,
    messages: &Receiver<Message>,
) {
    let mut imu_errors = ErrorLog::new("IMU");
    let samples: Option<Vec<_>> = (0..CALIBRATION_SAMPLES).map(|_| imu_errors.check(imu.read())).collect();
    let offsets = ImuOffsets::measure(&samples.unwrap_or_default());

    let mut controller = Controller::new(Engine::new(calibration, offsets));
    let mut servos =
        ServoWriter { servos, errors: ErrorLog::new("servos"), range_errors: ErrorLog::new("movement skipped") };
    let clock = Instant::now();
    let mut last_step = None;
    let mut shutting_down = false;
    loop {
        // Take messages until the next step is due.
        loop {
            let due = match last_step {
                None => Some(Duration::ZERO),
                Some(_) if controller.is_idle() => controller.wake_at(),
                Some(last) => Some(last + tick),
            };
            if shutting_down && controller.is_idle() {
                servos.relax();
                return;
            }
            let message = match due {
                None => messages.recv().map_err(|_| RecvTimeoutError::Disconnected),
                Some(due) => match due.saturating_sub(clock.elapsed()) {
                    // Even if steps take longer than a tick, commands get through.
                    Duration::ZERO => messages.try_recv().map_err(|error| match error {
                        TryRecvError::Empty => RecvTimeoutError::Timeout,
                        TryRecvError::Disconnected => RecvTimeoutError::Disconnected,
                    }),
                    wait => messages.recv_timeout(wait),
                },
            };
            match message {
                Ok(Message::Command(command)) if !shutting_down => controller.push(command),
                Ok(Message::Command(_)) => {}
                Ok(Message::Servos(pulses)) => servos.write(&pulses),
                Ok(Message::Abandon) => controller.abandon(clock.elapsed()),
                Ok(Message::Shutdown) | Err(RecvTimeoutError::Disconnected) => {
                    if shutting_down {
                        break;
                    }
                    shutting_down = true;
                    controller.abandon(clock.elapsed());
                }
                Err(RecvTimeoutError::Timeout) => break,
            }
        }

        let now = clock.elapsed();
        controller.start_commands(now);
        // Measuring takes many samples, so it does not wait for the tick.
        let sample = if controller.wants_imu() { imu_errors.check(imu.read()) } else { None };
        let output = controller.step(now, sample);
        let measuring = sample.is_some() && output == Output::Idle;
        // A late step does not make the following ones faster.
        last_step = Some(if measuring { now.saturating_sub(tick) } else { now });
        match output {
            Output::Idle => {}
            Output::Frame(frame) => servos.write_frame(&frame),
            Output::Relax => servos.relax(),
            Output::SavePoints(text) => match points.save(&text) {
                Ok(()) => eprintln!("calibration saved"),
                Err(error) => eprintln!("cannot save the calibration: {error}"),
            },
        }
    }
}

struct ServoWriter {
    servos: Box<dyn Servos>,
    errors: ErrorLog,
    range_errors: ErrorLog,
}

impl ServoWriter {
    fn write(&mut self, pulses: &[Pulse]) {
        self.errors.check(self.servos.write(pulses));
    }

    fn write_frame(&mut self, frame: &Frame) {
        if let Some(angles) = self.range_errors.check(frame.angles.ok_or("a foot is out of range")) {
            let channels = servo::LEG_CHANNELS.as_flattened().iter();
            let pulses: Vec<Pulse> = channels
                .zip(angles.as_flattened())
                .map(|(&channel, &angle)| (channel as u8, servo::pulse(angle)))
                .collect();
            self.write(&pulses);
        }
    }

    fn relax(&mut self) {
        let pulses: Vec<Pulse> = servo::RELAX_CHANNELS.map(|channel| (channel as u8, servo::OFF)).collect();
        self.write(&pulses);
    }
}
