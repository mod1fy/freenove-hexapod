use std::collections::VecDeque;
use std::time::Duration;

use super::{Engine, ImuSample, Output};
use crate::protocol::MotionCommand;

/// An [`Engine`] with a command queue. Commands may arrive at any time.
///
/// Commands run in order, and a walk is ended with all feet on the ground:
///
/// - A stop or `CMD_RELAX` ends any walk at once.
/// - Any other command except a move ends a repeating walk at once, but lets a
///   turn on the spot finish.
/// - A new move takes over when the current gait cycle ends. The client sends
///   many while the joystick is dragged, and restarting for each one would
///   keep the robot from walking.
#[derive(Debug)]
pub struct Controller {
    engine: Engine,
    queue: VecDeque<MotionCommand>,
}

impl Controller {
    pub fn new(engine: Engine) -> Self {
        Self { engine, queue: VecDeque::new() }
    }

    /// Adds a command. Of consecutive positions, attitudes or moves, only the
    /// newest is kept. A stop also removes all waiting moves.
    pub fn push(&mut self, command: MotionCommand) {
        use MotionCommand::{Attitude, Move, Position};
        if is_stop(&command) {
            self.queue.retain(|waiting| !matches!(waiting, Move(_)));
        } else if let Some(last) = self.queue.back_mut() {
            let replaces = match (&*last, &command) {
                (Position { .. }, Position { .. }) | (Attitude { .. }, Attitude { .. }) => true,
                // A stop that has not run yet must not get lost.
                (Move(_), Move(_)) => !is_stop(last),
                _ => false,
            };
            if replaces {
                *last = command;
                return;
            }
        }
        self.queue.push_back(command);
    }

    /// Ends any walk or balancing, because nobody is in control any more or the
    /// servos have no power. Does not move a robot that is standing still. Of the waiting commands, only
    /// calibration is still carried out.
    pub fn abandon(&mut self, now: Duration) {
        use MotionCommand::{CalibrateLeg, CalibrationPose, SaveCalibration};
        self.queue.retain(|command| matches!(command, CalibrationPose | CalibrateLeg { .. } | SaveCalibration));
        self.engine.land(now);
    }

    /// Whether nothing will happen before [`Self::wake_at`] without a command.
    pub fn is_idle(&self) -> bool {
        self.queue.is_empty() && self.engine.is_idle()
    }

    /// When an idle controller needs its next step, if ever.
    pub fn wake_at(&self) -> Option<Duration> {
        self.engine.relax_at()
    }

    /// See [`Engine::wants_imu`]. Call [`Self::start_commands`] first.
    pub fn wants_imu(&self) -> bool {
        self.engine.wants_imu()
    }

    /// Starts waiting commands whose turn it is. Call before each `step()`.
    pub fn start_commands(&mut self, now: Duration) {
        if self.queue.iter().any(|command| is_stop(command) || *command == MotionCommand::ToggleRelax) {
            self.engine.land(now);
        }
        if self.engine.is_walking_on() && self.queue.front().is_some_and(|next| !matches!(next, MotionCommand::Move(_)))
        {
            self.engine.land(now);
        }
        while !self.engine.is_busy() {
            let next = self.queue.front();
            // Between two cycles of a walk, or after a turn on the spot, feet
            // may be in the air.
            let continues = match next {
                Some(MotionCommand::Move(next)) => self.engine.can_continue_with(next),
                Some(_) => false,
                None => self.engine.is_walking_on(),
            };
            if !continues && self.engine.is_mid_walk() {
                self.engine.land(now);
                if self.engine.is_busy() {
                    return;
                }
            }
            let Some(command) = self.queue.pop_front() else { return };
            self.engine.handle(command, now);
        }
    }

    /// Advances by one tick, see [`Engine::step`].
    pub fn step(&mut self, now: Duration, sample: Option<ImuSample>) -> Output {
        self.engine.step(now, sample)
    }
}

fn is_stop(command: &MotionCommand) -> bool {
    matches!(command, MotionCommand::Move(command) if command.is_stop())
}
