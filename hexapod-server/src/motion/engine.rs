use std::collections::VecDeque;
use std::time::Duration;

use super::calibration::NEUTRAL_FEET;
use super::gait::GaitCycle;
use super::imu::ImuFilter;
use super::landing::Landing;
use super::pid::Pid;
use super::{CALIBRATION_SAMPLES, Calibration, Feet, ImuOffsets, ImuSample, LegAngles, posture};
use crate::protocol::{Gait, MotionCommand, Move};

/// Servos relax after this long without a command.
const AUTO_RELAX: Duration = Duration::from_secs(10);

/// Pauses before and after measuring the IMU offsets for balance mode.
const SETTLE_BEFORE: Duration = Duration::from_secs(2);
const SETTLE_AFTER: Duration = Duration::from_secs(1);

/// What to do for one tick.
#[derive(Debug, Clone, PartialEq)]
#[allow(clippy::large_enum_variant)] // only a few exist at a time
pub enum Output {
    /// Leave the servos as they are.
    Idle,
    Frame(Frame),
    /// Switch the leg servos off.
    Relax,
    /// Write this to `point.txt`.
    SavePoints(String),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    /// Each foot in its own leg's coordinates.
    pub feet: Feet,
    /// `None` if a foot is out of range: skip this frame.
    pub angles: Option<LegAngles>,
    /// Only in balance mode.
    pub balance: Option<BalanceTrace>,
}

/// The values behind a balance frame, for tests and tuning.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BalanceTrace {
    /// Measured tilt in degrees.
    pub about_x: f64,
    pub about_y: f64,
    pub about_z: f64,
    /// Body tilt applied against it.
    pub correct_x: f64,
    pub correct_y: f64,
}

/// Turns motion commands into frames, one per `step()`.
///
/// It has no clock. `now` may count from any moment, but must not go back.
#[derive(Debug)]
pub struct Engine {
    calibration: Calibration,
    imu: ImuFilter,
    pid_x: Pid,
    pid_y: Pid,
    /// The only part of a position that later commands keep.
    body_height: f64,
    feet: Feet,
    /// Calculated but not returned yet.
    pending: VecDeque<Output>,
    activity: Activity,
    mode: Mode,
    relaxed_by_command: bool,
    /// The gait that left the feet where they are. `None` once they are back
    /// on the ground in some pose.
    walked: Option<Gait>,
    /// Starts the auto-relax time. `None` disables it.
    last_command: Option<Duration>,
}

#[derive(Debug)]
#[allow(clippy::large_enum_variant)] // there is only one
enum Activity {
    None,
    /// `cycle` is `None` between two cycles.
    Walk {
        command: Move,
        cycle: Option<GaitCycle>,
    },
    Land(Landing),
    Balance(Balance),
}

#[derive(Debug)]
enum Balance {
    SettleBefore { until: Duration },
    Measure(Vec<ImuSample>),
    SettleAfter { until: Duration },
    Run,
}

/// The kind of the last motion. Changing it writes the old position once more,
/// which switches relaxed servos back on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    None,
    Position,
    Attitude,
    Move,
    Balance,
}

impl Engine {
    /// The first step returns the start position. Measure `offsets` with the
    /// robot level and still.
    pub fn new(calibration: Calibration, offsets: ImuOffsets) -> Self {
        let mut engine = Self {
            calibration,
            imu: ImuFilter::new(offsets),
            pid_x: Pid::new(0.5, 0.0, 0.0025),
            pid_y: Pid::new(0.5, 0.0, 0.0025),
            body_height: posture::START_HEIGHT,
            feet: NEUTRAL_FEET,
            pending: VecDeque::new(),
            activity: Activity::None,
            mode: Mode::None,
            relaxed_by_command: false,
            walked: None,
            last_command: None,
        };
        engine.push_frame();
        engine
    }

    /// Whether a movement is unfinished. It is `false` between two gait cycles
    /// and while balancing.
    pub fn is_busy(&self) -> bool {
        !self.pending.is_empty() || matches!(self.activity, Activity::Walk { cycle: Some(_), .. } | Activity::Land(_))
    }

    /// Whether only auto-relax can happen without another command.
    pub fn is_idle(&self) -> bool {
        self.pending.is_empty() && self.walked.is_none() && matches!(self.activity, Activity::None)
    }

    /// When an idle engine relaxes the servos by itself, if ever.
    pub fn relax_at(&self) -> Option<Duration> {
        // It waits for longer than this time, not exactly this time.
        self.last_command.map(|since| since + AUTO_RELAX + Duration::from_millis(1))
    }

    /// Whether the robot walks until another command replaces this one.
    pub fn is_walking_on(&self) -> bool {
        matches!(&self.activity, Activity::Walk { command, .. } if command.repeats())
    }

    /// Whether a walk left the feet where they are, maybe in the air.
    pub fn is_mid_walk(&self) -> bool {
        self.walked.is_some()
    }

    /// Whether this move can follow the last gait cycle without landing first.
    pub fn can_continue_with(&self, next: &Move) -> bool {
        self.walked == Some(next.gait) && !next.is_stop()
    }

    /// Ends the current walk or balancing. After a walk, the next steps lower
    /// raised feet and return all legs to the normal stance; `is_busy()` is
    /// `true` until then. Does nothing if the robot is already standing still.
    pub fn land(&mut self, now: Duration) {
        if self.walked.is_none() && matches!(self.activity, Activity::None)
            || matches!(self.activity, Activity::Land(_))
        {
            return;
        }
        // Keep the servos on for a while, unless auto-relax is disabled.
        self.last_command = self.last_command.map(|_| now);
        self.activity = Activity::None;
        if self.walked.is_some() {
            let stance = posture::to_leg_coordinates(&posture::standing(self.body_height));
            let landing = Landing::new(self.feet, stance);
            if landing.is_finished() {
                self.walked = None;
            } else {
                self.activity = Activity::Land(landing);
            }
        }
    }

    /// Whether the next `step()` can use an IMU sample. While measuring for
    /// balance mode it takes [`CALIBRATION_SAMPLES`] of them, one per step, and
    /// those steps can follow each other as fast as the sensor allows.
    pub fn wants_imu(&self) -> bool {
        self.pending.is_empty() && matches!(self.activity, Activity::Balance(Balance::Measure(_) | Balance::Run))
    }

    /// Starts a command, replacing the current one. A gait cycle that is still
    /// running is dropped where it is, so wait until `is_busy()` is `false` or
    /// use [`Controller`](super::Controller), which also lands first.
    pub fn handle(&mut self, command: MotionCommand, now: Duration) {
        if command == MotionCommand::ToggleRelax {
            // Python handles this outside the motion thread: it changes
            // nothing else and does not delay auto-relax.
            self.relaxed_by_command = !self.relaxed_by_command;
            if self.relaxed_by_command {
                self.pending.push_back(Output::Relax);
            } else {
                self.push_frame();
            }
            return;
        }

        self.last_command = Some(now);
        self.activity = Activity::None;
        match command {
            MotionCommand::Position { x, y, z } => {
                self.enter(Mode::Position);
                self.body_height = -30.0 - f64::from(z);
                self.push_pose(&posture::shifted(x.into(), y.into(), self.body_height));
            }
            MotionCommand::Attitude { roll, pitch, yaw } => {
                self.enter(Mode::Attitude);
                let (about_x, about_y) = (pitch.into(), roll.into());
                self.push_pose(&posture::tilted(about_x, about_y, yaw.into(), self.body_height));
            }
            MotionCommand::Move(command) => {
                if command.repeats() {
                    self.enter(Mode::Move);
                } else if command.is_stop() {
                    self.push_pose(&posture::standing(self.body_height));
                    return;
                }
                let cycle = self.new_cycle(&command);
                // An unknown gait has no cycle. A turn with it is over at once.
                if cycle.is_some() || command.repeats() {
                    self.activity = Activity::Walk { command, cycle };
                }
            }
            MotionCommand::Balance(true) => {
                self.enter(Mode::Balance);
                self.push_pose(&posture::standing(self.body_height));
                self.activity = Activity::Balance(Balance::SettleBefore { until: now + SETTLE_BEFORE });
            }
            MotionCommand::Balance(false) => {}
            MotionCommand::CalibrationPose => self.calibration_pose(),
            MotionCommand::CalibrateLeg { leg, position } => {
                self.calibration_pose();
                self.calibration.set_leg(leg, position);
                self.push_frame();
            }
            MotionCommand::SaveCalibration => {
                self.calibration_pose();
                let text = self.calibration.to_text();
                self.pending.push_back(Output::SavePoints(text));
            }
            MotionCommand::ToggleRelax => unreachable!("handled above"),
        }
    }

    /// Advances by one tick. Without the sample it wants, the robot holds still.
    pub fn step(&mut self, now: Duration, sample: Option<ImuSample>) -> Output {
        if let Some(output) = self.pending.pop_front() {
            return output;
        }
        match &mut self.activity {
            Activity::None => self.auto_relax(now),
            Activity::Walk { .. } => self.walk(),
            Activity::Land(landing) => {
                self.feet = landing.advance();
                if landing.is_finished() {
                    self.activity = Activity::None;
                    self.walked = None;
                }
                Output::Frame(self.frame())
            }
            Activity::Balance(_) => self.balance(now, sample),
        }
    }

    fn auto_relax(&mut self, now: Duration) -> Output {
        match self.last_command {
            Some(since) if now.saturating_sub(since) > AUTO_RELAX => {
                self.last_command = Some(now);
                self.mode = Mode::None;
                Output::Relax
            }
            _ => Output::Idle,
        }
    }

    fn walk(&mut self) -> Output {
        let Activity::Walk { command, cycle } = &mut self.activity else {
            return Output::Idle;
        };
        let command = *command;
        let Some(mut current) = cycle.take().or_else(|| self.new_cycle(&command)) else {
            return Output::Idle; // an unknown gait
        };
        self.feet = posture::to_leg_coordinates(current.advance());
        self.walked = Some(command.gait);
        self.activity = if !current.is_finished() {
            Activity::Walk { command, cycle: Some(current) }
        } else if command.repeats() {
            Activity::Walk { command, cycle: None }
        } else {
            Activity::None
        };
        Output::Frame(self.frame())
    }

    fn balance(&mut self, now: Duration, sample: Option<ImuSample>) -> Output {
        let Activity::Balance(phase) = &mut self.activity else {
            return Output::Idle;
        };
        match phase {
            Balance::SettleBefore { until } => {
                if now >= *until {
                    *phase = Balance::Measure(Vec::with_capacity(CALIBRATION_SAMPLES));
                }
                Output::Idle
            }
            Balance::Measure(samples) => {
                samples.extend(sample);
                if samples.len() >= CALIBRATION_SAMPLES {
                    self.imu.set_offsets(ImuOffsets::measure(samples));
                    *phase = Balance::SettleAfter { until: now + SETTLE_AFTER };
                }
                Output::Idle
            }
            Balance::SettleAfter { until } => {
                if now >= *until {
                    *phase = Balance::Run;
                }
                Output::Idle
            }
            Balance::Run => match sample {
                Some(sample) => self.balance_frame(&sample),
                None => Output::Idle,
            },
        }
    }

    fn balance_frame(&mut self, sample: &ImuSample) -> Output {
        let tilt = self.imu.update(sample);
        let correct_y = self.pid_y.update(tilt.about_y);
        let correct_x = self.pid_x.update(tilt.about_x);
        let points = posture::tilted(correct_x, correct_y, 0.0, self.body_height);
        self.feet = posture::to_leg_coordinates(&points);
        let mut frame = self.frame();
        frame.balance = Some(BalanceTrace {
            about_x: tilt.about_x,
            about_y: tilt.about_y,
            about_z: tilt.about_z,
            correct_x,
            correct_y,
        });
        Output::Frame(frame)
    }

    fn new_cycle(&self, command: &Move) -> Option<GaitCycle> {
        let cycle = GaitCycle::new(command, self.body_height, &self.feet);
        (!cycle.is_finished()).then_some(cycle)
    }

    fn enter(&mut self, mode: Mode) {
        if self.mode != mode {
            self.push_frame();
            self.mode = mode;
        }
    }

    fn calibration_pose(&mut self) {
        self.last_command = None;
        self.feet = NEUTRAL_FEET;
        self.walked = None;
        self.push_frame();
    }

    fn push_pose(&mut self, points: &Feet) {
        self.feet = posture::to_leg_coordinates(points);
        self.walked = None;
        self.push_frame();
    }

    fn push_frame(&mut self) {
        let frame = self.frame();
        self.pending.push_back(Output::Frame(frame));
    }

    fn frame(&self) -> Frame {
        Frame { feet: self.feet, angles: self.calibration.servo_angles(&self.feet), balance: None }
    }
}
