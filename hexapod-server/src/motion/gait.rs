use std::f64::consts::PI;

use super::{Feet, posture};
use crate::protocol::{Gait, Move};
use crate::rounding::round;

/// How high a foot is lifted.
pub(super) const LIFT: f64 = 40.0;

/// The order in which gait 2 moves the legs.
const WAVE_ORDER: [usize; 6] = [5, 2, 1, 0, 3, 4];

/// One gait cycle, calculated a frame at a time.
#[derive(Debug, Clone)]
pub(super) struct GaitCycle {
    gait: Gait,
    height: f64,
    /// Heights of the feet before the cycle.
    start_heights: [f64; 6],
    /// Foot positions around the body.
    points: Feet,
    /// Distance for each foot, divided by the number of frames.
    step: [[f64; 2]; 6],
    lift: f64,
    /// The number of frames.
    length: i64,
    frame: i64,
}

impl GaitCycle {
    /// Every cycle starts from the normal stance. Only the heights of `feet`,
    /// where the feet are now in their legs' coordinates, are used.
    pub fn new(command: &Move, height: f64, feet: &Feet) -> Self {
        let length = cycle_length(command.gait, command.speed);
        let points = posture::standing(height);
        let (sin, cos) = (f64::from(command.angle) / 180.0 * PI).sin_cos();
        let step = points.map(|[x, y, _]| {
            [
                (x * cos + y * sin - x + f64::from(command.x)) / length as f64,
                (-x * sin + y * cos - y + f64::from(command.y)) / length as f64,
            ]
        });
        Self {
            gait: command.gait,
            height,
            start_heights: feet.map(|[_, _, z]| z + posture::MOUNT_HEIGHT),
            points,
            step,
            lift: LIFT / length as f64,
            length,
            frame: 0,
        }
    }

    pub fn is_finished(&self) -> bool {
        self.gait == Gait::Unknown || self.frame >= self.length
    }

    /// Calculates the next frame. Call only while the cycle is not finished.
    pub fn advance(&mut self) -> &Feet {
        match self.gait {
            Gait::Tripod => self.advance_tripod(),
            Gait::Wave => self.advance_wave(),
            Gait::Unknown => {}
        }
        self.frame += 1;
        &self.points
    }

    /// Legs 1, 3, 5 and legs 2, 4, 6 take turns. The cycle starts and ends
    /// with the second group halfway through its step, in the air.
    fn advance_tripod(&mut self) {
        let eighths = 8 * self.frame;
        let length = self.length;
        for first in [0, 2, 4] {
            let second = first + 1;
            if eighths < length {
                self.slide(first, -4.0);
                self.slide(second, 8.0);
                // Coming from a stop, raise the legs gradually. After another
                // cycle they are up already, and this keeps them there.
                let progress = (eighths + 8) as f64 / length as f64;
                let start = self.start_heights[second];
                self.points[second][2] = start + (LIFT + self.height - start) * progress;
            } else if eighths < 2 * length {
                self.slide(first, -4.0);
                self.raise(second, -8.0);
            } else if eighths < 3 * length {
                self.raise(first, 8.0);
                self.slide(second, -4.0);
            } else if eighths < 5 * length {
                self.slide(first, 8.0);
                self.slide(second, -4.0);
            } else if eighths < 6 * length {
                self.raise(first, -8.0);
                self.slide(second, -4.0);
            } else if eighths < 7 * length {
                self.slide(first, -4.0);
                self.raise(second, 8.0);
            } else {
                self.slide(first, -4.0);
                self.slide(second, 8.0);
            }
        }
    }

    /// Each leg in turn is raised, moved and lowered while the others push.
    fn advance_wave(&mut self) {
        let turn = self.length / 6;
        let moving = WAVE_ORDER[(self.frame / turn) as usize];
        let frame = self.frame % turn;
        for leg in 0..6 {
            if leg != moving {
                self.slide(leg, -2.0);
            } else if frame < self.length / 18 {
                self.raise(leg, 18.0);
            } else if frame < self.length / 9 {
                self.slide(leg, 30.0);
            } else {
                self.raise(leg, -18.0);
            }
        }
    }

    fn slide(&mut self, leg: usize, amount: f64) {
        self.points[leg][0] += amount * self.step[leg][0];
        self.points[leg][1] += amount * self.step[leg][1];
    }

    fn raise(&mut self, leg: usize, amount: f64) {
        self.points[leg][2] += amount * self.lift;
    }
}

/// Frames per cycle: 128 to 24 for gait 1 and 180 to 36 for gait 2, at speeds
/// 2 to 10. Each gait has phases of an eighth or an eighteenth of the cycle,
/// which must be whole frames for the feet to end where they started.
fn cycle_length(gait: Gait, speed: i32) -> i64 {
    let (slowest, fastest, phases) = match gait {
        Gait::Tripod => (126.0, 22.0, 8),
        Gait::Wave | Gait::Unknown => (171.0, 45.0, 18),
    };
    let length = (fastest - slowest) * (f64::from(speed) - 2.0) / 8.0 + slowest;
    i64::from(round(length / f64::from(phases)) * phases)
}
