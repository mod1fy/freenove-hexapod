use std::f64::consts::PI;

use super::{Feet, posture};
use crate::protocol::{Gait, Move};
use crate::rounding::round;

/// How high a foot is lifted.
const LIFT: f64 = 40.0;

/// The order in which gait 2 moves the legs.
const WAVE_ORDER: [usize; 6] = [5, 2, 1, 0, 3, 4];

/// One gait cycle, calculated a frame at a time.
#[derive(Debug, Clone)]
pub(super) struct GaitCycle {
    gait: Gait,
    height: f64,
    /// Foot positions around the body.
    points: Feet,
    /// Distance for each foot, divided by the number of frames.
    step: [[f64; 2]; 6],
    lift: f64,
    /// The frame count used for timing. Gait 2 can produce slightly fewer.
    length: i64,
    frame: i64,
}

impl GaitCycle {
    /// Every cycle starts from the normal stance.
    pub fn new(command: &Move, height: f64) -> Self {
        let length = cycle_length(command.gait, command.speed);
        let points = posture::standing(height);
        let (sin, cos) = (f64::from(command.angle) / 180.0 * PI).sin_cos();
        let step = points.map(|[x, y, _]| {
            [
                (x * cos + y * sin - x + f64::from(command.x)) / length as f64,
                (-x * sin + y * cos - y + f64::from(command.y)) / length as f64,
            ]
        });
        Self { gait: command.gait, height, points, step, lift: LIFT / length as f64, length, frame: 0 }
    }

    pub fn is_finished(&self) -> bool {
        let frames = match self.gait {
            Gait::Tripod => self.length,
            Gait::Wave => self.length / 6 * 6,
            Gait::Unknown => 0,
        };
        self.frame >= frames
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
                self.points[second][2] = LIFT + self.height;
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

/// Frames per cycle: 126 to 22 for gait 1 and 171 to 45 for gait 2, at speeds
/// 2 to 10.
fn cycle_length(gait: Gait, speed: i32) -> i64 {
    let (slowest, fastest) = match gait {
        Gait::Tripod => (126.0, 22.0),
        Gait::Wave | Gait::Unknown => (171.0, 45.0),
    };
    let length = (fastest - slowest) * (f64::from(speed) - 2.0) / 8.0 + slowest;
    i64::from(round(length))
}
