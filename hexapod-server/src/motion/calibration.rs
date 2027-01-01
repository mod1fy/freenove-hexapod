use std::fmt;

use super::leg::{joint_angles, within_reach};
use super::{Feet, LegAngles};

/// Where the feet are in the calibration pose, in their legs' coordinates.
pub(super) const NEUTRAL_FEET: Feet = [[140.0, 0.0, 0.0]; 6];

/// Corrects for how each leg was assembled.
#[derive(Debug, Clone)]
pub struct Calibration {
    /// The contents of `point.txt`.
    points: [[i32; 3]; 6],
    offsets: LegAngles,
}

/// `point.txt` is not six lines of three integers.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PointsError {
    /// The first bad line, counting from 1.
    pub line: usize,
}

impl fmt::Display for PointsError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "line {}: expected six lines of three tab-separated integers", self.line)
    }
}

impl std::error::Error for PointsError {}

impl Calibration {
    pub fn new(points: [[i32; 3]; 6]) -> Self {
        let mut calibration = Self { points, offsets: [[0; 3]; 6] };
        for leg in 0..6 {
            calibration.update(leg);
        }
        calibration
    }

    /// Reads the contents of `point.txt`.
    pub fn from_text(text: &str) -> Result<Self, PointsError> {
        let mut points = [[0; 3]; 6];
        let mut lines = text.trim_end().lines();
        for (index, point) in points.iter_mut().enumerate() {
            let error = PointsError { line: index + 1 };
            let line = lines.next().ok_or(error.clone())?;
            let values: Result<Vec<i32>, _> = line.trim().split('\t').map(|value| value.trim().parse()).collect();
            *point = values.ok().and_then(|values| values.try_into().ok()).ok_or(error)?;
        }
        match lines.next() {
            Some(_) => Err(PointsError { line: 7 }),
            None => Ok(Self::new(points)),
        }
    }

    /// The contents to write to `point.txt`.
    pub fn to_text(&self) -> String {
        self.points.iter().map(|[x, y, z]| format!("{x}\t{y}\t{z}\n")).collect()
    }

    pub(super) fn set_leg(&mut self, leg: usize, point: [i32; 3]) {
        self.points[leg] = point;
        self.update(leg);
    }

    fn update(&mut self, leg: usize) {
        let calibrated = joint_angles(self.points[leg].map(f64::from));
        let neutral = joint_angles(NEUTRAL_FEET[leg]);
        for joint in 0..3 {
            self.offsets[leg][joint] = calibrated[joint].saturating_sub(neutral[joint]);
        }
    }

    /// Servo angles for these foot positions, or `None` if any is out of range.
    pub fn servo_angles(&self, feet: &Feet) -> Option<LegAngles> {
        if !within_reach(feet) {
            return None;
        }
        Some(std::array::from_fn(|leg| {
            let joints = joint_angles(feet[leg]);
            let [a, b, c] = std::array::from_fn(|joint| joints[joint] + self.offsets[leg][joint]);
            // The two sides of the robot are mirrored.
            let angles = if leg < 3 { [a, 90 - b, c] } else { [a, 90 + b, 180 - c] };
            angles.map(|angle| angle.clamp(0, 180))
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn point_file() {
        let text = "140\t0\t0\n".repeat(5) + "1\t-2\t3\t\n";
        let calibration = Calibration::from_text(&text).unwrap();
        assert_eq!(calibration.points[5], [1, -2, 3]);
        assert_eq!(calibration.to_text(), text.replace("3\t\n", "3\n"));
    }

    #[test]
    fn bad_point_file() {
        let good = "140\t0\t0\n";
        for (text, line) in [
            (String::new(), 1),
            (good.repeat(5), 6),
            (good.repeat(7), 7),
            (good.repeat(2) + "1\t2\n" + &good.repeat(3), 3),
            (good.repeat(3) + "1\t2\tx\n" + &good.repeat(2), 4),
        ] {
            assert_eq!(Calibration::from_text(&text).unwrap_err().line, line);
        }
    }
}
