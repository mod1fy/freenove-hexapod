use std::f64::consts::PI;

use super::{Feet, Point};
use crate::rounding::{round, round_to};

/// Lengths of the three leg segments.
const L1: f64 = 33.0;
const L2: f64 = 90.0;
const L3: f64 = 110.0;

/// Joint angles that put a foot at a point, before mirroring and calibration.
///
/// The axes are not those of `Feet`: for a foot at `[x, y, z]`, pass
/// `(-z, x, y)`. The result is only meaningful for points within reach.
pub fn coordinate_to_angle(x: f64, y: f64, z: f64) -> [i32; 3] {
    let a = PI / 2.0 - z.atan2(y);
    let x_4 = L1 * a.sin();
    let x_5 = L1 * a.cos();
    let l23 = ((z - x_5).powi(2) + (y - x_4).powi(2) + x.powi(2)).sqrt();
    let w = (x / l23).clamp(-1.0, 1.0);
    let v = ((L2 * L2 + l23 * l23 - L3 * L3) / (2.0 * L2 * l23)).clamp(-1.0, 1.0);
    let u = ((L2 * L2 + L3 * L3 - l23 * l23) / (2.0 * L3 * L2)).clamp(-1.0, 1.0);
    let b = round_to(w, 2).asin() - round_to(v, 2).acos();
    let c = PI - round_to(u, 2).acos();
    [a, b, c].map(|angle| round(angle.to_degrees()))
}

/// The joint angles of one foot, given in its leg's coordinates.
pub(super) fn joint_angles([x, y, z]: Point) -> [i32; 3] {
    coordinate_to_angle(-z, x, y)
}

/// One foot out of range makes the whole frame unusable.
pub(super) fn within_reach(feet: &Feet) -> bool {
    feet.iter().all(|[x, y, z]| {
        let length = (x * x + y * y + z * z).sqrt();
        (90.0..=248.0).contains(&length)
    })
}
