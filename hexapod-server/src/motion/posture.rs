use std::f64::consts::PI;

use super::{Feet, Point};

/// Height at start-up.
pub(super) const START_HEIGHT: f64 = -25.0;

/// Where the feet stand around the centre of the body.
const STANCE: [[f64; 2]; 6] =
    [[137.1, 189.4], [225.0, 0.0], [137.1, -189.4], [-137.1, -189.4], [-225.0, 0.0], [-137.1, 189.4]];

/// Direction of each leg in degrees, and distance from the centre of the body.
const MOUNTS: [(f64, f64); 6] =
    [(54.0, 94.0), (0.0, 85.0), (-54.0, 94.0), (-126.0, 94.0), (180.0, 85.0), (126.0, 94.0)];

/// How far the legs are mounted above a foot point at height 0.
pub(super) const MOUNT_HEIGHT: f64 = 14.0;

type Matrix = [[f64; 3]; 3];

/// Foot positions around the body for standing straight.
pub(super) fn standing(height: f64) -> Feet {
    STANCE.map(|[x, y]| [x, y, height])
}

/// Foot positions around the body with the body moved by x and y.
pub(super) fn shifted(x: f64, y: f64, height: f64) -> Feet {
    STANCE.map(|[foot_x, foot_y]| [foot_x - x, foot_y - y, height])
}

/// Foot positions around the body with the body tilted. Turns by `about_z`,
/// then `about_y`, then `about_x`.
pub(super) fn tilted(about_x: f64, about_y: f64, about_z: f64, height: f64) -> Feet {
    let [(sin_x, cos_x), (sin_y, cos_y), (sin_z, cos_z)] =
        [about_x, about_y, about_z].map(|angle| (angle * PI / 180.0).sin_cos());
    let rotate_x = [[1.0, 0.0, 0.0], [0.0, cos_x, -sin_x], [0.0, sin_x, cos_x]];
    let rotate_y = [[cos_y, 0.0, -sin_y], [0.0, 1.0, 0.0], [sin_y, 0.0, cos_y]];
    let rotate_z = [[cos_z, -sin_z, 0.0], [sin_z, cos_z, 0.0], [0.0, 0.0, 1.0]];
    let rotation = multiply(&multiply(&rotate_x, &rotate_y), &rotate_z);
    STANCE.map(|[x, y]| {
        let [foot_x, foot_y, foot_z] = rotation.map(|row| row[0] * x + row[1] * y);
        [foot_x, foot_y, height + foot_z]
    })
}

fn multiply(a: &Matrix, b: &Matrix) -> Matrix {
    a.map(|row| std::array::from_fn(|column| (0..3).map(|i| row[i] * b[i][column]).sum()))
}

/// Converts positions around the body to each leg's own coordinates.
pub(super) fn to_leg_coordinates(points: &Feet) -> Feet {
    std::array::from_fn(|leg| -> Point {
        let (direction, distance) = MOUNTS[leg];
        let (sin, cos) = (direction / 180.0 * PI).sin_cos();
        let [x, y, z] = points[leg];
        [x * cos + y * sin - distance, -x * sin + y * cos, z - MOUNT_HEIGHT]
    })
}
