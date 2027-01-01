//! Motion maths: commands, time and IMU samples in, servo angles out.
//!
//! Distances are in mm and angles in degrees unless noted.

mod calibration;
mod controller;
mod engine;
mod gait;
mod imu;
mod landing;
mod leg;
mod pid;
mod posture;
pub mod servo;

pub use calibration::{Calibration, PointsError};
pub use controller::Controller;
pub use engine::{BalanceTrace, Engine, Frame, Output};
pub use imu::{CALIBRATION_SAMPLES, ImuOffsets, ImuSample};
pub use leg::coordinate_to_angle;

/// `[x, y, z]`, either of the body or of one leg.
pub type Point = [f64; 3];

/// Legs 1-6.
pub type Feet = [Point; 6];

/// Servo angles of legs 1-6, joints 1-3.
pub type LegAngles = [[i32; 3]; 6];
