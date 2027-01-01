//! Servo channels and pulse lengths. Channels 0-15 are on the PCA9685 at
//! `0x41`, channels 16-31 on the one at `0x40`.

use std::ops::RangeInclusive;

/// Channels of legs 1-6, joints 1-3.
pub const LEG_CHANNELS: [[usize; 3]; 6] =
    [[15, 14, 13], [12, 11, 10], [9, 8, 31], [22, 23, 27], [19, 20, 21], [16, 17, 18]];

/// Channels switched off when relaxing. This leaves the head servos on.
pub const RELAX_CHANNELS: RangeInclusive<usize> = 8..=31;

/// The PCA9685 "on" and "off" count that switches a channel off.
pub const OFF: u16 = 4096;

/// The PCA9685 "off" count for an angle of 0-180, limited to that range.
pub fn pulse(angle: i32) -> u16 {
    let microseconds = 2000.0 * f64::from(angle.clamp(0, 180)) / 180.0 + 500.0;
    (4095.0 * microseconds / 20000.0) as u16
}
