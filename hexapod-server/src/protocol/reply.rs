use std::fmt;

use crate::rounding::round_to;

/// A reply to the client. Its `Display` form includes the line break.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Reply {
    Power { volts: [f64; 2] },
    Sonic { cm: f64 },
}

impl fmt::Display for Reply {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        // `{:?}` prints floats as Python does: 8.0, not 8.
        match self {
            Self::Power { volts: [a, b] } => {
                writeln!(f, "CMD_POWER#{:?}#{:?}", round_to(*a, 2), round_to(*b, 2))
            }
            Self::Sonic { cm } => writeln!(f, "CMD_SONIC#{:?}", round_to(*cm, 1)),
        }
    }
}

/// Battery voltage for a reading of the ADS7830.
pub fn battery_volts(reading: u8) -> f64 {
    f64::from(reading) / 255.0 * 5.0 * 3.0
}
