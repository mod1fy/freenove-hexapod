//! Python's `round()`, where exact halves go to the nearest even digit.

/// `round(value)`. Not a number becomes 0.
pub fn round(value: f64) -> i32 {
    value.round_ties_even() as i32
}

/// `round(value, digits)`. Python rounds the exact decimal value of the float,
/// and so does Rust's formatting. Scaling by a power of ten would not.
pub fn round_to(value: f64, digits: usize) -> f64 {
    format!("{value:.digits$}").parse().unwrap_or(value)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Expected values are from Python.
    #[test]
    fn matches_python() {
        for (value, expected) in [(0.5, 0), (1.5, 2), (2.5, 2), (-0.5, 0), (-1.5, -2)] {
            assert_eq!(round(value), expected, "{value}");
        }
        for (value, expected) in
            [(0.125, 0.12), (0.375, 0.38), (-0.125, -0.12), (0.285, 0.28), (1.005, 1.0), (2.675, 2.67)]
        {
            assert_eq!(round_to(value, 2), expected, "{value}");
        }
    }
}
