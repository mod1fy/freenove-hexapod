/// Samples to average when measuring the sensor's offsets.
pub const CALIBRATION_SAMPLES: usize = 100;

/// Degrees per radian, as rounded by the Python server.
const DEGREES: f64 = 57.3;

const GRAVITY: f64 = 9.8;
const PROPORTIONAL_GAIN: f64 = 100.0;
const INTEGRAL_GAIN: f64 = 0.002;
const HALF_TIME_STEP: f64 = 0.001;

/// One reading of the MPU6050, as `[x, y, z]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    /// In m/s².
    pub accel: [f64; 3],
    /// In degrees per second.
    pub gyro: [f64; 3],
}

/// What the sensor reads when level and still, apart from gravity.
#[derive(Debug, Clone, Copy, Default)]
pub struct ImuOffsets {
    accel: [f64; 3],
    gyro: [f64; 3],
}

impl ImuOffsets {
    /// Averages samples taken while the robot is level and still.
    pub fn measure(samples: &[ImuSample]) -> Self {
        if samples.is_empty() {
            return Self::default();
        }
        let average = |values: fn(&ImuSample) -> [f64; 3]| -> [f64; 3] {
            std::array::from_fn(|axis| {
                let sum: f64 = samples.iter().map(|sample| values(sample)[axis]).sum();
                sum / samples.len() as f64
            })
        };
        let mut accel = average(|sample| sample.accel);
        accel[2] -= GRAVITY;
        Self { accel, gyro: average(|sample| sample.gyro) }
    }
}

/// Tilt in degrees, named by axis. Python's names for the first two are
/// swapped between files (issue 18).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(super) struct Tilt {
    pub about_x: f64,
    pub about_y: f64,
    pub about_z: f64,
}

/// Combines accelerometer and gyroscope into a tilt.
#[derive(Debug, Clone)]
pub(super) struct ImuFilter {
    offsets: ImuOffsets,
    accel: [Kalman; 3],
    gyro: [Kalman; 3],
    /// `[w, x, y, z]`
    quaternion: [f64; 4],
    integral_error: [f64; 3],
    tilt: Tilt,
}

impl ImuFilter {
    pub fn new(offsets: ImuOffsets) -> Self {
        Self {
            offsets,
            accel: Default::default(),
            gyro: Default::default(),
            quaternion: [1.0, 0.0, 0.0, 0.0],
            integral_error: [0.0; 3],
            tilt: Tilt::default(),
        }
    }

    pub fn set_offsets(&mut self, offsets: ImuOffsets) {
        self.offsets = offsets;
    }

    pub fn update(&mut self, sample: &ImuSample) -> Tilt {
        let [mut ax, mut ay, mut az]: [f64; 3] =
            std::array::from_fn(|axis| self.accel[axis].update(sample.accel[axis] - self.offsets.accel[axis]));
        let [mut gx, mut gy, mut gz]: [f64; 3] =
            std::array::from_fn(|axis| self.gyro[axis].update(sample.gyro[axis] - self.offsets.gyro[axis]));

        let norm = (ax * ax + ay * ay + az * az).sqrt();
        if norm == 0.0 {
            // No direction to use, for example from a dead sensor.
            return self.tilt;
        }
        ax /= norm;
        ay /= norm;
        az /= norm;

        let [mut w, mut x, mut y, mut z] = self.quaternion;
        let vx = 2.0 * (x * z - w * y);
        let vy = 2.0 * (w * x + y * z);
        let vz = w * w - x * x - y * y + z * z;
        let error = [ay * vz - az * vy, az * vx - ax * vz, ax * vy - ay * vx];

        for (integral, error) in self.integral_error.iter_mut().zip(error) {
            *integral += error * INTEGRAL_GAIN;
        }
        gx += PROPORTIONAL_GAIN * error[0] + self.integral_error[0];
        gy += PROPORTIONAL_GAIN * error[1] + self.integral_error[1];
        gz += PROPORTIONAL_GAIN * error[2] + self.integral_error[2];

        // As in Python: later lines use new values, and the last term of z
        // should be `y * gx` (issue 8).
        w += (-x * gx - y * gy - z * gz) * HALF_TIME_STEP;
        x += (w * gx + y * gz - z * gy) * HALF_TIME_STEP;
        y += (w * gy - x * gz + z * gx) * HALF_TIME_STEP;
        z += (w * gz + x * gy - y * x) * HALF_TIME_STEP;

        let norm = (w * w + x * x + y * y + z * z).sqrt();
        [w, x, y, z] = [w, x, y, z].map(|value| value / norm);
        self.quaternion = [w, x, y, z];

        self.tilt = Tilt {
            about_x: (2.0 * y * z + 2.0 * w * x).atan2(-2.0 * x * x - 2.0 * y * y + 1.0) * DEGREES,
            about_y: (-2.0 * x * z + 2.0 * w * y).clamp(-1.0, 1.0).asin() * DEGREES,
            about_z: (2.0 * (x * y + w * z)).atan2(w * w + x * x - y * y - z * z) * DEGREES,
        };
        self.tilt
    }
}

/// Smooths one sensor value.
#[derive(Debug, Clone)]
struct Kalman {
    covariance: f64,
    output: f64,
}

impl Default for Kalman {
    fn default() -> Self {
        Self { covariance: 1.0, output: 0.0 }
    }
}

impl Kalman {
    const PROCESS_NOISE: f64 = 0.001;
    const MEASUREMENT_NOISE: f64 = 0.1;
    /// From this difference on, the filter jumps part of the way at once.
    const JUMP: f64 = 60.0;

    fn update(&mut self, value: f64) -> f64 {
        let estimate =
            if (self.output - value).abs() >= Self::JUMP { value * 0.4 + self.output * 0.6 } else { self.output };
        let covariance = self.covariance + Self::PROCESS_NOISE;
        let gain = covariance / (covariance + Self::MEASUREMENT_NOISE);
        self.covariance = (1.0 - gain) * covariance;
        self.output = estimate + gain * (value - self.output);
        self.output
    }
}
