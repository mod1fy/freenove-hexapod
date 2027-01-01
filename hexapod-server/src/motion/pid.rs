#[derive(Debug, Clone)]
pub(super) struct Pid {
    kp: f64,
    ki: f64,
    kd: f64,
    integral: f64,
    last_error: f64,
}

const INTEGRAL_LIMIT: f64 = 10.0;

impl Pid {
    pub fn new(kp: f64, ki: f64, kd: f64) -> Self {
        Self { kp, ki, kd, integral: 0.0, last_error: 0.0 }
    }

    /// The correction that brings `value` towards zero.
    pub fn update(&mut self, value: f64) -> f64 {
        let error = -value;
        self.integral = (self.integral + error).clamp(-INTEGRAL_LIMIT, INTEGRAL_LIMIT);
        let derivative = error - self.last_error;
        self.last_error = error;
        self.kp * error + self.ki * self.integral + self.kd * derivative
    }
}
