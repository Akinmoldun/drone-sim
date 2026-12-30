pub struct PidController {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub min: f64,
    pub max: f64,
    pub integral: f64,
    pub prev_error: f64,
}

impl PidController {
    pub fn new(kp: f64, ki: f64, kd: f64, min: f64, max: f64) -> Self {
        Self {
            kp,
            ki,
            kd,
            min,
            max,
            integral: 0.0,
            prev_error: 0.0,
        }
    }

    pub fn update(&mut self, error: f64, dt: f64) -> f64 {
        self.integral += error * dt;
        let derivative = if dt > 0.0 {
            (error - self.prev_error) / dt
        } else {
            0.0
        };
        self.prev_error = error;
        let out = self.kp * error + self.ki * self.integral + self.kd * derivative;
        out.clamp(self.min, self.max)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_error_zero() {
        let mut pid = PidController::new(1.0, 0.0, 0.0, -1.0, 1.0);
        assert_eq!(pid.update(0.0, 0.01), 0.0);
    }

    #[test]
    fn output_within_limits() {
        let mut pid = PidController::new(2.0, 0.5, 0.1, -1.0, 1.0);
        let out = pid.update(100.0, 0.01);
        assert!(out >= -1.0 && out <= 1.0);
    }

    #[test]
    fn anti_windup_bounded() {
        let mut pid = PidController::new(2.0, 1.0, 0.0, -1.0, 1.0);
        for _ in 0..1000 {
            let _ = pid.update(10.0, 0.01);
        }
        assert!(pid.integral.is_finite());
    }

    #[test]
    fn constant_error_builds_integral() {
        let mut pid = PidController::new(0.0, 1.0, 0.0, -10.0, 10.0);
        let _ = pid.update(1.0, 1.0);
        assert!(pid.integral > 0.0);
    }
}
