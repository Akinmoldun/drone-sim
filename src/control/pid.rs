#[derive(Clone, Debug)]
pub struct PidController {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub integral: f64,
    pub prev_error: f64,
    pub output_min: f64,
    pub output_max: f64,
    pub integral_min: f64,
    pub integral_max: f64,
    pub first: bool,
}

impl PidController {
    pub fn new(kp: f64, ki: f64, kd: f64, out_min: f64, out_max: f64) -> Self {
        Self {
            kp,
            ki,
            kd,
            integral: 0.0,
            prev_error: 0.0,
            output_min: out_min,
            output_max: out_max,
            integral_min: -1e6,
            integral_max: 1e6,
            first: true,
        }
    }

    pub fn update(&mut self, error: f64, dt: f64) -> f64 {
        if dt <= 0.0 {
            return 0.0;
        }
        self.integral += error * dt;
        // anti-windup: clamp integral
        self.integral = self.integral.clamp(self.integral_min, self.integral_max);

        let derivative = if self.first {
            self.first = false;
            0.0
        } else {
            (error - self.prev_error) / dt
        };
        self.prev_error = error;

        let mut output = self.kp * error + self.ki * self.integral + self.kd * derivative;
        // anti-windup on saturation: if saturated, freeze integral (back-calculation-ish) - simple clamp integral when saturated
        if output > self.output_max {
            // undo integral increment partially
            if self.ki != 0.0 {
                self.integral -= error * dt;
                self.integral = self.integral.clamp(self.integral_min, self.integral_max);
            }
            output = self.output_max;
        } else if output < self.output_min {
            if self.ki != 0.0 {
                self.integral -= error * dt;
                self.integral = self.integral.clamp(self.integral_min, self.integral_max);
            }
            output = self.output_min;
        }
        output.clamp(self.output_min, self.output_max)
    }

    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.prev_error = 0.0;
        self.first = true;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_error_zero() {
        let mut pid = PidController::new(1.0, 0.1, 0.01, -10.0, 10.0);
        let out = pid.update(0.0, 0.01);
        assert!(out.abs() < 1e-12);
    }

    #[test]
    fn constant_error_builds_integral() {
        let mut pid = PidController::new(0.0, 1.0, 0.0, -10.0, 10.0);
        for _ in 0..100 {
            pid.update(1.0, 0.01);
        }
        // integral ~1.0, output 1.0
        assert!((pid.integral - 1.0).abs() < 0.02);
    }

    #[test]
    fn anti_windup_bounded() {
        let mut pid = PidController::new(1.0, 1.0, 0.0, -1.0, 1.0);
        for _ in 0..10000 {
            pid.update(10.0, 0.01);
        }
        assert!(pid.integral.abs() < 100.0);
        let out = pid.update(10.0, 0.01);
        assert!(out <= 1.0 + 1e-9 && out >= -1.0 - 1e-9);
    }

    #[test]
    fn output_within_limits() {
        let mut pid = PidController::new(5.0, 5.0, 5.0, -2.0, 2.0);
        for e in [-10.0, -1.0, 0.0, 1.0, 10.0] {
            let out = pid.update(e, 0.01);
            assert!(out >= -2.0 && out <= 2.0);
        }
    }
}
