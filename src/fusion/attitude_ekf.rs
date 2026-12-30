use crate::math::{Quat, Vec3};
use crate::sensors::ImuReading;
use nalgebra::{Matrix3, Matrix6, SMatrix, SVector};

const GRAVITY: f64 = 9.81;

/// Error-state extended Kalman filter for attitude and gyro bias.
///
/// Nominal state: attitude quaternion `attitude` (world from body) and gyro
/// bias `gyro_bias`. Error state (6): rotation error in body frame (3) and
/// bias error (3). The accelerometer measures the gravity direction and
/// corrects roll and pitch. Yaw and the yaw component of bias are not
/// observable from gravity alone, so they are left to the gyro.
#[derive(Clone, Debug)]
pub struct AttitudeEkf {
    pub attitude: Quat,
    pub gyro_bias: Vec3,
    /// Error-state covariance, order: [rotation error (3), bias error (3)].
    pub p: Matrix6<f64>,
    /// Gyro noise density (rad/s / sqrt(Hz)).
    pub gyro_noise: f64,
    /// Bias random walk density (rad/s / sqrt(s)).
    pub bias_rw: f64,
    /// Accelerometer noise standard deviation (m/s^2).
    pub accel_noise: f64,
    /// Reject accel updates when the norm differs from gravity by more than this (m/s^2).
    pub accel_gate: f64,
}

impl AttitudeEkf {
    pub fn new() -> Self {
        let mut p = Matrix6::zeros();
        for i in 0..3 {
            p[(i, i)] = 0.1; // initial attitude uncertainty (rad^2)
            p[(i + 3, i + 3)] = 0.05; // initial bias uncertainty ((rad/s)^2)
        }
        Self {
            attitude: Quat::identity(),
            gyro_bias: Vec3::zeros(),
            p,
            gyro_noise: 0.01,
            bias_rw: 1e-3,
            accel_noise: 0.1,
            accel_gate: 2.0,
        }
    }

    /// Propagate attitude with the bias-corrected gyro and grow covariance.
    pub fn predict(&mut self, gyro: Vec3, dt: f64) {
        let w = gyro - self.gyro_bias;
        self.attitude *= Quat::from_scaled_axis(w * dt);

        // Error dynamics: dtheta_dot = -[w]x dtheta - db, db_dot = 0.
        let w_hat = skew(w);
        let i3 = Matrix3::identity();
        let mut f = Matrix6::identity();
        let top_left = i3 - w_hat * dt;
        f.fixed_view_mut::<3, 3>(0, 0).copy_from(&top_left);
        f.fixed_view_mut::<3, 3>(0, 3).copy_from(&(-i3 * dt));

        let mut q = Matrix6::zeros();
        let q_theta = self.gyro_noise * self.gyro_noise * dt;
        let q_bias = self.bias_rw * self.bias_rw * dt;
        for i in 0..3 {
            q[(i, i)] = q_theta;
            q[(i + 3, i + 3)] = q_bias;
        }

        self.p = f * self.p * f.transpose() + q;
    }

    /// Correct roll and pitch from the accelerometer's gravity direction.
    pub fn update_accel(&mut self, accel: Vec3) {
        let a_norm = accel.norm();
        if a_norm < 1e-6 || (a_norm - GRAVITY).abs() > self.accel_gate {
            return;
        }
        // Unit specific force in body frame, measured and predicted.
        let f_meas = accel / a_norm;
        let f_pred = self.attitude.inverse().transform_vector(&Vec3::z());

        // Residual: f_meas - f_pred = [f_pred]x * dtheta.
        let y = f_meas - f_pred;
        let mut h = SMatrix::<f64, 3, 6>::zeros();
        h.fixed_view_mut::<3, 3>(0, 0).copy_from(&skew(f_pred));

        let sigma = self.accel_noise / GRAVITY;
        let r = Matrix3::identity() * (sigma * sigma);
        let s: SMatrix<f64, 3, 3> = h * self.p * h.transpose() + r;
        let s_inv = s
            .try_inverse()
            .unwrap_or_else(SMatrix::<f64, 3, 3>::identity);
        let k: SMatrix<f64, 6, 3> = self.p * h.transpose() * s_inv;
        let dx: SVector<f64, 6> = k * y;

        // Inject the error state into the nominal state.
        // Gravity can only observe rotations perpendicular to f_pred; project
        // out the (unobservable) component along f_pred so accel updates cannot
        // corrupt yaw.
        let mut dtheta = Vec3::new(dx[0], dx[1], dx[2]);
        dtheta -= f_pred * f_pred.dot(&dtheta);
        self.attitude *= Quat::from_scaled_axis(dtheta);
        self.gyro_bias += Vec3::new(dx[3], dx[4], dx[5]);
        for i in 0..3 {
            self.gyro_bias[i] = self.gyro_bias[i].clamp(-1.0, 1.0);
        }

        // Joseph form keeps the covariance symmetric and positive.
        let i6 = Matrix6::identity();
        let ikh = i6 - k * h;
        self.p = ikh * self.p * ikh.transpose() + k * r * k.transpose();
    }

    pub fn update(&mut self, reading: &ImuReading, dt: f64) {
        self.predict(reading.gyro, dt);
        self.update_accel(reading.accel);
    }
}

impl Default for AttitudeEkf {
    fn default() -> Self {
        Self::new()
    }
}

fn skew(v: Vec3) -> Matrix3<f64> {
    Matrix3::new(0.0, -v.z, v.y, v.z, 0.0, -v.x, -v.y, v.x, 0.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::DroneState;
    use crate::sensors::{read_imu, ImuConfig};
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    #[test]
    fn estimates_roll_bias_and_keeps_level() {
        // Stationary level drone, constant gyro bias on roll (x axis).
        let true_bias = 0.05;
        let mut ekf = AttitudeEkf::new();
        let dt = 0.01;
        for _ in 0..2000 {
            let r = ImuReading {
                gyro: Vec3::new(true_bias, 0.0, 0.0),
                accel: Vec3::new(0.0, 0.0, GRAVITY),
                timestamp: 0.0,
            };
            ekf.update(&r, dt);
        }
        assert!(
            (ekf.gyro_bias.x - true_bias).abs() < 0.01,
            "bias={:?}",
            ekf.gyro_bias
        );
        // Attitude stays near level: gravity in body is close to +Z.
        let up = ekf.attitude.inverse().transform_vector(&Vec3::z());
        assert!(up.x.abs() < 0.05 && up.y.abs() < 0.05, "up={:?}", up);
        }
    
    #[test]
    fn no_bias_no_estimate() {
        let mut ekf = AttitudeEkf::new();
        let cfg = ImuConfig {
            gyro_noise_std: 0.0,
            accel_noise_std: 0.0,
            rate_hz: 100.0,
        };
        let state = DroneState::new();
        let mut rng = StdRng::seed_from_u64*5);
        for i in 0..500 {
            let r = read_imu(&state, &cfg, &mut rng, i as f64 * 0.01);
            ekf.update(&r, 0.01);
        }
        assert!(ekf.gyro_bias.norm() < 0.01, "bias={:?}", ekf.gyro_bias);
    }
    
    #[test]
    fn noisy_run_stays_finite_and_level() {
        let mut ekf = AttitudeEkf::new();
        let cfg = ImuConfig::default();
        let state = DroneState::new();
        let mut rng = StdRng::seed_from_u64(6);
        for i in 0..2000 {
            let r = read_imu(&state, &cfg, &mut rng, i as f64 * 0.01);
            ekf.update(&r, 0.01);
            assert!(ekf
                .attitude
                .quaternion()
                .coords
                .iter()
                .all(|v| v.is_finite()));
        }
        let up = ekf.attitude.inverse().transform_vector(&Vec3::z());
        assert!(up.z > 0.99, "up={:?}", up);
    }
    
    #[test]
    fn accel_gate_skips_large_specific_force() {
        // A 20 m/s^2 reading is outside the gate and must not move the estimate.
        let mut ekf = AttitudeEkf::new();
        let p_before = ekf.p;
        ekf.update_accel(Vec3::new(20.0, 0.0, 0.0));
        assert_eq((ekf.attitude, Quat::identity());
        let diff: f64 = (ekf.p - p_before).iter().map(|v| v.abs()).sum();
        assert!(diff < 1e-12, "covariance changed on gated accel");
    }
}
