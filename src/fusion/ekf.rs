use crate::math::{Quat, Vec3};
use crate::sensors::ImuReading;

/// Attitude estimator: gyro integration + accelerometer correction (complementary).
#[derive(Clone, Debug)]
pub struct AttitudeEKF {
    pub attitude: Quat,
    pub gyro_bias: Vec3,
    pub alpha: f64,
}

impl AttitudeEKF {
    pub fn new() -> Self {
        Self {
            attitude: Quat::identity(),
            gyro_bias: Vec3::zeros(),
            alpha: 0.02,
        }
    }

    pub fn predict(&mut self, gyro: Vec3, dt: f64) {
        let w = gyro - self.gyro_bias;
        let delta = Quat::from_scaled_axis(w * dt);
        self.attitude *= delta;
    }

    pub fn update_accel(&mut self, accel: Vec3) {
        let a_norm = accel.norm();
        if a_norm < 1e-6 {
            return;
        }
        let g_body = (-accel).normalize();
        let g_world = Vec3::new(0.0, 0.0, -1.0);
        let g_pred = self.attitude.inverse().transform_vector(&g_world);
        let err = g_body.cross(&g_pred);
        let corr = Quat::from_scaled_axis(err * self.alpha);
        self.attitude = corr * self.attitude;
    }

    pub fn update(&mut self, reading: &ImuReading, dt: f64) {
        self.predict(reading.gyro, dt);
        self.update_accel(reading.accel);
    }
}

impl Default for AttitudeEKF {
    fn default() -> Self {
        Self::new()
    }
}

pub struct FusionEngine {
    pub kalman: crate::fusion::kalman::KalmanFilter,
    pub attitude: AttitudeEKF,
    pub last_gps_time: Option<f64>,
}

impl FusionEngine {
    pub fn new() -> Self {
        let x0 = nalgebra::Vector6::zeros();
        Self {
            kalman: crate::fusion::kalman::KalmanFilter::new(&x0),
            attitude: AttitudeEKF::new(),
            last_gps_time: None,
        }
    }

    pub fn process_imu(&mut self, reading: &ImuReading, dt: f64) {
        self.attitude.update(reading, dt);
    }

    pub fn process_gps(&mut self, reading: &crate::sensors::GpsReading) {
        self.kalman.predict(0.0);
        self.kalman
            .update_gps(reading.position, reading.velocity, 3.0, 0.1);
        self.last_gps_time = Some(reading.timestamp);
    }

    pub fn predict(&mut self, dt: f64) {
        self.kalman.predict(dt);
    }

    pub fn state(&self) -> crate::physics::DroneState {
        let mut s = crate::physics::DroneState::new();
        s.position = self.kalman.position();
        s.velocity = self.kalman.velocity();
        s.attitude = self.attitude.attitude;
        s.angular_velocity = Vec3::zeros();
        s
    }
}

impl Default for FusionEngine {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::DroneState;
    use crate::sensors::{read_gps, read_imu, GpsConfig, ImuConfig};
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    #[test]
    fn attitude_no_diverge() {
        let mut ekf = AttitudeEKF::new();
        let mut rng = StdRng::seed_from_u64(1);
        let cfg = ImuConfig::default();
        let state = DroneState::new();
        for _ in 0..1000 {
            let r = read_imu(&state, &cfg, &mut rng, 0.0);
            ekf.update(&r, 0.01);
            assert!(ekf
                .attitude
                .quaternion()
                .coords
                .iter()
                .all(|v| v.is_finite()));
        }
    }

    #[test]
    fn fusion_engine_runs() {
        let mut fe = FusionEngine::new();
        let mut rng = StdRng::seed_from_u64(2);
        let icfg = ImuConfig::default();
        let gcfg = GpsConfig::default();
        let state = DroneState::new();
        for i in 0..100 {
            let r = read_imu(&state, &icfg, &mut rng, i as f64 * 0.01);
            fe.process_imu(&r, 0.01);
            fe.predict(0.01);
            if i % 20 == 0 {
                let gr = read_gps(&state, &gcfg, &mut rng, i as f64 * 0.01);
                fe.process_gps(&gr);
            }
        }
        let s = fe.state();
        assert!(s.position.x.is_finite());
    }
}
