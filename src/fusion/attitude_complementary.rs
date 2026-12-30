use crate::math::{Quat, Vec3};
use crate::sensors::ImuReading;

/// Attitude estimator: gyro integration + accelerometer correction (complementary).
///
/// This filter does not estimate gyro bias, so attitude drifts under a constant
/// bias. See `AttitudeEkf` for an estimator that does.
#[derive(Clone, Debug)]
pub struct AttitudeComplementaryFilter {
    pub attitude: Quat,
    pub gyro_bias: Vec3,
    pub alpha: f64, // complementary filter gain for accel correction
}

impl AttitudeComplementaryFilter {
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
        // accel is specific force in body frame; gravity direction in body = -accel normalized (approx)
        let a_norm = accel.norm();
        if a_norm < 1e-6 {
            return;
        }
        let g_body = (-accel).normalize(); // expected gravity direction in body frame for level?
                                           // We want to correct roll/pitch so that gravity aligns with body Z. Use simple correction:
                                           // error between measured gravity direction and predicted (0,0,-1 in body? body z up?).
                                           // body frame z up, gravity in body = R^T * (0,0,-g) = should be (0,0,-1)*g for level.
                                           // measured g_body = -accel/g (unit). Predicted for current attitude: attitude^{-1} * (0,0,-1).
        let g_world = Vec3::new(0.0, 0.0, -1.0);
        let g_pred = self.attitude.inverse().transform_vector(&g_world);
        let err = g_body.cross(&g_pred);
        // apply small rotation correction
        let corr = Quat::from_scaled_axis(err * self.alpha);
        self.attitude = corr * self.attitude;
    }

    pub fn update(&mut self, reading: &ImuReading, dt: f64) {
        self.predict(reading.gyro, dt);
        self.update_accel(reading.accel);
    }
}

impl Default for AttitudeComplementaryFilter {
    fn default() -> Self {
        Self::new()
    }
}
