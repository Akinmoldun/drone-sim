use crate::fusion::{AttitudeComplementaryFilter, AttitudeEkf, KalmanFilter};
use crate::math::Vec3;
use crate::physics::DroneState;
use crate::sensors::{GpsReading, ImuReading};
use nalgebra::Vector6;

/// Common interface for attitude + position fusion backends.
///
/// Two implementations exist:
/// - `ComplementaryFusionEngine` (default): linear Kalman for position/velocity,
///   complementary filter for attitude.
/// - `EkfFusionEngine`: same position Kalman, but an error-state EKF for attitude
///   that also estimates gyro bias.
pub trait FusionEngine {
    fn process_imu(&mut self, reading: &ImuReading, dt: f64);
    fn process_gps(&mut self, reading: &GpsReading);
    fn predict(&mut self, dt: f64);
    fn state(&self) -> DroneState;
}

pub struct ComplementaryFusionEngine {
    pub kalman: KalmanFilter,
    pub attitude: AttitudeComplementaryFilter,
    pub last_gps_time: Option<f64>,
}

impl ComplementaryFusionEngine {
    pub fn new() -> Self {
        let x0 = Vector6::zeros();
        Self {
            kalman: KalmanFilter::new(&x0),
            attitude: AttitudeComplementaryFilter::new(),
            last_gps_time: None,
        }
    }
}

impl FusionEngine for ComplementaryFusionEngine {
    fn process_imu(&mut self, reading: &ImuReading, dt: f64) {
        self.attitude.update(reading, dt);
    }
    fn process_gps(&mut self, reading: &GpsReading) {
        self.kalman.predict(0.0);
        self.kalman
            .update_gps(reading.position, reading.velocity, 3.0, 0.1);
        self.last_gps_time = Some(reading.timestamp);
    }
    fn predict(&mut self, dt: f64) {
        self.kalman.predict(dt);
    }
    fn state(&self) -> DroneState {
        let mut s = DroneState::new();
        s.position = self.kalman.position();
        s.velocity = self.kalman.velocity();
        s.attitude = self.attitude.attitude;
        s.angular_velocity = Vec3::zeros();
        s
    }
}

impl Default for ComplementaryFusionEngine {
    fn default() -> Self {
        Self::new()
    }
}

pub struct EkfFusionEngine {
    pub kalman: KalmanFilter,
    pub attitude: AttitudeEkf,
    pub last_gps_time: Option<f64>,
}

impl EkfFusionEngine {
    pub fn new() -> Self {
        let x0 = Vector6::zeros();
        Self {
            kalman: KalmanFilter::new(&x0),
            attitude: AttitudeEkf::new(),
            last_gps_time: None,
        }
    }
}

impl FusionEngine for EkfFusionEngine {
    fn process_imu(&mut self, reading: &ImuReading, dt: f64) {
        self.attitude.update(reading, dt);
    }
    fn process_gps(&mut self, reading: &GpsReading) {
        self.kalman.predict(0.0);
        self.kalman
            .update_gps(reading.position, reading.velocity, 3.0, 0.1);
        self.last_gps_time = Some(reading.timestamp);
    }
    fn predict(&mut self, dt: f64) {
        self.kalman.predict(dt);
    }
    fn state(&self) -> DroneState {
        let mut s = DroneState::new();
        s.position = self.kalman.position();
        s.velocity = self.kalman.velocity();
        s.attitude = self.attitude.attitude;
        s.angular_velocity = Vec3::zeros();
        s
    }
}

impl Default for EkfFusionEngine {
    fn default() -> Self {
        Self::new()
    }
}
