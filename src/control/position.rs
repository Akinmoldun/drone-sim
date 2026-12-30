use crate::math::{Quat, Vec3};
use crate::physics::DroneConfig;

#[derive(Clone, Debug)]
pub struct PositionController {
    pub kp: f64,
    pub kd: f64,
    pub max_accel: f64,
}

impl PositionController {
    pub fn new() -> Self {
        Self {
            kp: 2.0,
            kd: 1.5,
            max_accel: 5.0,
        }
    }

    /// Returns desired acceleration (world frame).
    pub fn update(&self, pos_sp: &Vec3, vel_sp: &Vec3, pos: &Vec3, vel: &Vec3) -> Vec3 {
        let pos_err = pos_sp - pos;
        let vel_err = vel_sp - vel;
        let mut a = pos_err * self.kp + vel_err * self.kd;
        let n = a.norm();
        if n > self.max_accel {
            a *= self.max_accel / n;
        }
        a
    }
}

impl Default for PositionController {
    fn default() -> Self {
        Self::new()
    }
}

pub fn accel_to_attitude_thrust(accel: &Vec3, yaw: f64, cfg: &DroneConfig) -> (Quat, f64) {
    // desired thrust acceleration in world = accel + g (to counter gravity)
    let g = cfg.g;
    let ax = accel.x;
    let ay = accel.y;
    let az = accel.z + g;
    let roll = (-ay).atan2(az);
    let pitch = ax.atan2(az);
    let yaw_q = Quat::from_euler_angles(roll, pitch, yaw);
    // thrust magnitude normalized
    let thrust_accel = (ax * ax + ay * ay + az * az).sqrt();
    let thrust = (cfg.mass * thrust_accel / cfg.max_thrust).clamp(0.0, 1.0);
    (yaw_q, thrust)
}
