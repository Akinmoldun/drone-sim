use crate::control::PidController;
use crate::math::{Quat, Vec3};
use nalgebra::Unit;

#[derive(Clone, Debug)]
pub struct AttitudeController {
    pub roll: PidController,
    pub pitch: PidController,
    pub yaw: PidController,
}

impl AttitudeController {
    pub fn new() -> Self {
        Self {
            roll: PidController::new(2.0, 0.1, 0.5, -1.0, 1.0),
            pitch: PidController::new(2.0, 0.1, 0.5, -1.0, 1.0),
            yaw: PidController::new(1.0, 0.05, 0.2, -1.0, 1.0),
        }
    }

    /// Returns torque (body frame) given desired and current attitude.
    pub fn update(&mut self, desired: &Quat, current: &Quat, dt: f64) -> Vec3 {
        // error rotation: desired * current^{-1}; convert to angle-axis
        let err_q = desired * current.inverse();
        let (axis, angle) = err_q
            .axis_angle()
            .unwrap_or((Unit::new_normalize(Vec3::z()), 0.0));
        let err_vec = axis.into_inner() * angle;
        // err_vec components in body/world; treat as world-ish. Use components.
        let tx = self.roll.update(err_vec.x, dt);
        let ty = self.pitch.update(err_vec.y, dt);
        let tz = self.yaw.update(err_vec.z, dt);
        Vec3::new(tx, ty, tz)
    }
}

impl Default for AttitudeController {
    fn default() -> Self {
        Self::new()
    }
}
