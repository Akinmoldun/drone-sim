use crate::control::{accel_to_attitude_thrust, AttitudeController, PositionController};
use crate::math::Vec3;
use crate::physics::{ControlInput, DroneConfig, DroneState};

#[derive(Clone, Debug)]
pub struct Setpoint {
    pub position: Vec3,
    pub velocity: Vec3,
    pub yaw: f64,
}

#[derive(Clone, Debug)]
pub struct FlightController {
    pub position: PositionController,
    pub attitude: AttitudeController,
    pub config: DroneConfig,
}

impl FlightController {
    pub fn new(config: DroneConfig) -> Self {
        Self {
            position: PositionController::new(),
            attitude: AttitudeController::new(),
            config,
        }
    }

    pub fn update(&mut self, state: &DroneState, sp: &Setpoint, dt: f64) -> ControlInput {
        let accel =
            self.position
                .update(&sp.position, &sp.velocity, &state.position, &state.velocity);
        let (desired_att, thrust) = accel_to_attitude_thrust(&accel, sp.yaw, &self.config);
        let torque = self.attitude.update(&desired_att, &state.attitude, dt);
        ControlInput { thrust, torque }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::dynamics::step;

    #[test]
    fn recover_from_push() {
        let cfg = DroneConfig::default();
        let mut fc = FlightController::new(cfg.clone());
        let mut state = DroneState::new();
        // start at origin, hover setpoint origin
        let sp = Setpoint {
            position: Vec3::zeros(),
            velocity: Vec3::zeros(),
            yaw: 0.0,
        };
        // push: initial velocity +1 in x
        state.velocity = Vec3::new(1.0, 0.0, 0.0);
        let dt = 0.01;
        for _ in 0..200 {
            // 2 seconds
            let input = fc.update(&state, &sp, dt);
            state = step(&state, &input, &cfg, dt);
        }
        // velocity should be reduced
        assert!(state.velocity.norm() < 0.5, "vel={:?}", state.velocity);
    }

    #[test]
    fn hover_stable() {
        let cfg = DroneConfig::default();
        let mut fc = FlightController::new(cfg.clone());
        let mut state = DroneState::new();
        let sp = Setpoint {
            position: Vec3::zeros(),
            velocity: Vec3::zeros(),
            yaw: 0.0,
        };
        let dt = 0.01;
        for _ in 0..300 {
            let input = fc.update(&state, &sp, dt);
            state = step(&state, &input, &cfg, dt);
        }
        assert!(state.position.norm() < 1.0, "pos={:?}", state.position);
    }
}
