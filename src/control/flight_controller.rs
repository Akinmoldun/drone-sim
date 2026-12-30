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
