use crate::math::{Quat, Vec3};

#[derive(Clone, Debug)]
pub struct DroneState {
    pub position: Vec3,
    pub velocity: Vec3,
    pub attitude: Quat,
    pub angular_velocity: Vec3,
}

impl DroneState {
    pub fn new() -> Self {
        Self {
            position: Vec3::zeros(),
            velocity: Vec3::zeros(),
            attitude: Quat::identity(),
            angular_velocity: Vec3::zeros(),
        }
    }
}

impl Default for DroneState {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Debug)]
pub struct ControlInput {
    pub thrust: f64, // 0..1 normalized
    pub torque: Vec3,
}

#[derive(Clone, Debug)]
pub struct DroneConfig {
    pub mass: f64,
    pub inertia: f64,    // scalar, symmetric
    pub max_thrust: f64, // Newtons at thrust=1
    pub drag_coeff: f64, // 0.5*rho*Cd*A
    pub g: f64,
}

impl Default for DroneConfig {
    fn default() -> Self {
        let mass = 1.0;
        Self {
            mass,
            inertia: 0.01,
            max_thrust: 2.0 * mass * 9.81,
            drag_coeff: 0.05,
            g: 9.81,
        }
    }
}
