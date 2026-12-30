use crate::math::{Quat, Vec3};
use crate::physics::state::{ControlInput, DroneConfig, DroneState};

pub fn step(state: &DroneState, input: &ControlInput, config: &DroneConfig, dt: f64) -> DroneState {
    step_with_wind(state, input, config, &Vec3::zeros(), dt)
}

pub fn step_with_wind(
    state: &DroneState,
    input: &ControlInput,
    config: &DroneConfig,
    wind: &Vec3,
    dt: f64,
) -> DroneState {
    // Thrust acts along body +Z; rotate it into the world frame.
    let thrust_force = input.thrust.clamp(0.0, 1.0) * config.max_thrust;
    let thrust_body = Vec3::new(0.0, 0.0, thrust_force);
    let thrust_world = state.attitude.transform_vector(&thrust_body);

    let gravity = Vec3::new(0.0, 0.0, -config.mass * config.g);

    // Drag depends on airspeed, so use velocity relative to the wind.
    let rel = state.velocity - *wind;
    let speed = rel.norm();
    let drag = if speed > 1e-12 {
        -config.drag_coeff * rel * speed
    } else {
        Vec3::zeros()
    };

    let total_force = thrust_world + gravity + drag;
    let accel = total_force / config.mass;

    let alpha = input.torque / config.inertia;

    // Semi-implicit Euler integration.
    let new_velocity = state.velocity + accel * dt;
    let new_position = state.position + new_velocity * dt;

    let new_angular = state.angular_velocity + alpha * dt;
    let delta = Quat::from_scaled_axis(new_angular * dt);
    let new_attitude = state.attitude * delta;

    DroneState {
        position: new_position,
        velocity: new_velocity,
        attitude: new_attitude,
        angular_velocity: new_angular,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    #[test]
    fn falls_with_zero_thrust() {
        let cfg = DroneConfig::default();
        let mut state = DroneState::new();
        // start at z=0
        let input = ControlInput {
            thrust: 0.0,
            torque: Vec3::zeros(),
        };
        let dt = 0.01;
        let steps = 100; // 1 second
        for _ in 0..steps {
            state = step(&state, &input, &cfg, dt);
        }
        // z should be about -4.9
        assert!(
            state.position.z < -4.0 && state.position.z > -6.0,
            "z={}",
            state.position.z
        );
    }

    #[test]
    fn hovers() {
        let cfg = DroneConfig::default();
        let mut state = DroneState::new();
        // hover thrust = weight/max_thrust = 0.5
        let input = ControlInput {
            thrust: 0.5,
            torque: Vec3::zeros(),
        };
        let dt = 0.01;
        for _ in 0..200 {
            state = step(&state, &input, &cfg, dt);
        }
        assert!(state.velocity.z.abs() < 0.5, "vz={}", state.velocity.z);
        // position roughly stable
        assert!(state.position.z.abs() < 2.0, "z={}", state.position.z);
    }

    #[test]
    fn torque_spins() {
        let cfg = DroneConfig::default();
        let mut state = DroneState::new();
        let input = ControlInput {
            thrust: 0.0,
            torque: Vec3::new(0.0, 0.0, 1.0),
        };
        let dt = 0.01;
        for _ in 0..10 {
            state = step(&state, &input, &cfg, dt);
        }
        assert!(state.angular_velocity.z > 0.0);
    }

    #[test]
    fn deterministic() {
        let cfg = DroneConfig::default();
        let s0 = DroneState::new();
        let input = ControlInput {
            thrust: 0.3,
            torque: Vec3::new(0.1, 0.0, 0.0),
        };
        let mut a = s0.clone();
        let mut b = s0.clone();
        for _ in 0..50 {
            a = step(&a, &input, &cfg, 0.01);
            b = step(&b, &input, &cfg, 0.01);
        }
        assert_eq!(a.position, b.position);
        assert_eq!(a.velocity, b.velocity);
    }
}
