use crate::math::Vec3;
use crate::physics::state::{ControlInput, DroneConfig, DroneState};
use nalgebra::Vector3;

pub fn step(state: &DroneState, input: &ControlInput, config: &DroneConfig, dt: f64) -> DroneState {
    step_with_wind(state, input, config, &crate::math::Vec3::zeros(), dt)
}

pub fn step_with_wind(
    state: &DroneState,
    input: &ControlInput,
    config: &DroneConfig,
    wind: &crate::math::Vec3,
    dt: f64,
) -> DroneState {
    // forces in world frame
    let thrust_force = input.thrust.clamp(0.0, 1.0) * config.max_thrust;
    // thrust in body frame: +Z up in body (body Z up). Rotate to world.
    let thrust_body = Vector3::new(0.0, 0.0, thrust_force);
    let thrust_world = state.attitude.transform_vector(&thrust_body);

    let gravity = Vector3::new(0.0, 0.0, -config.mass * config.g);

    let rel = state.velocity - *wind;
    let speed = rel.norm();
    let drag = if speed > 1e-12 {
        -config.drag_coeff * rel * speed
    } else {
        Vector3::zeros()
    };

    let total_force = thrust_world + gravity + drag;
    let accel = total_force / config.mass;

    let alpha = input.torque / config.inertia;

    // semi-implicit euler
    let new_velocity = state.velocity + accel * dt;
    let new_position = state.position + new_velocity * dt;

    let new_angular = state.angular_velocity + alpha * dt;
    let delta = Quat::from_scaled_axis(new_angular * dt); // approximate; use updated
                                                          // Actually integrate with previous angular? Use semi-implicit: use new_angular for rotation? Use new_angular*dt.
    let new_attitude = state.attitude * delta;

    DroneState {
        position: new_position,
        velocity: new_velocity,
        attitude: new_attitude,
        angular_velocity: new_angular,
    }
}
