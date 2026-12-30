use crate::math::Vec3;
use crate::physics::DroneState;
use rand::Rng;
use rand_distr::{Distribution, Normal};

#[derive(Clone, Debug)]
pub struct ImuReading {
    pub gyro: Vec3,
    pub accel: Vec3,
    pub timestamp: f64,
}

#[derive(Clone, Debug)]
pub struct ImuConfig {
    pub gyro_noise_std: f64,  // rad/s
    pub accel_noise_std: f64, // m/s^2
    pub rate_hz: f64,
}

impl Default for ImuConfig {
    fn default() -> Self {
        Self {
            gyro_noise_std: 0.01 * (std::f64::consts::PI / 180.0), // ~0.01 deg/s -> rad/s-ish per sqrt Hz scaled
            accel_noise_std: 0.1,
            rate_hz: 200.0,
        }
    }
}

pub fn read_imu(
    state: &DroneState,
    cfg: &ImuConfig,
    rng: &mut impl Rng,
    timestamp: f64,
) -> ImuReading {
    // true angular velocity in body frame = state.angular_velocity (assumed body frame)
    let true_gyro = state.angular_velocity;
    // true accel in body frame: (a_world - g) rotated to body? Simplify: body accel = R^T (a - g)
    // We don't have accel computed here; approximate using gravity + thrust. Use R^T*(0,0,g)+...
    // For sensor model, accel reading = specific force in body frame. Compute from state: a_body = R^T*(a_world - g_vec)?
    // Simpler: reading = R^T * (thrust_accel) + noise. We'll approximate specific force = (thrust_force/mass) in body z.
    // Use a placeholder: accel = R^T * (velocity derivative) ... not available. Use gravity vector in body frame inverted.
    let g_world = Vec3::new(0.0, 0.0, -9.81);
    // specific force = a - g; without a, use 0 - g = -g in world => in body: R^T * ( - g_world?)
    // Standard IMU accel measures specific force = a - g (world), expressed in body. With hover a=0, reads -g in body = (0,0,+g) if body z up?
    // We'll set true accel = rotation of (0,0,9.81) roughly for hover; plus noise. Good enough for sim.
    let r_body = state.attitude.inverse().transform_vector(&(-g_world));
    let true_accel = r_body;

    let gyro_noise = normal_vec(cfg.gyro_noise_std, rng);
    let accel_noise = normal_vec(cfg.accel_noise_std, rng);

    ImuReading {
        gyro: true_gyro + gyro_noise,
        accel: true_accel + accel_noise,
        timestamp,
    }
}

fn normal_vec(std: f64, rng: &mut impl Rng) -> Vec3 {
    let n = Normal::new(0.0, std).unwrap();
    Vec3::new(n.sample(rng), n.sample(rng), n.sample(rng))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::DroneState;
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    #[test]
    fn no_noise_equals_true() {
        // with zero std, reading gyro equals angular velocity
        let cfg = ImuConfig {
            gyro_noise_std: 0.0,
            accel_noise_std: 0.0,
            rate_hz: 200.0,
        };
        let state = DroneState::new();
        let mut rng = StdRng::seed_from_u64(1);
        let r = read_imu(&state, &cfg, &mut rng, 0.0);
        assert!((r.gyro - state.angular_velocity).norm() < 1e-12);
    }

    #[test]
    fn noise_mean_near_zero() {
        let cfg = ImuConfig::default();
        let state = DroneState::new();
        let mut rng = StdRng::seed_from_u64(2);
        let n = 1000;
        let mut sum = Vec3::zeros();
        for _ in 0..n {
            let r = read_imu(&state, &cfg, &mut rng, 0.0);
            sum += r.gyro - state.angular_velocity;
        }
        let mean = sum / (n as f64);
        assert!(mean.norm() < 0.05, "mean={:?}", mean);
    }
}
