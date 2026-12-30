use crate::math::Vec3;
use crate::physics::DroneState;
use rand::Rng;
use rand_distr::{Distribution, Normal};

#[derive(Clone, Debug)]
pub struct GpsReading {
    pub position: Vec3,
    pub velocity: Vec3,
    pub timestamp: f64,
}

#[derive(Clone, Debug)]
pub struct GpsConfig {
    pub pos_noise_std: f64, // meters
    pub vel_noise_std: f64, // m/s
    pub rate_hz: f64,
}

impl Default for GpsConfig {
    fn default() -> Self {
        Self {
            pos_noise_std: 3.0,
            vel_noise_std: 0.1,
            rate_hz: 5.0,
        }
    }
}

pub fn read_gps(
    state: &DroneState,
    cfg: &GpsConfig,
    rng: &mut impl Rng,
    timestamp: f64,
) -> GpsReading {
    let pos_noise = normal_vec(cfg.pos_noise_std, rng);
    let vel_noise = normal_vec(cfg.vel_noise_std, rng);
    GpsReading {
        position: state.position + pos_noise,
        velocity: state.velocity + vel_noise,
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
        let cfg = GpsConfig {
            pos_noise_std: 0.0,
            vel_noise_std: 0.0,
            rate_hz: 5.0,
        };
        let state = DroneState::new();
        let mut rng = StdRng::seed_from_u64(1);
        let r = read_gps(&state, &cfg, &mut rng, 0.0);
        assert!((r.position - state.position).norm() < 1e-12);
        assert!((r.velocity - state.velocity).norm() < 1e-12);
    }
}
