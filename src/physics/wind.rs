use crate::math::Vec3;
use rand::Rng;
use rand_distr::{Distribution, Normal};

#[derive(Clone, Debug)]
pub struct WindConfig {
    pub base: Vec3,
    pub gust_std: f64,
    pub gust_correlation_time: f64,
}

impl Default for WindConfig {
    fn default() -> Self {
        Self {
            base: Vec3::zeros(),
            gust_std: 0.0,
            gust_correlation_time: 2.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct WindModel {
    pub config: WindConfig,
    pub gust: Vec3,
}

impl WindModel {
    pub fn new(config: WindConfig) -> Self {
        Self {
            config,
            gust: Vec3::zeros(),
        }
    }

    /// Advance the gust (Ornstein-Uhlenbeck) and return the total wind velocity.
    pub fn step(&mut self, dt: f64, rng: &mut impl Rng) -> Vec3 {
        let c = self.config.gust_correlation_time.max(1e-3);
        let mean_revert = (-dt / c).exp();
        let noise_scale = self.config.gust_std * (1.0 - mean_revert * mean_revert).sqrt();
        let nrm = Normal::new(0.0, 1.0).unwrap();
        for i in 0..3 {
            let n: f64 = nrm.sample(rng);
            self.gust[i] = self.gust[i] * mean_revert + noise_scale * n;
        }
        self.config.base + self.gust
    }

    pub fn current(&self) -> Vec3 {
        self.config.base + self.gust
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    #[test]
    fn zero_gust_stays_zero() {
        let mut w = WindModel::new(WindConfig::default());
        let mut rng = StdRng::seed_from_u64(1);
        for _ in 0..100 {
            let v = w.step(0.01, &mut rng);
            assert_eq!(v, Vec3::zeros());
        }
    }

    #[test]
    fn steady_base_wind_constant() {
        let cfg = WindConfig {
            base: Vec3::new(3.0, 0.0, 0.0),
            gust_std: 0.0,
            gust_correlation_time: 2.0,
        };
        let mut w = WindModel::new(cfg);
        let mut rng = StdRng::seed_from_u64(2);
        for _ in 0..10 {
            let v = w.step(0.01, &mut rng);
            assert!((v.x - 3.0).abs() < 1e-12);
        }
    }

    #[test]
    fn gust_bounded_and_deterministic() {
        let cfg = WindConfig {
            base: Vec3::zeros(),
            gust_std: 1.0,
            gust_correlation_time: 2.0,
        };
        let mut w1 = WindModel::new(cfg.clone());
        let mut w2 = WindModel::new(cfg);
        let mut r1 = StdRng::seed_from_u64(7);
        let mut r2 = StdRng::seed_from_u64(7);
        for _ in 0..1000 {
            let a = w1.step(0.01, &mut r1);
            let b = w2.step(0.01, &mut r2);
            assert_eq!(a, b);
            assert!(a.norm() < 50.0);
        }
    }
}
