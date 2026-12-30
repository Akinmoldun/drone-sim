use crate::math::Vec3;
use nalgebra::{Matrix6, Vector6};

pub struct KalmanFilter {
    pub x: Vector6<f64>, // [px,py,pz,vx,vy,vz]
    pub p: Matrix6<f64>,
    pub q: Matrix6<f64>,   // process noise
    pub outlier_gate: f64, // reject GPS updates whose position residual exceeds this (meters)
}

impl KalmanFilter {
    pub fn new(initial: &Vector6<f64>) -> Self {
        let p = Matrix6::identity() * 10.0;
        // small velocity uncertainty? keep
        let q = Matrix6::identity() * 0.01;
        Self {
            x: *initial,
            p,
            q,
            outlier_gate: 50.0,
        }
    }

    pub fn predict(&mut self, dt: f64) {
        // F
        let mut f = Matrix6::identity();
        for i in 0..3 {
            f[(i, i + 3)] = dt;
        }
        self.x = f * self.x;
        self.p = f * self.p * f.transpose() + self.q;
    }

    pub fn update_gps(&mut self, pos: Vec3, vel: Vec3, pos_std: f64, vel_std: f64) {
        // measurement z = [pos, vel]
        let mut z = Vector6::zeros();
        z[0] = pos.x;
        z[1] = pos.y;
        z[2] = pos.z;
        z[3] = vel.x;
        z[4] = vel.y;
        z[5] = vel.z;

        let h = Matrix6::identity();
        let mut r = Matrix6::zeros();
        for i in 0..3 {
            r[(i, i)] = pos_std * pos_std;
            r[(i + 3, i + 3)] = vel_std * vel_std;
        }

        let y = z - h * self.x;
        // outlier gate on position residual
        let pos_residual = (y[0] * y[0] + y[1] * y[1] + y[2] * y[2]).sqrt();
        if pos_residual > self.outlier_gate {
            return;
        }
        let s = h * self.p * h.transpose() + r;
        let s_inv = s.try_inverse().unwrap_or_else(Matrix6::identity);
        let k = self.p * h.transpose() * s_inv;
        self.x += k * y;
        let i = Matrix6::identity();
        self.p = (i - k * h) * self.p;
    }

    pub fn position(&self) -> Vec3 {
        Vec3::new(self.x[0], self.x[1], self.x[2])
    }
    pub fn velocity(&self) -> Vec3 {
        Vec3::new(self.x[3], self.x[4], self.x[5])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    #[test]
    fn perfect_sensors() {
        let true_pos = Vec3::new(1.0, 2.0, 3.0);
        let true_vel = Vec3::new(0.5, -0.2, 0.1);
        let mut x0 = Vector6::zeros();
        x0[0] = true_pos.x;
        x0[1] = true_pos.y;
        x0[2] = true_pos.z;
        x0[3] = true_vel.x;
        x0[4] = true_vel.y;
        x0[5] = true_vel.z;
        let mut kf = KalmanFilter::new(&x0);
        // predict then update with same
        kf.predict(0.01);
        kf.update_gps(true_pos, true_vel, 1e-9, 1e-9);
        assert!((kf.position() - true_pos).norm() < 1e-3);
    }

    #[test]
    fn outlier_gate_applies_small_innovation() {
        // A residual inside the gate (3 sigma ~= 9 m, gate 50 m) must be applied.
        let mut kf = KalmanFilter::new(&nalgebra::Vector6::zeros());
        let p_before = kf.p.trace();
        kf.update_gps(Vec3::new(9.0, 0.0, 0.0), Vec3::zeros(), 3.0, 0.1);
        assert!(
            kf.position().x > 1.0,
            "small innovation should move estimate, got {}",
            kf.position().x
        );
        assert!(
            kf.p.trace() < p_before,
            "covariance should shrink after accepted update"
        );
    }

    #[test]
    fn outlier_gate_rejects_large_innovation() {
        // A residual outside the gate (20 sigma ~= 60 m > 50 m) must be rejected:
        // state and covariance stay unchanged.
        let mut kf = KalmanFilter::new(&nalgebra::Vector6::zeros());
        let p_before = kf.p.clone();
        let x_before = kf.x.clone();
        kf.update_gps(Vec3::new(60.0, 0.0, 0.0), Vec3::zeros(), 3.0, 0.1);
        assert!(
            (kf.x - x_before).norm() < 1e-12,
            "state changed on rejected update"
        );
        let diff: f64 = (kf.p - p_before).iter().map(|v| v.abs()).sum();
        assert!(diff < 1e-12, "covariance changed on rejected update");
    }

    #[test]
    fn covariance_decreases() {
        let x0 = Vector6::zeros();
        let mut kf = KalmanFilter::new(&x0);
        let p_before = kf.p.trace();
        kf.update_gps(Vec3::zeros(), Vec3::zeros(), 1.0, 0.1);
        let p_after = kf.p.trace();
        assert!(p_after < p_before);
    }

    #[test]
    fn no_diverge_1000() {
        let x0 = Vector6::zeros();
        let mut kf = KalmanFilter::new(&x0);
        let rng_state = 0u64;
        for i in 0..1000 {
            kf.predict(0.01);
            // gps update every 10 steps (0.1s at 100hz? actually 10 steps = 0.1s)
            if i % 10 == 0 {
                kf.update_gps(Vec3::zeros(), Vec3::zeros(), 3.0, 0.1);
            }
            assert!(kf.x.iter().all(|v| v.is_finite()));
            let _ = rng_state;
        }
    }
}
