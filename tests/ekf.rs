use drone_sim::control::{FlightController, Setpoint};
use drone_sim::fusion::{
    AttitudeComplementaryFilter, AttitudeEkf, ComplementaryFusionEngine, EkfFusionEngine,
    FusionEngine,
};
use drone_sim::math::Vec3;
use drone_sim::physics::{step, DroneConfig, DroneState};
use drone_sim::sensors::{read_gps, read_imu, GpsConfig, ImuConfig};
use rand::rngs::StdRng;
use rand::SeedableRng;

/// The attitude EKF estimates a constant roll-rate bias and holds attitude near level.
#[test]
fn ekf_estimates_gyro_bias() {
    let bias = Vec3::new(0.05, 0.0, 0.0);
    let dt = 0.01;
    let mut ekf = AttitudeEkf::new();
    for i in 0..2000 {
        let r = drone_sim::sensors::ImuReading {
            gyro: bias,
            accel: Vec3::new(0.0, 0.0, 9.81),
            timestamp: i as f64 * dt,
        };
        ekf.update(&r, dt);
    }
    assert!(
        (ekf.gyro_bias.x - bias.x).abs() < 0.01,
        "bias={:?}",
        ekf.gyro_bias
    );
    let up = ekf.attitude.inverse().transform_vector(&Vec3::z());
    assert!(up.x.abs() < 0.05, "up={:?}", up);
}

/// Yaw bias is unobservable from gravity, so the complementary filter documents drift.
#[test]
fn complementary_drifts_under_yaw_bias() {
    let mut comp = AttitudeComplementaryFilter::new();
    let dt = 0.01;
    for i in 0..200 {
        let r = drone_sim::sensors::ImuReading {
            gyro: Vec3::new(0.0, 0.0, 0.5),
            accel: Vec3::new(0.0, 0.0, 9.81),
            timestamp: i as f64 * dt,
        };
        comp.update(&r, dt);
    }
    let q = comp.attitude.quaternion();
    let angle = 2.0 * q.w.clamp(-1.0, 1.0).acos().abs();
    assert!(angle > 0.1, "angle={}", angle);
}

/// Both engines implement the same trait and can be swapped behind it.
#[test]
fn both_engines_run_behind_the_trait() {
    let cfg = ImuConfig::default();
    let gcfg = GpsConfig::default();
    let state = DroneState::new();
    let engines: Vec<Box<dyn FusionEngine>> = vec![
        Box::new(ComplementaryFusionEngine::new()),
        Box::new(EkfFusionEngine::new()),
    ];
    for mut fe in engines {
        let mut rng = StdRng::seed_from_u64(12);
        for i in 0..100 {
            let imu = read_imu(&state, &cfg, &mut rng, i as f64 * 0.01);
            fe.process_imu(&imu, 0.01);
            fe.predict(0.01);
            if i % 20 == 0 {
                let gps = drone_sim::sensors::read_gps(&state, &gcfg, &mut rng, i as f64 * 0.01);
                fe.process_gps(&gps);
            }
        }
        let s = fe.state();
        assert!(s.position.x.is_finite() && s.attitude.quaternion().w.is_finite());
    }
}

/// Replay contract still holds with the EKF engine.
#[test]
fn ekf_engine_handles_gps_spike_and_dropout() {
    let mut fe = EkfFusionEngine::new();
    let mut rng = StdRng::seed_from_u64(13);
    let cfg = ImuConfig::default();
    let gcfg = GpsConfig::default();
    let state = DroneState::new();
    for i in 0..100 {
        let imu = read_imu(&state, &cfg, &mut rng, i as f64 * 0.01);
        fe.process_imu(&imu, 0.01);
        fe.predict(0.01);
        if i == 50 {
            let mut spike = drone_sim::sensors::read_gps(&state, &gcfg, &mut rng, 0.5);
            spike.position = Vec3::new(999.0, 999.0, 999.0);
            fe.process_gps(&spike);
        }
    }
    let s = fe.state();
    assert!(s.position.norm() < 10.0, "pos={:?}", s.position);
}

/// Closed-loop hover: the EKF backend must keep tracking error small.
/// This fails if accelerometer corrections are allowed to corrupt yaw.
#[test]
fn ekf_closed_loop_hover_tracking_error_bounded() {
    let cfg = DroneConfig::default();
    let icfg = ImuConfig::default();
    let gcfg = GpsConfig::default();
    let dt = 0.01;
    let n = 6000usize;

    let mut state = DroneState::new();
    let mut fc = FlightController::new(cfg.clone());
    let mut fe = EkfFusionEngine::new();
    let mut rng = rand::rngs::StdRng::seed_from_u64(7);

    let mut sq_err = 0.0;
    let mut count = 0usize;
    for i in 0..n {
        let t = i as f64 * dt;
        let imu = read_imu(&state, &icfg, &mut rng, t);
        fe.process_imu(&imu, dt);
        fe.predict(dt);
        if i % 20 == 0 {
            let gps = read_gps(&state, &gcfg, &mut rng, t);
            fe.process_gps(&gps);
        }
        let sp = Setpoint {
            position: Vec3::zeros(),
            velocity: Vec3::zeros(),
            yaw: 0.0,
        };
        let fused = fe.state();
        let input = fc.update(&fused, &sp, dt);
        state = step(&state, &input, &cfg, dt);
        if t >= 10.0 {
            let err = (state.position - sp.position).norm();
            sq_err += err * err;
            count += 1;
        }
    }
    let rms = (sq_err / count as f64).sqrt();
    assert!(rms < 2.0, "rms={}", rms);
}
