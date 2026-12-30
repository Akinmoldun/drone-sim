use drone_sim::control::{FlightController, Setpoint};
use drone_sim::fusion::ComplementaryFusionEngine;
use drone_sim::hardware::SerialImu;
use drone_sim::math::Vec3;
use drone_sim::physics::{step, DroneConfig, DroneState};
use drone_sim::sensors::{read_gps, read_imu, GpsConfig, ImuConfig};
use drone_sim::FusionEngine;
use drone_sim::ImuSource;
use rand::rngs::StdRng;
use rand::SeedableRng;

#[test]
fn serial_imu_replay_matches_original() {
    let cfg = DroneConfig::default();
    let icfg = ImuConfig::default();
    let gcfg = GpsConfig::default();
    let dt = 0.01;
    let n = 200usize;

    let mut rng = StdRng::seed_from_u64(7);
    let mut state = DroneState::new();
    let mut fc = FlightController::new(cfg.clone());
    let mut fe = ComplementaryFusionEngine::new();

    let mut imu_readings = Vec::new();
    let mut gps_readings = Vec::new();
    let mut orig_fused = Vec::new();
    let mut orig_inputs = Vec::new();

    for i in 0..n {
        let t = i as f64 * dt;
        let imu = read_imu(&state, &icfg, &mut rng, t);
        fe.process_imu(&imu, dt);
        fe.predict(dt);
        if i % 20 == 0 {
            let gps = read_gps(&state, &gcfg, &mut rng, t);
            fe.process_gps(&gps);
            gps_readings.push(gps);
        }
        imu_readings.push(imu);
        let sp = Setpoint {
            position: Vec3::zeros(),
            velocity: Vec3::zeros(),
            yaw: 0.0,
        };
        let input = fc.update(&state, &sp, dt);
        orig_inputs.push(input.clone());
        orig_fused.push(fe.state().position);
        state = step(&state, &input, &cfg, dt);
    }

    // Replay through SerialImu (file round-trip).
    let path = std::env::temp_dir().join("replay_imu.txt");
    {
        use std::io::Write;
        let mut f = std::fs::File::create(&path).unwrap();
        for r in &imu_readings {
            writeln!(
                f,
                "{} {} {} {} {} {} {}",
                r.gyro.x, r.gyro.y, r.gyro.z, r.accel.x, r.accel.y, r.accel.z, r.timestamp
            )
            .unwrap();
        }
    }
    let mut serial_imu = SerialImu::from_file(path.to_str().unwrap()).unwrap();

    let mut fe2 = ComplementaryFusionEngine::new();
    let mut fc2 = FlightController::new(cfg.clone());
    let mut state2 = DroneState::new();
    let mut gps_idx = 0usize;
    for i in 0..n {
        let imu = serial_imu.read().unwrap();
        fe2.process_imu(&imu, dt);
        fe2.predict(dt);
        if i % 20 == 0 {
            fe2.process_gps(&gps_readings[gps_idx]);
            gps_idx += 1;
        }
        let sp = Setpoint {
            position: Vec3::zeros(),
            velocity: Vec3::zeros(),
            yaw: 0.0,
        };
        let input2 = fc2.update(&state2, &sp, dt);
        assert!(
            (input2.thrust - orig_inputs[i].thrust).abs() < 1e-9,
            "thrust mismatch at step {}",
            i
        );
        assert!(
            (input2.torque - orig_inputs[i].torque).norm() < 1e-9,
            "torque mismatch at step {}",
            i
        );
        let fp2 = fe2.state().position;
        assert!(
            (fp2 - orig_fused[i]).norm() < 1e-9,
            "fused pos mismatch at step {}",
            i
        );
        state2 = step(&state2, &input2, &cfg, dt);
    }
}
