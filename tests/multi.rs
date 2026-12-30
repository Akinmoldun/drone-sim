use drone_sim::control::{FlightController, Setpoint};
use drone_sim::fusion::{ComplementaryFusionEngine, FusionEngine};
use drone_sim::math::Vec3;
use drone_sim::physics::{step, step_with_wind, ControlInput, DroneConfig, DroneState};
use drone_sim::sensors::{read_gps, read_imu, GpsConfig, ImuConfig};
use rand::rngs::StdRng;
use rand::SeedableRng;

#[test]
fn two_drones_follow_distinct_setpoints() {
    let cfg = DroneConfig::default();
    let icfg = ImuConfig::default();
    let gcfg = GpsConfig::default();
    let dt = 0.01;
    let n = 400usize;

    let mut drones: Vec<(
        DroneState,
        FlightController,
        ComplementaryFusionEngine,
        StdRng,
    )> = (0..2)
        .map(|i| {
            (
                DroneState::new(),
                FlightController::new(cfg.clone()),
                ComplementaryFusionEngine::new(),
                StdRng::seed_from_u64(100 + i as u64),
            )
        })
        .collect();

    let mut positions: Vec<Vec<Vec3>> = vec![Vec::new(); 2];
    let mut min_dist = f64::INFINITY;
    for step_i in 0..n {
        let t = step_i as f64 * dt;
        for d in 0..2usize {
            let offset_y = d as f64 * 2.0;
            let (state, fc, fe, rng) = &mut drones[d];
            let imu = read_imu(state, &icfg, rng, t);
            fe.process_imu(&imu, dt);
            fe.predict(dt);
            if step_i % 20 == 0 {
                let gps = read_gps(state, &gcfg, rng, t);
                fe.process_gps(&gps);
            }
            let sp = Setpoint {
                position: Vec3::new(0.0, offset_y, 0.0),
                velocity: Vec3::zeros(),
                yaw: 0.0,
            };
            let fused = fe.state();
            let input = fc.update(&fused, &sp, dt);
            *state = step(state, &input, &cfg, dt);
            positions[d].push(state.position);
        }
        if step_i >= 100 {
            let d0 = positions[0].last().unwrap();
            let d1 = positions[1].last().unwrap();
            min_dist = min_dist.min((d0 - d1).norm());
        }
    }
    // The two drones stay separated throughout and end at distinct positions.
    let p0 = positions[0].last().unwrap();
    let p1 = positions[1].last().unwrap();
    assert!(min_dist > 0.5, "min_dist={}", min_dist);
    assert!((p0 - p1).norm() > 0.5, "p0={:?} p1={:?}", p0, p1);
}

#[test]
fn multi_drone_telemetry_ports_distinct() {
    // Smoke: two ground receivers on distinct ports do not interfere.
    use drone_sim::ground::GroundReceiver;
    use drone_sim::telemetry::{encode_signed, TelemetryMessage};
    use ed25519_dalek::SigningKey;
    let sk = SigningKey::from_bytes(&[7u8; 32]);
    let vk = sk.verifying_key();
    let mut r0 = GroundReceiver::bind(19811, vk).unwrap();
    let mut r1 = GroundReceiver::bind(19812, vk).unwrap();
    let sock = std::net::UdpSocket::bind("0.0.0.0:0").unwrap();
    for (port, seq) in [(19811u16, 1u64), (19812, 2)] {
        let mut m = TelemetryMessage {
            drone_id: 0,
            seq,
            timestamp_ms: 1000,
            position: [0.0; 3],
            velocity: [0.0; 3],
            attitude: [1.0, 0.0, 0.0, 0.0],
            signature: [0u8; 64],
        };
        let bytes = encode_signed(&mut m, &sk);
        sock.send_to(&bytes, format!("127.0.0.1:{}", port)).unwrap();
    }
    std::thread::sleep(std::time::Duration::from_millis(50));
    assert!(r0.poll(1000).is_some());
    assert!(r1.poll(1000).is_some());
}

#[test]
fn wind_changes_trajectory_and_zero_wind_holds() {
    let cfg = DroneConfig::default();
    let input = ControlInput {
        thrust: cfg.mass * cfg.g / cfg.max_thrust,
        torque: Vec3::zeros(),
    };
    let s0 = DroneState::new();
    let s_no = step(&s0, &input, &cfg, 0.1);
    let s_wind = step_with_wind(&s0, &input, &cfg, &Vec3::new(5.0, 0.0, 0.0), 0.1);
    assert!((s_no.position - s_wind.position).norm() > 1e-6);
    // zero wind equals plain step
    let s_zero = step_with_wind(&s0, &input, &cfg, &Vec3::zeros(), 0.1);
    assert!((s_no.position - s_zero.position).norm() < 1e-12);
}
