use drone_sim::control::{FlightController, Setpoint};
use drone_sim::fusion::ComplementaryFusionEngine;
use drone_sim::fusion::FusionEngine;
use drone_sim::ground::GroundReceiver;
use drone_sim::math::Vec3;
use drone_sim::physics::{step, DroneConfig, DroneState};
use drone_sim::sensors::{read_gps, read_imu, GpsConfig, ImuConfig};
use drone_sim::telemetry::{encode_signed, TelemetryError, TelemetryMessage};
use drone_sim::FusionEngine;
use ed25519_dalek::SigningKey;
use rand::rngs::StdRng;
use rand::SeedableRng;
use std::net::UdpSocket;

fn keypair() -> (SigningKey, ed25519_dalek::VerifyingKey) {
    let sk = SigningKey::from_bytes(&[7u8; 32]);
    let vk = sk.verifying_key();
    (sk, vk)
}

fn msg(seq: u64) -> TelemetryMessage {
    TelemetryMessage {
        drone_id: 0,
        seq,
        timestamp_ms: 1000,
        position: [1.0, 2.0, 3.0],
        velocity: [0.1, 0.2, 0.3],
        attitude: [1.0, 0.0, 0.0, 0.0],
        signature: [0u8; 64],
    }
}

#[test]
fn message_loss_no_stall_and_seq_gaps_tolerated() {
    let (sk, vk) = keypair();
    let mut rx = drone_sim::telemetry::Receiver::new(vk);
    let mut accepted = 0u64;
    let mut last_accepted = 0u64;
    for seq in 1u64..=100 {
        if seq % 10 == 0 {
            continue; // 10% dropped
        }
        let mut m = msg(seq);
        let bytes = encode_signed(&mut m, &sk);
        if rx.accept(&bytes, 1000).is_ok() {
            accepted += 1;
            last_accepted = seq;
        }
    }
    assert_eq!(accepted, 90);
    assert_eq!(last_accepted, 99);
}

#[test]
fn ground_receiver_message_loss_udp() {
    let (sk, vk) = keypair();
    let mut rx = GroundReceiver::bind(18971, vk).unwrap();
    let sock = UdpSocket::bind("0.0.0.0:0").unwrap();
    for seq in 1u64..=100 {
        if seq % 10 == 0 {
            continue;
        }
        let mut m = msg(seq);
        let bytes = encode_signed(&mut m, &sk);
        let _ = sock.send_to(&bytes, "127.0.0.1:18971");
    }
    // poll until no more packets arrive for a short quiet period
    let mut accepted = 0u64;
    let mut last = 0u64;
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(2);
    let mut idle = 0u32;
    while std::time::Instant::now() < deadline && idle < 50 {
        if let Some(m) = rx.poll(1000) {
            accepted += 1;
            last = m.seq;
            idle = 0;
        } else {
            idle += 1;
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    }
    assert_eq!(accepted, 90, "accepted={}", accepted);
    assert_eq!(last, 99);
    let _ = last;
}

#[test]
fn tamper_header_byte_fails() {
    let (sk, vk) = keypair();
    let mut m = msg(1);
    let mut bytes = encode_signed(&mut m, &sk);
    bytes[0] ^= 0xff; // seq region
    let res = drone_sim::telemetry::signing::verify(&bytes, &vk);
    assert!(res.is_err());
}

#[test]
fn tamper_payload_byte_fails() {
    let (sk, vk) = keypair();
    let mut m = msg(1);
    let bytes = encode_signed(&mut m, &sk);
    let mut bytes = bytes;
    let idx = bytes.len() / 2;
    // ensure outside signature field (trailing 64)
    assert!(idx < bytes.len() - 64);
    bytes[idx] ^= 0xff;
    let res = drone_sim::telemetry::signing::verify(&bytes, &vk);
    assert!(res.is_err());
}

#[test]
fn tamper_byte_before_signature_fails() {
    let (sk, vk) = keypair();
    let mut m = msg(1);
    let bytes = encode_signed(&mut m, &sk);
    let mut bytes = bytes;
    let idx = bytes.len() - 65; // last byte before signature
    bytes[idx] ^= 0xff;
    let res = drone_sim::telemetry::signing::verify(&bytes, &vk);
    assert!(res.is_err());
}

#[test]
fn replay_same_bytes_twice_rejected() {
    let (sk, vk) = keypair();
    let mut m = msg(1);
    let bytes = encode_signed(&mut m, &sk);
    let mut rx = drone_sim::telemetry::Receiver::new(vk);
    assert!(rx.accept(&bytes, 1000).is_ok());
    let res = rx.accept(&bytes, 1000);
    assert!(matches!(res, Err(TelemetryError::Replay)));
}

#[test]
fn signature_boundary_unsigned_equals_full_minus_64() {
    let (sk, vk) = keypair();
    let mut m = msg(1);
    let bytes = encode_signed(&mut m, &sk);
    // bytes signed are exactly bytes minus trailing 64
    let unsigned = m.unsigned_bytes();
    assert_eq!(unsigned, bytes[..bytes.len() - 64]);
    // re-encoding after decode gives identical bytes
    let decoded = drone_sim::telemetry::signing::verify(&bytes, &vk).unwrap();
    let reencoded = bincode::serialize(&decoded).unwrap();
    assert_eq!(reencoded, bytes);
}

#[test]
fn gps_spike_does_not_jump_estimate() {
    let mut fe = ComplementaryFusionEngine::new();
    let mut rng = StdRng::seed_from_u64(1);
    let icfg = ImuConfig::default();
    let gcfg = GpsConfig::default();
    let state = DroneState::new();
    for i in 0..5 {
        let imu = read_imu(&state, &icfg, &mut rng, i as f64 * 0.01);
        fe.process_imu(&imu, 0.01);
        fe.predict(0.01);
    }
    let gps = read_gps(&state, &gcfg, &mut rng, 0.05);
    fe.process_gps(&gps);
    let before = fe.state().position;
    let mut spike = read_gps(&state, &gcfg, &mut rng, 0.06);
    spike.position = Vec3::new(999.0, 999.0, 999.0);
    fe.process_gps(&spike);
    let after = fe.state().position;
    assert!((after - before).norm() < 10.0);
}

#[test]
fn gps_dropout_no_panic_bounded() {
    let mut fe = ComplementaryFusionEngine::new();
    let mut rng = StdRng::seed_from_u64(2);
    let icfg = ImuConfig::default();
    let gcfg = GpsConfig::default();
    let state = DroneState::new();
    let gps = read_gps(&state, &gcfg, &mut rng, 0.0);
    fe.process_gps(&gps);
    for i in 0..500 {
        let imu = read_imu(&state, &icfg, &mut rng, i as f64 * 0.01);
        fe.process_imu(&imu, 0.01);
        fe.predict(0.01);
    }
    let s = fe.state();
    assert!(s.position.x.is_finite() && s.position.y.is_finite() && s.position.z.is_finite());
    assert!(s.position.norm() < 1e4);
}

#[test]
fn imu_bias_causes_attitude_drift() {
    let mut ekf = AttitudeComplementaryFilter::new();
    let mut rng = StdRng::seed_from_u64(3);
    let cfg = ImuConfig {
        gyro_noise_std: 0.0,
        accel_noise_std: 0.0,
        rate_hz: 100.0,
    };
    let state = DroneState::new();
    for i in 0..200 {
        let mut r = read_imu(&state, &cfg, &mut rng, i as f64 * 0.01);
        r.gyro = r.gyro + Vec3::new(0.0, 0.0, 0.5); // constant gyro bias (yaw)
        ekf.update(&r, 0.01);
    }
    let q = ekf.attitude.quaternion();
    // angle magnitude from identity (yaw)
    let angle = 2.0 * q.w.clamp(-1.0, 1.0).acos();
    // complementary filter does not estimate bias, so drift accumulates
    assert!(angle > 0.1, "angle={}", angle);
}

#[test]
fn attitude_complementary_does_not_estimate_gyro_bias() {
    // documents known limitation: gyro_bias field stays zero
    let mut ekf = AttitudeComplementaryFilter::new();
    let mut rng = StdRng::seed_from_u64(4);
    let cfg = ImuConfig {
        gyro_noise_std: 0.0,
        accel_noise_std: 0.0,
        rate_hz: 100.0,
    };
    let state = DroneState::new();
    for i in 0..50 {
        let mut r = read_imu(&state, &cfg, &mut rng, i as f64 * 0.01);
        r.gyro = r.gyro + Vec3::new(0.0, 0.0, 0.5);
        ekf.update(&r, 0.01);
    }
    assert_eq!(ekf.gyro_bias, Vec3::zeros());
}
