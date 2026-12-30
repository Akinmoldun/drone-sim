use drone_sim::control::PidController;
use drone_sim::math::quat::quat_from_axis_angle;
use drone_sim::math::vec3::vec3;
use drone_sim::telemetry::{encode_signed, TelemetryMessage};
use ed25519_dalek::SigningKey;
use proptest::prelude::*;

proptest! {
    #[test]
    fn quat_normalized_unit(x in -10.0f64..10.0, y in -10.0f64..10.0, z in -10.0f64..10.0, a in -std::f64::consts::PI..std::f64::consts::PI) {
        let v = vec3(x,y,z);
        if v.norm() < 1e-9 { return Ok(()); }
        let q = quat_from_axis_angle(v, a);
        let n = q.norm();
        prop_assert!((n - 1.0).abs() < 1e-9);
    }

    #[test]
    fn pid_output_within_limits(e in -100.0f64..100.0) {
        let mut pid = PidController::new(2.0, 0.5, 0.1, -1.0, 1.0);
        let out = pid.update(e, 0.01);
        prop_assert!(out >= -1.0 - 1e-9 && out <= 1.0 + 1e-9);
    }

    #[test]
    fn telemetry_roundtrip(seq in 0u64..1000) {
        let sk = SigningKey::from_bytes(&[7u8; 32]);
        let vk = sk.verifying_key();
        let mut msg = TelemetryMessage {
            drone_id: 0,
            seq,
            timestamp_ms: 1000,
            position: [1.0,2.0,3.0],
            velocity: [0.0;3],
            attitude: [1.0,0.0,0.0,0.0],
            signature: [0u8;64],
        };
        let bytes = encode_signed(&mut msg, &sk);
        let decoded = drone_sim::telemetry::signing::verify(&bytes, &vk).unwrap();
        prop_assert_eq!(decoded.seq, seq);
    }
}
