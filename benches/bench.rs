use criterion::{criterion_group, criterion_main, Criterion};
use drone_sim::math::Vec3;
use drone_sim::physics::{step, ControlInput, DroneConfig, DroneState};
use drone_sim::telemetry::{encode_signed, TelemetryMessage};
use ed25519_dalek::SigningKey;

fn bench_physics(c: &mut Criterion) {
    let cfg = DroneConfig::default();
    let state = DroneState::new();
    let input = ControlInput {
        thrust: 0.5,
        torque: Vec3::zeros(),
    };
    c.bench_function("physics_step", |b| {
        b.iter(|| step(&state, &input, &cfg, 0.01))
    });
}

fn bench_sign(c: &mut Criterion) {
    let sk = SigningKey::from_bytes(&[7u8; 32]);
    let mut msg = TelemetryMessage {
        drone_id: 0,
        seq: 1,
        timestamp_ms: 1000,
        position: [0.0; 3],
        velocity: [0.0; 3],
        attitude: [1.0, 0.0, 0.0, 0.0],
        signature: [0u8; 64],
    };
    c.bench_function("sign_verify", |b| {
        b.iter(|| {
            let bytes = encode_signed(&mut msg, &sk);
            bytes
        })
    });
}

criterion_group!(benches, bench_physics, bench_sign);
criterion_main!(benches);
