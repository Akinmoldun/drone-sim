use drone_sim::telemetry::{encode_signed, Clock, SystemClock, TelemetryError, TelemetryMessage};
use ed25519_dalek::SigningKey;

fn keypair() -> (SigningKey, ed25519_dalek::VerifyingKey) {
    let sk = SigningKey::from_bytes(&[7u8; 32]);
    let vk = sk.verifying_key();
    (sk, vk)
}

fn make_msg(seq: u64, ts: u64) -> TelemetryMessage {
    TelemetryMessage {
        drone_id: 0,
        seq,
        timestamp_ms: ts,
        position: [1.0, 2.0, 3.0],
        velocity: [0.1, 0.2, 0.3],
        attitude: [1.0, 0.0, 0.0, 0.0],
        signature: [0u8; 64],
    }
}

#[test]
fn clock_skew_real_clock_within_window_accepted() {
    let (sk, vk) = keypair();
    let clock = SystemClock;
    let now = clock.now_ms();
    let mut m = make_msg(1, now);
    let bytes = encode_signed(&mut m, &sk);
    let mut rx = drone_sim::telemetry::Receiver::new(vk);
    assert!(rx.accept(&bytes, clock.now_ms()).is_ok());
}

#[test]
fn clock_skew_real_clock_beyond_window_rejected() {
    let (sk, vk) = keypair();
    let clock = SystemClock;
    let now = clock.now_ms();
    // 10 s in the past: outside the 5 s window
    let mut m = make_msg(2, now.saturating_sub(10_000));
    let bytes = encode_signed(&mut m, &sk);
    let mut rx = drone_sim::telemetry::Receiver::new(vk);
    let res = rx.accept(&bytes, now);
    assert!(matches!(res, Err(TelemetryError::Stale)));
}
