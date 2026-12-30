use crate::telemetry::TelemetryMessage;
use ed25519_dalek::{Signature, Signer, SigningKey, Verifier, VerifyingKey};

#[derive(Debug)]
pub enum TelemetryError {
    Decode,
    Signature,
    Stale,
    Replay,
}

/// Sign the message's unsigned bytes and set signature field, returning encoded bytes.
pub fn sign(message: &mut TelemetryMessage, key: &SigningKey) -> Vec<u8> {
    let bytes = message.unsigned_bytes();
    let sig = key.sign(&bytes);
    message.signature = sig.to_bytes();
    bincode::serialize(message).unwrap_or_default()
}

/// Verify encoded signed bytes against a public key.
pub fn verify(signed_bytes: &[u8], key: &VerifyingKey) -> Result<TelemetryMessage, TelemetryError> {
    let msg: TelemetryMessage =
        bincode::deserialize(signed_bytes).map_err(|_| TelemetryError::Decode)?;
    let unsigned = msg.unsigned_bytes();
    let sig = Signature::from_bytes(&msg.signature);
    key.verify(&unsigned, &sig)
        .map_err(|_| TelemetryError::Signature)?;
    Ok(msg)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ed25519_dalek::SigningKey;

    fn keypair() -> (SigningKey, VerifyingKey) {
        let sk = SigningKey::from_bytes(&[7u8; 32]);
        let vk = sk.verifying_key();
        (sk, vk)
    }

    fn msg(seq: u64) -> TelemetryMessage {
        TelemetryMessage {
            drone_id: 0,
            seq,
            timestamp_ms: 1000,
            position: [0.0; 3],
            velocity: [0.0; 3],
            attitude: [1.0, 0.0, 0.0, 0.0],
            signature: [0u8; 64],
        }
    }

    #[test]
    fn valid_verifies() {
        let (sk, vk) = keypair();
        let mut m = msg(1);
        let bytes = sign(&mut m, &sk);
        let decoded = verify(&bytes, &vk).expect("should verify");
        assert_eq!(decoded.seq, 1);
    }

    #[test]
    fn tampered_fails() {
        let (sk, vk) = keypair();
        let mut m = msg(1);
        let mut bytes = sign(&mut m, &sk);
        // flip a byte in the unsigned data area (first bytes)
        bytes[0] ^= 0xff;
        let res = verify(&bytes, &vk);
        assert!(matches!(
            res,
            Err(TelemetryError::Signature) | Err(TelemetryError::Decode)
        ));
    }

    #[test]
    fn wrong_key_fails() {
        let (sk, _) = keypair();
        let sk2 = SigningKey::from_bytes(&[9u8; 32]);
        let vk2 = sk2.verifying_key();
        let mut m = msg(1);
        let bytes = sign(&mut m, &sk);
        assert!(verify(&bytes, &vk2).is_err());
    }

    #[test]
    fn replay_rejected_by_link() {
        let (sk, vk) = keypair();
        let mut m = msg(1);
        let bytes = sign(&mut m, &sk);
        let mut rx = crate::telemetry::link::Receiver::new(vk);
        let now_ms = 1000;
        assert!(rx.accept(&bytes, now_ms).is_ok());
        // same seq again -> replay
        let res = rx.accept(&bytes, now_ms);
        assert!(matches!(res, Err(TelemetryError::Replay)));
    }

    #[test]
    fn stale_rejected() {
        let (sk, vk) = keypair();
        let mut m = msg(1);
        let bytes = sign(&mut m, &sk);
        let mut rx = crate::telemetry::link::Receiver::new(vk);
        let now_ms = 20_000; // 19 seconds later
        let res = rx.accept(&bytes, now_ms);
        assert!(matches!(res, Err(TelemetryError::Stale)));
    }
}
