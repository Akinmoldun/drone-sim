use crate::telemetry::TelemetryMessage;
use ed25519_dalek::{Signature, Signer, SigningKey, Verifier, VerifyingKey};

#[derive(Debug)]
pub enum TelemetryError {
    Decode,
    Signature,
    Stale,
    Replay,
}

pub fn sign(message: &mut TelemetryMessage, key: &SigningKey) -> Vec<u8> {
    let bytes = message.unsigned_bytes();
    let sig = key.sign(&bytes);
    message.signature = sig.to_bytes();
    bincode::serialize(message).unwrap_or_default()
}

pub fn verify(signed_bytes: &[u8], key: &VerifyingKey) -> Result<TelemetryMessage, TelemetryError> {
    let msg: TelemetryMessage =
        bincode::deserialize(signed_bytes).map_err(|_| TelemetryError::Decode)?;
    let unsigned = msg.unsigned_bytes();
    let sig = Signature::from_bytes(&msg.signature);
    key.verify(&unsigned, &sig)
        .map_err(|_| TelemetryError::Signature)?;
    Ok(msg)
}
