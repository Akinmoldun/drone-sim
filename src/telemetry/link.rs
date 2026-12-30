use crate::telemetry::{TelemetryError, TelemetryMessage};
use ed25519_dalek::VerifyingKey;

pub struct Receiver {
    pub public_key: VerifyingKey,
    pub last_seq: Option<u64>,
    pub window_ms: u64,
}

impl Receiver {
    pub fn new(public_key: VerifyingKey) -> Self {
        Self {
            public_key,
            last_seq: None,
            window_ms: 5000,
        }
    }

    pub fn accept(
        &mut self,
        signed_bytes: &[u8],
        now_ms: u64,
    ) -> Result<TelemetryMessage, TelemetryError> {
        let msg = crate::telemetry::signing::verify(signed_bytes, &self.public_key)?;
        if (now_ms as i64 - msg.timestamp_ms as i64).unsigned_abs() > self.window_ms {
            return Err(TelemetryError::Stale);
        }
        if let Some(last) = self.last_seq {
            if msg.seq <= last {
                return Err(TelemetryError::Replay);
            }
        }
        self.last_seq = Some(msg.seq);
        Ok(msg)
    }
}

pub fn encode_signed(msg: &mut TelemetryMessage, key: &ed25519_dalek::SigningKey) -> Vec<u8> {
    crate::telemetry::signing::sign(msg, key)
}
