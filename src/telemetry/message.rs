use serde::{Deserialize, Serialize};

#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct TelemetryMessage {
    pub seq: u64,
    pub timestamp_ms: u64,
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    pub attitude: [f64; 4],
    #[serde(with = "serde_arrays")]
    pub signature: [u8; 64],
}

impl TelemetryMessage {
    pub fn unsigned_bytes(&self) -> Vec<u8> {
        #[derive(Serialize)]
        struct Unsigned<'a> {
            seq: u64,
            timestamp_ms: u64,
            position: &'a [f64; 3],
            velocity: &'a [f64; 3],
            attitude: &'a [f64; 4],
        }
        let u = Unsigned {
            seq: self.seq,
            timestamp_ms: self.timestamp_ms,
            position: &self.position,
            velocity: &self.velocity,
            attitude: &self.attitude,
        };
        bincode::serialize(&u).unwrap_or_default()
    }
}
