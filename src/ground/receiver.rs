use crate::telemetry::{Receiver as TelemetryReceiver, TelemetryMessage};
use ed25519_dalek::VerifyingKey;
use std::net::UdpSocket;

pub struct GroundReceiver {
    pub socket: UdpSocket,
    pub telemetry: TelemetryReceiver,
}

impl GroundReceiver {
    pub fn bind(port: u16, public_key: VerifyingKey) -> std::io::Result<Self> {
        let socket = UdpSocket::bind(format!("0.0.0.0:{}", port))?;
        socket.set_nonblocking(true)?;
        Ok(Self {
            socket,
            telemetry: TelemetryReceiver::new(public_key),
        })
    }

    pub fn poll(&mut self, now_ms: u64) -> Option<TelemetryMessage> {
        let mut buf = [0u8; 512];
        match self.socket.recv_from(&mut buf) {
            Ok((n, _)) => self.telemetry.accept(&buf[..n], now_ms).ok(),
            Err(_) => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::telemetry::TelemetryMessage;
    use ed25519_dalek::SigningKey;

    #[test]
    fn receiver_decodes_valid() {
        let sk = SigningKey::from_bytes(&[7u8; 32]);
        let vk = sk.verifying_key();
        // bind receiver on port
        let mut rx = GroundReceiver::bind(18901, vk).unwrap();
        // send a message
        let mut msg = TelemetryMessage {
            drone_id: 0,
            seq: 42,
            timestamp_ms: 1000,
            position: [1.0, 2.0, 3.0],
            velocity: [0.0; 3],
            attitude: [1.0, 0.0, 0.0, 0.0],
            signature: [0u8; 64],
        };
        let bytes = crate::telemetry::encode_signed(&mut msg, &sk);
        let sock = UdpSocket::bind("0.0.0.0:0").unwrap();
        sock.send_to(&bytes, "127.0.0.1:18901").unwrap();
        std::thread::sleep(std::time::Duration::from_millis(50));
        let got = rx.poll(1000);
        assert!(got.is_some());
        assert_eq!(got.unwrap().seq, 42);
    }

    #[test]
    fn receiver_rejects_bad_signature() {
        let sk = SigningKey::from_bytes(&[7u8; 32]);
        let vk = sk.verifying_key();
        let mut rx = GroundReceiver::bind(18902, vk).unwrap();
        // send garbage
        let sock = UdpSocket::bind("0.0.0.0:0").unwrap();
        sock.send_to(&[0u8; 100], "127.0.0.1:18902").unwrap();
        std::thread::sleep(std::time::Duration::from_millis(50));
        let got = rx.poll(1000);
        assert!(got.is_none());
    }
}
