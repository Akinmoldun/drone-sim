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
