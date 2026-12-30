use crate::math::Vec3;
use crate::physics::DroneState;
use crate::sensors::{GpsReading, ImuReading};
use rand::rngs::StdRng;
use rand::SeedableRng;
use std::fs::File;
use std::io::{BufRead, BufReader, Write};
use std::net::UdpSocket;

/// Source of IMU samples. Returns `None` when no data is available, so a
/// dead sensor is not mistaken for a valid zero reading.
pub trait ImuSource {
    fn read(&mut self) -> Option<ImuReading>;
}

/// Source of GPS samples. Returns `None` when no data is available.
pub trait GpsSource {
    fn read(&mut self) -> Option<GpsReading>;
}

/// Sink for actuator commands (thrust 0..1, torque in body frame).
pub trait ActuatorSink {
    fn write(&mut self, thrust: f32, torque: Vec3);
}

// ---------- Simulator implementations ----------

pub struct SimImuSource {
    pub state: DroneState,
    pub cfg: crate::sensors::ImuConfig,
    pub dt: f64,
    pub t: f64,
    pub rng: StdRng,
}

impl SimImuSource {
    pub fn new(state: DroneState, cfg: crate::sensors::ImuConfig, seed: u64) -> Self {
        Self {
            state,
            cfg: cfg.clone(),
            dt: 1.0 / cfg.rate_hz,
            t: 0.0,
            rng: StdRng::seed_from_u64(seed),
        }
    }
}

impl ImuSource for SimImuSource {
    fn read(&mut self) -> Option<ImuReading> {
        let r = crate::sensors::read_imu(&self.state, &self.cfg, &mut self.rng, self.t);
        self.t += self.dt;
        Some(r)
    }
}

pub struct SimGpsSource {
    pub state: DroneState,
    pub cfg: crate::sensors::GpsConfig,
    pub dt: f64,
    pub t: f64,
    pub rng: StdRng,
}

impl SimGpsSource {
    pub fn new(state: DroneState, cfg: crate::sensors::GpsConfig, seed: u64) -> Self {
        Self {
            state,
            cfg: cfg.clone(),
            dt: 1.0 / cfg.rate_hz,
            t: 0.0,
            rng: StdRng::seed_from_u64(seed),
        }
    }
}

impl GpsSource for SimGpsSource {
    fn read(&mut self) -> Option<GpsReading> {
        let r = crate::sensors::read_gps(&self.state, &self.cfg, &mut self.rng, self.t);
        self.t += self.dt;
        Some(r)
    }
}

pub struct SimActuatorSink {
    pub last_thrust: f32,
    pub last_torque: Vec3,
}

impl Default for SimActuatorSink {
    fn default() -> Self {
        Self {
            last_thrust: 0.0,
            last_torque: Vec3::zeros(),
        }
    }
}

impl ActuatorSink for SimActuatorSink {
    fn write(&mut self, thrust: f32, torque: Vec3) {
        self.last_thrust = thrust;
        self.last_torque = torque;
    }
}

// ---------- Serial stub ----------

#[derive(Clone, Debug)]
enum SerialSource {
    File {
        readings: Vec<ImuReading>,
        idx: usize,
    },
    Socket,
}

pub struct SerialImu {
    source: SerialSource,
    socket: Option<UdpSocket>,
}

impl SerialImu {
    pub fn from_readings(readings: Vec<ImuReading>) -> Self {
        Self {
            source: SerialSource::File { readings, idx: 0 },
            socket: None,
        }
    }

    pub fn from_file(path: &str) -> std::io::Result<Self> {
        let f = File::open(path)?;
        let reader = BufReader::new(f);
        let mut readings = Vec::new();
        for line in reader.lines() {
            let line = match line {
                Ok(l) => l,
                Err(_) => continue,
            };
            let parts: Vec<&str> = line.split_whitespace().collect();
            if parts.len() < 7 {
                continue;
            }
            let parse = |i: usize| parts[i].parse::<f64>().ok();
            let (Some(gx), Some(gy), Some(gz), Some(ax), Some(ay), Some(az), Some(ts)) = (
                parse(0),
                parse(1),
                parse(2),
                parse(3),
                parse(4),
                parse(5),
                parse(6),
            ) else {
                continue;
            };
            readings.push(ImuReading {
                gyro: Vec3::new(gx, gy, gz),
                accel: Vec3::new(ax, ay, az),
                timestamp: ts,
            });
        }
        Ok(Self {
            source: SerialSource::File { readings, idx: 0 },
            socket: None,
        })
    }

    pub fn from_socket(socket: UdpSocket) -> Self {
        let _ = socket.set_nonblocking(true);
        Self {
            source: SerialSource::Socket,
            socket: Some(socket),
        }
    }
}

impl ImuSource for SerialImu {
    fn read(&mut self) -> Option<ImuReading> {
        match &mut self.source {
            SerialSource::File { readings, idx } => {
                if *idx < readings.len() {
                    let r = readings[*idx].clone();
                    *idx += 1;
                    Some(r)
                } else {
                    None
                }
            }
            SerialSource::Socket => {
                if let Some(sock) = &self.socket {
                    let mut buf = [0u8; 256];
                    if let Ok((n, 