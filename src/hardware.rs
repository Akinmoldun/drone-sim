use crate::math::Vec3;
use crate::physics::DroneState;
use crate::sensors::{GpsReading, ImuReading};
use rand::rngs::StdRng;
use rand::SeedableRng;
use std::fs::File;
use std::io::{BufRead, BufReader};
use std::net::UdpSocket;

/// Source of IMU samples.
pub trait ImuSource {
    fn read(&mut self) -> ImuReading;
}

/// Source of GPS samples.
pub trait GpsSource {
    fn read(&mut self) -> GpsReading;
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
    fn read(&mut self) -> ImuReading {
        let r = crate::sensors::read_imu(&self.state, &self.cfg, &mut self.rng, self.t);
        self.t += self.dt;
        r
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
    fn read(&mut self) -> GpsReading {
        let r = crate::sensors::read_gps(&self.state, &self.cfg, &mut self.rng, self.t);
        self.t += self.dt;
        r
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
    fn read(&mut self) -> ImuReading {
        match &mut self.source {
            SerialSource::File { readings, idx } => {
                if *idx < readings.len() {
                    let r = readings[*idx].clone();
                    *idx += 1;
                    r
                } else {
                    ImuReading {
                        gyro: Vec3::zeros(),
                        accel: Vec3::zeros(),
                        timestamp: 0.0,
                    }
                }
            }
            SerialSource::Socket => {
                if let Some(sock) = &self.socket {
                    let mut buf = [0u8; 256];
                    if let Ok((n, _)) = sock.recv_from(&mut buf) {
                        // expect 7 f64s (little endian) if available
                        if n >= 7 * 8 {
                            // best-effort parse
                            let mut vals = [0f64; 7];
                            for i in 0..7 {
                                let mut b = [0u8; 8];
                                b.copy_from_slice(&buf[i * 8..i * 8 + 8]);
                                vals[i] = f64::from_le_bytes(b);
                            }
                            return ImuReading {
                                gyro: Vec3::new(vals[0], vals[1], vals[2]),
                                accel: Vec3::new(vals[3], vals[4], vals[5]),
                                timestamp: vals[6],
                            };
                        }
                    }
                }
                ImuReading {
                    gyro: Vec3::zeros(),
                    accel: Vec3::zeros(),
                    timestamp: 0.0,
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    #[test]
    fn serial_imu_from_file() {
        let path = "/tmp/imu_log.txt";
        {
            let mut f = File::create(path).unwrap();
            writeln!(f, "0.1 0.2 0.3 9.8 0.0 0.0 1.0").unwrap();
            writeln!(f, "0.4 0.5 0.6 9.8 0.0 0.0 2.0").unwrap();
        }
        let mut src = SerialImu::from_file(path).unwrap();
        let r1 = src.read();
        assert!((r1.gyro.x - 0.1).abs() < 1e-12);
        let r2 = src.read();
        assert!((r2.timestamp - 2.0).abs() < 1e-12);
        let r3 = src.read();
        assert_eq!(r3.timestamp, 0.0);
    }

    #[test]
    fn sim_imu_source_reads() {
        let state = DroneState::new();
        let cfg = crate::sensors::ImuConfig::default();
        let mut src = SimImuSource::new(state, cfg, 42);
        let r = src.read();
        assert!(r.gyro.x.is_finite());
    }
}
