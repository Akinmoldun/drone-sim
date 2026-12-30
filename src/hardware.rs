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
    pub every_n: usize,
    pub counter: usize,
}

impl SimGpsSource {
    pub fn new(state: DroneState, cfg: crate::sensors::GpsConfig, seed: u64, every_n: usize) -> Self {
        Self {
            state,
            cfg: cfg.clone(),
            dt: 1.0 / cfg.rate_hz,
            t: 0.0,
            rng: StdRng::seed_from_u64(seed),
            every_n,
            counter: 0,
        }
    }
}

impl GpsSource for SimGpsSource {
    fn read(&mut self) -> Option<GpsReading> {
        self.counter += 1;
        if self.counter % self.every_n != 0 {
            return None;
        }
        let r = crate::sensors::read_gps(&self.state, &self.cfg, &mut self.rng, self.t);
        self.t += self.dt * self.every_n as f64;
        Some(r)
    }
}

pub struct SimActuatorSink {
    pub last_thrust: f32,
    pub last_torque: Vec3,
}

impl SimActuatorSink {
    pub fn new() -> Self {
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

/// File/UDP serial IMU adapter (7 floats per line: gx gy gz ax ay az t).
pub struct SerialImu {
    lines: std::io::Lines<BufReader<Box<dyn BufRead + Send>>>,
}

impl SerialImu {
    pub fn from_file(path: &str) -> Result<Self, std::io::Error> {
        let f = File::open(path)?;
        let reader = BufReader::new(Box::new(f) as Box<dyn BufRead + Send>);
        Ok(Self {
            lines: reader.lines(),
        })
    }

    pub fn from_udp(sock: UdpSocket) -> Self {
        // Wrap a UDP socket as a BufRead by reading one datagram per line.
        let mut buf = [0u8; 1024];
        let (n, _) = sock.recv(&mut buf).unwrap_or((0, std::net::SocketAddr::from(([0, 0, 0, 0], 0))));
        let s = String::from_utf8_lossy(&buf[..n]).to_string();
        let cursor = std::io::Cursor::new(s.into_bytes());
        Self {
            lines: BufReader::new(Box::new(cursor) as Box<dyn BufRead + Send>).lines(),
        }
    }
}

impl ImuSource for SerialImu {
    fn read(&mut self) -> ImuReading {
        if let Some(Ok(line)) = self.lines.next() {
            let parts: Vec<f64> = line
                .split_whitespace()
                .filter_map(|s| s.parse().ok())
                .collect();
            if parts.len() >= 7 {
                return ImuReading {
                    gyro: Vec3::new(parts[0], parts[1], parts[2]),
                    accel: Vec3::new(parts[3], parts[4], parts[5]),
                    timestamp: parts[6],
                };
            }
        }
        ImuReading {
            gyro: Vec3::zeros(),
            accel: Vec3::zeros(),
            timestamp: 0.0,
        }
    }
}

/// Line-oriented IMU adapter for real serial devices (same 7-float format).
pub struct LineImu<R: BufRead> {
    reader: R,
}

impl<R: BufRead> LineImu<R> {
    pub fn new(reader: R) -> Self {
        Self { reader }
    }
}

impl<R: BufRead> ImuSource for LineImu<R> {
    fn read(&mut self) -> ImuReading {
        let mut line = String::new();
        if self.reader.read_line(&mut line).unwrap_or(0) > 0 {
            let parts: Vec<f64> = line
                .split_whitespace()
                .filter_map(|s| s.parse().ok())
                .collect();
            if parts.len() >= 7 {
                return ImuReading {
                    gyro: Vec3::new(parts[0], parts[1], parts[2]),
                    accel: Vec3::new(parts[3], parts[4], parts[5]),
                    timestamp: parts[6],
                };
            }
        }
        ImuReading {
            gyro: Vec3::zeros(),
            accel: Vec3::zeros(),
            timestamp: 0.0,
        }
    }
}

/// Line-oriented GPS adapter (7 floats: px py pz vx vy vz t).
pub struct LineGps<R: BufRead> {
    reader: R,
}

impl<R: BufRead> LineGps<R> {
    pub fn new(reader: R) -> Self {
        Self { reader }
    }
}

impl<R: BufRead> GpsSource for LineGps<R> {
    fn read(&mut self) -> GpsReading {
        let mut line = String::new();
        if self.reader.read_line(&mut line).unwrap_or(0) > 0 {
            let parts: Vec<f64> = line
                .split_whitespace()
                .filter_map(|s| s.parse().ok())
                .collect();
            if parts.len() >= 7 {
                return GpsReading {
                    position: Vec3::new(parts[0], parts[1], parts[2]),
                    velocity: Vec3::new(parts[3], parts[4], parts[5]),
                    timestamp: parts[6],
                };
            }
        }
        GpsReading {
            position: Vec3::zeros(),
            velocity: Vec3::zeros(),
            timestamp: 0.0,
        }
    }
}

/// PWM actuator sink: writes four motor duty values (quad-X mixer).
pub struct PwmActuator<W: Write> {
    writer: W,
}

impl<W: Write> PwmActuator<W> {
    pub fn new(writer: W) -> Self {
        Self { writer }
    }
}

impl<W: Write> ActuatorSink for PwmActuator<W> {
    fn write(&mut self, thrust: f32, torque: Vec3) {
        let m = mix_pwm(thrust as f64, torque);
        let _ = writeln!(
            self.writer,
            "{} {} {} {}",
            m[0] as f64, m[1] as f64, m[2] as f64, m[3] as f64
        );
        let _ = self.writer.flush();
    }
}

/// Mix thrust and torque into four motor commands (quad-X layout), each in [0,1].
pub fn mix_pwm(thrust: f64, torque: Vec3) -> [f32; 4] {
    let t = thrust.clamp(0.0, 1.0);
    // motor order: front-right, front-left, back-left, back-right
    let m1 = t + torque.y + torque.z;
    let m2 = t - torque.y + torque.z;
    let m3 = t - torque.y - torque.z;
    let m4 = t + torque.y - torque.z;
    // roll contribution via torque.x split across front/back
    let roll = torque.x;
    let motors = [m1 + roll, m2 + roll, m3 - roll, m4 - roll];
    let mut out = [0.0; 4];
    for (i, m) in motors.iter().enumerate() {
        out[i] = m.clamp(0.0, 1.0) as f32;
    }
    out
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

#[cfg(test)]
mod hw_tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn line_imu_parses() {
        let data = "0.1 0.2 0.3 9.8 0.0 0.0 1.0\n0.4 0.5 0.6 9.8 0.0 0.0 2.0\n";
        let mut src = LineImu::new(Cursor::new(data));
        let r1 = src.read();
        assert!((r1.gyro.x - 0.1).abs() < 1e-12);
        let r2 = src.read();
        assert!((r2.timestamp - 2.0).abs() < 1e-12);
        let r3 = src.read();
        assert_eq!(r3.timestamp, 0.0);
    }

    #[test]
    fn line_gps_parses() {
        let data = "1.0 2.0 3.0 0.1 0.2 0.3 5.0\n";
        let mut src = LineGps::new(Cursor::new(data));
        let r = src.read();
        assert!((r.position.x - 1.0).abs() < 1e-12);
        assert!((r.velocity.z - 0.3).abs() < 1e-12);
        assert!((r.timestamp - 5.0).abs() < 1e-12);
    }

    #[test]
    fn mix_pwm_range() {
        let m = mix_pwm(0.5, Vec3::new(0.1, -0.2, 0.05));
        for v in m {
            assert!(v >= 0.0 && v <= 1.0);
        }
        // zero thrust stays at lower bound for all
        let m0 = mix_pwm(0.0, Vec3::zeros());
        for v in m0 {
            assert!(v.abs() < 1e-6);
        }
    }

    #[test]
    fn mix_pwm_thrust_sum_and_range() {
        // small inputs: no clamping, average motor equals commanded thrust.
        let thrust = 0.4;
        let torque = Vec3::new(0.05, -0.03, 0.02);
        let m = mix_pwm(thrust, torque);
        for v in m {
            assert!(v >= 0.0 && v <= 1.0);
        }
        let avg: f32 = m.iter().sum::<f32>() / 4.0;
        assert!((avg - thrust as f32).abs() < 1e-5, "avg={} thrust={}", avg, thrust);
        // zero torque: all motors equal thrust.
        let m0 = mix_pwm(0.7, Vec3::zeros());
        for v in m0 {
            assert!((v - 0.7).abs() < 1e-6);
        }
    }
}
