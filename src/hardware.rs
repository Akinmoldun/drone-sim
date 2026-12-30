use crate::math::Vec3;
use crate::physics::DroneState;
use crate::sensors::{GpsReading, ImuReading};
use rand::rngs::StdRng;
use rand::SeedableRng;
use std::fs::File;
use std::io::{BufRead, BufReader, Write};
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

// ---------- Line-oriented hardware adapters (real devices) ----------

/// IMU source reading text lines: "gx gy gz ax ay az ts".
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
        loop {
            line.clear();
            match self.reader.read_line(&mut line) {
                Ok(0) | Err(_) => {
                    return ImuReading {
                        gyro: Vec3::zeros(),
                        accel: Vec3::zeros(),
                        timestamp: 0.0,
                    };
                }
                _ => {}
            }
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
            return ImuReading {
                gyro: Vec3::new(gx, gy, gz),
                accel: Vec3::new(ax, ay, az),
                timestamp: ts,
            };
        }
    }
}

/// GPS source reading text lines: "x y z vx vy vz ts".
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
        loop {
            line.clear();
            match self.reader.read_line(&mut line) {
                Ok(0) | Err(_) => {
                    return GpsReading {
                        position: Vec3::zeros(),
                        velocity: Vec3::zeros(),
                        timestamp: 0.0,
                    };
                }
                _ => {}
            }
            let parts: Vec<&str> = line.split_whitespace().collect();
            if parts.len() < 7 {
                continue;
            }
            let parse = |i: usize| parts[i].parse::<f64>().ok();
            let (Some(x), Some(y), Some(z), Some(vx), Some(vy), Some(vz), Some(ts)) = (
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
            return GpsReading {
                position: Vec3::new(x, y, z),
                velocity: Vec3::new(vx, vy, vz),
                timestamp: ts,
            };
        }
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

/// Actuator sink that writes four motor duty values as one text line.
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

#[cfg(test)]
mod tests {
    use super::*;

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
        assert!(
            (avg - thrust as f32).abs() < 1e-5,
            "avg={} thrust={}",
            avg,
            thrust
        );
        // zero torque: all motors equal thrust.
        let m0 = mix_pwm(0.7, Vec3::zeros());
        for v in m0 {
            assert!((v - 0.7).abs() < 1e-6);
        }
    }

    #[test]
    fn pwm_actuator_writes() {
        let mut buf: Vec<u8> = Vec::new();
        {
            let mut act = PwmActuator::new(&mut buf);
            act.write(0.5, Vec3::zeros());
        }
        let s = String::from_utf8(buf).unwrap();
        assert!(s.contains("0.5"));
    }
}
