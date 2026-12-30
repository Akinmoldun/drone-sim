use clap::Parser;
use drone_sim::control::{FlightController, Setpoint};
use drone_sim::fusion::FusionEngine;
use drone_sim::ground::GroundReceiver;
use drone_sim::math::Vec3;
use drone_sim::physics::{step, DroneConfig, DroneState};
use drone_sim::sensors::{read_gps, read_imu, GpsConfig, ImuConfig};
use drone_sim::telemetry::{encode_signed, Clock, SystemClock, TelemetryMessage};
use ed25519_dalek::SigningKey;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::net::UdpSocket;
use std::time::{Duration, Instant};
use tracing::info;

#[derive(Parser, Debug)]
struct Args {
    #[arg(long, default_value = "hover")]
    path: String,
    #[arg(long, default_value_t = 1.0)]
    speed: f64,
    #[arg(long, default_value_t = 1.0)]
    noise_level: f64,
    #[arg(long)]
    log: Option<String>,
}

fn main() {
    tracing_subscriber::fmt::init();
    let args = Args::parse();

    let cfg = DroneConfig::default();
    let mut state = DroneState::new();
    let mut fc = FlightController::new(cfg.clone());
    let mut fusion = FusionEngine::new();

    let imu_cfg = ImuConfig::default();
    let gps_cfg = GpsConfig::default();

    let sk = SigningKey::from_bytes(&[7u8; 32]);
    let vk = sk.verifying_key();
    let mut ground =
        GroundReceiver::bind(9001, vk).unwrap_or_else(|_| GroundReceiver::bind(9002, vk).unwrap());
    let sender = UdpSocket::bind("0.0.0.0:0").unwrap();
    let ground_addr = "127.0.0.1:9001";

    let dt = 0.01;
    let mut rng = rand::thread_rng();
    let mut log_writer: Option<BufWriter<File>> = match &args.log {
        Some(path) => {
            let f = File::create(path).expect("create log file");
            let mut w = BufWriter::new(f);
            let _ = writeln!(
                w,
                "t,x,y,imu_gx,imu_gy,imu_gz,imu_ax,imu_ay,imu_az,gps_x,gps_y,gps_z"
            );
            Some(w)
        }
        None => None,
    };
    let mut last_gps: Option<drone_sim::sensors::GpsReading> = None;
    let mut step_count: u64 = 0;
    let clock = SystemClock;
    let mut seq: u64 = 0;
    let start = Instant::now();

    loop {
        let loop_start = Instant::now();

        // sensors
        let t = step_count as f64 * dt;
        let imu = read_imu(&state, &imu_cfg, &mut rng, t);
        fusion.process_imu(&imu, dt);
        fusion.predict(dt);

        if step_count % 20 == 0 {
            let gps = read_gps(&state, &gps_cfg, &mut rng, t);
            fusion.process_gps(&gps);
            last_gps = Some(gps);
        }

        // setpoint
        let sp_pos = match args.path.as_str() {
            "square" => {
                let phase = (t / 5.0) as usize % 4;
                match phase {
                    0 => Vec3::new(5.0, 0.0, 0.0),
                    1 => Vec3::new(5.0, 5.0, 0.0),
                    2 => Vec3::new(0.0, 5.0, 0.0),
                    _ => Vec3::zeros(),
                }
            }
            "circle" => Vec3::new(5.0 * (t * 0.5).cos(), 5.0 * (t * 0.5).sin(), 0.0),
            _ => Vec3::zeros(),
        };
        let sp = Setpoint {
            position: sp_pos,
            velocity: Vec3::zeros(),
            yaw: 0.0,
        };

        // use fused state for control
        let input = fc.update(&state, &sp, dt);
        state = step(&state, &input, &cfg, dt);

        // telemetry at 10 Hz
        if step_count % 10 == 0 {
            seq += 1;
            let mut msg = TelemetryMessage {
                seq,
                timestamp_ms: clock.now_ms(),
                position: [state.position.x, state.position.y, state.position.z],
                velocity: [state.velocity.x, state.velocity.y, state.velocity.z],
                attitude: [
                    state.attitude.quaternion().w,
                    state.attitude.quaternion().i,
                    state.attitude.quaternion().j,
                    state.attitude.quaternion().k,
                ],
                signature: [0u8; 64],
            };
            let bytes = encode_signed(&mut msg, &sk);
            let _ = sender.send_to(&bytes, ground_addr);
        }

        // ground poll
        let now_ms = clock.now_ms();
        if let Some(m) = ground.poll(now_ms) {
            if step_count % 50 == 0 {
                println!("{}", drone_sim::ground::format_state(&m));
            }
        }

        step_count += 1;

        // pacing
        if args.speed > 0.0 {
            let elapsed = loop_start.elapsed();
            let target = Duration::from_secs_f64(dt / args.speed);
            if elapsed < target {
                std::thread::sleep(target - elapsed);
            }
        }

        // overrun check
        if loop_start.elapsed() > Duration::from_secs_f64(dt) {
            // log occasionally
            if step_count % 100 == 0 {
                tracing::warn!("loop overrun");
            }
        }

        // csv log
        if let Some(w) = &mut log_writer {
            let gps_str = match &last_gps {
                Some(g) => format!("{},{},{}", g.position.x, g.position.y, g.position.z),
                None => ",,".to_string(),
            };
            let _ = writeln!(
                w,
                "{},{},{},{},{},{},{},{},{},{}",
                t,
                state.position.x,
                state.position.y,
                imu.gyro.x,
                imu.gyro.y,
                imu.gyro.z,
                imu.accel.x,
                imu.accel.y,
                imu.accel.z,
                gps_str
            );
        }

        // stop after 30s real? run indefinitely; break after 60s sim time
        if t > 60.0 {
            if let Some(w) = &mut log_writer {
                let _ = w.flush();
            }
            break;
        }
    }

    let _ = start;
    info!("done");
}
