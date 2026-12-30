use clap::Parser;
use drone_sim::control::{FlightController, Setpoint};
use drone_sim::fusion::{ComplementaryFusionEngine, EkfFusionEngine, FusionEngine};
use drone_sim::ground::GroundReceiver;
use drone_sim::math::Vec3;
use drone_sim::physics::{step_with_wind, DroneConfig, DroneState, WindConfig, WindModel};
use drone_sim::sensors::{read_gps, read_imu, GpsConfig, ImuConfig};
use drone_sim::telemetry::{encode_signed, Clock, SystemClock, TelemetryMessage};
use ed25519_dalek::SigningKey;
use rand::SeedableRng;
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
    #[arg(long, default_value = "complementary")]
    fusion: String,
    #[arg(long, default_value_t = 1)]
    drones: usize,
    #[arg(long, default_value_t = 0.0)]
    wind: f64,
    #[arg(long, default_value_t = 0.0)]
    gust: f64,
}

struct DroneCtx {
    state: DroneState,
    fc: FlightController,
    fusion: Box<dyn FusionEngine>,
    rng: rand::rngs::StdRng,
    last_gps: Option<drone_sim::sensors::GpsReading>,
    seq: u64,
    port: u16,
}

fn make_fusion(kind: &str) -> Box<dyn FusionEngine> {
    match kind {
        "ekf" => Box::new(EkfFusionEngine::new()),
        _ => Box::new(ComplementaryFusionEngine::new()),
    }
}

fn main() {
    tracing_subscriber::fmt::init();
    let args = Args::parse();

    let cfg = DroneConfig::default();
    let dt = 0.01;
    let n_drones = args.drones.max(1);

    // Sensor configs scaled by noise level.
    let mut imu_cfg = ImuConfig::default();
    let mut gps_cfg = GpsConfig::default();
    imu_cfg.gyro_noise_std *= args.noise_level;
    imu_cfg.accel_noise_std *= args.noise_level;
    gps_cfg.pos_noise_std *= args.noise_level;
    gps_cfg.vel_noise_std *= args.noise_level;

    let sk = SigningKey::from_bytes(&[7u8; 32]);
    let vk = sk.verifying_key();

    // Ground receivers + senders.
    let mut ctxs: Vec<DroneCtx> = Vec::new();
    let mut grounds: Vec<GroundReceiver> = Vec::new();
    let mut senders: Vec<UdpSocket> = Vec::new();
    for i in 0..n_drones {
        let port: u16 = 9001 + i as u16;
        // Bind the receiver; if the preferred port is busy, fall back to
        // port + 100 and keep the actual bound port so the sender targets it.
        let (gr, actual_port) = match GroundReceiver::bind(port, vk) {
            Ok(gr) => (gr, port),
            Err(_) => {
                let fallback = port + 100;
                (GroundReceiver::bind(fallback, vk).unwrap(), fallback)
            }
        };
        grounds.push(gr);
        let sender = UdpSocket::bind("0.0.0.0:0").unwrap();
        senders.push(sender);
        let seed = 7u64 + i as u64;
        ctxs.push(DroneCtx {
            state: DroneState::new(),
            fc: FlightController::new(cfg.clone()),
            fusion: make_fusion(&args.fusion),
            rng: rand::rngs::StdRng::seed_from_u64(seed),
            last_gps: None,
            seq: 0,
            port: actual_port,
        });
    }

    let mut log_writer: Option<BufWriter<File>> = match &args.log {
        Some(path) => {
            let f = File::create(path).expect("create log file");
            let mut w = BufWriter::new(f);
            let _ = writeln!(
                w,
                "t,drone,x,y,z,vx,vy,vz,roll,pitch,yaw,imu_gx,imu_gy,imu_gz,imu_ax,imu_ay,imu_az,gps_x,gps_y,gps_z,fused_x,fused_y,fused_z,sp_x,sp_y,sp_z,wind_x,wind_y,wind_z"
            );
            Some(w)
        }
        None => None,
    };

    let clock = SystemClock;
    let mut wind_model = WindModel::new(WindConfig {
        base: Vec3::new(args.wind, 0.0, 0.0),
        gust_std: args.gust,
        gust_correlation_time: 2.0,
    });
    let mut rng_wind = rand::thread_rng();

    let mut step_count: u64 = 0;

    loop {
        let loop_start = Instant::now();
        let t = step_count as f64 * dt;
        let wind = wind_model.step(dt, &mut rng_wind);

        for i in 0..n_drones {
            let ctx = &mut ctxs[i];
            let imu = read_imu(&ctx.state, &imu_cfg, &mut ctx.rng, t);
            ctx.fusion.process_imu(&imu, dt);
            ctx.fusion.predict(dt);

            if step_count % 20 == 0 {
                let gps = read_gps(&ctx.state, &gps_cfg, &mut ctx.rng, t);
                ctx.fusion.process_gps(&gps);
                ctx.last_gps = Some(gps);
            }

            // setpoint with per-drone offset
            let offset_y = i as f64 * 2.0;
            let sp_pos = match args.path.as_str() {
                "square" => {
                    let phase = (t / 5.0) as usize % 4;
                    let base = match phase {
                        0 => Vec3::new(5.0, 0.0, 0.0),
                        1 => Vec3::new(5.0, 5.0, 0.0),
                        2 => Vec3::new(0.0, 5.0, 0.0),
                        _ => Vec3::zeros(),
                    };
                    base + Vec3::new(0.0, offset_y, 0.0)
                }
                "circle" => Vec3::new(5.0 * (t * 0.5).cos(), 5.0 * (t * 0.5).sin() + offset_y, 0.0),
                _ => Vec3::new(0.0, offset_y, 0.0),
            };
            let sp = Setpoint {
                position: sp_pos,
                velocity: Vec3::zeros(),
                yaw: 0.0,
            };

            let fused_state = ctx.fusion.state();
            let input = ctx.fc.update(&fused_state, &sp, dt);
            let last_gps_clone = ctx.last_gps.clone();
            let fused_pos = ctx.fusion.state().position;
            let att_fused = ctx.fusion.state().attitude;
            let euler = att_fused.euler_angles();

            ctx.state = step_with_wind(&ctx.state, &input, &cfg, &wind, dt);

            // telemetry at 10 Hz
            if step_count % 10 == 0 {
                ctx.seq += 1;
                let mut msg = TelemetryMessage {
                    drone_id: i as u16,
                    seq: ctx.seq,
                    timestamp_ms: clock.now_ms(),
                    position: [
                        ctx.state.position.x,
                        ctx.state.position.y,
                        ctx.state.position.z,
                    ],
                    velocity: [
                        ctx.state.velocity.x,
                        ctx.state.velocity.y,
                        ctx.state.velocity.z,
                    ],
                    attitude: [
                        ctx.state.attitude.quaternion().w,
                        ctx.state.attitude.quaternion().i,
                        ctx.state.attitude.quaternion().j,
                        ctx.state.attitude.quaternion().k,
                    ],
                    signature: [0u8; 64],
                };
                let bytes = encode_signed(&mut msg, &sk);
                let addr = format!("127.0.0.1:{}", ctx.port);
                let _ = senders[i].send_to(&bytes, &addr);
            }

            // csv log
            if let Some(w) = &mut log_writer {
                let gps_str = match &last_gps_clone {
                    Some(g) => format!("{},{},{}", g.position.x, g.position.y, g.position.z),
                    None => ",,".to_string(),
                };
                let _ = writeln!(
                    w,
                "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                    t,
                    i,
                    ctx.state.position.x,
                    ctx.state.position.y,
                    ctx.state.position.z,
                    ctx.state.velocity.x,
                    ctx.state.velocity.y,
                    ctx.state.velocity.z,
                    euler.0,
                    euler.1,
                    euler.2,
                    imu.gyro.x,
                    imu.gyro.y,
                    imu.gyro.z,
                    imu.accel.x,
                    imu.accel.y,
                    imu.accel.z,
                    gps_str,
                    fused_pos.x,
                    fused_pos.y,
                    fused_pos.z,
                    sp_pos.x,
                    sp_pos.y,
                    sp_pos.z,
                    wind.x,
                    wind.y,
                    wind.z
                );
            }
        }

        // ground poll
        for (i, gr) in grounds.iter_mut().enumerate().take(n_drones) {
            let now_ms = clock.now_ms();
            if let Some(m) = gr.poll(now_ms) {
                if step_count % 50 == 0 && i == 0 {
                    println!("{}", drone_sim::ground::format_state(&m));
                }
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

        if loop_start.elapsed() > Duration::from_secs_f64(dt) && step_count % 100 == 0 {
            tracing::warn!("loop overrun");
        }

        // stop after 60s sim time
        if t > 60.0 {
            if let Some(w) = &mut log_writer {
                let _ = w.flush();
            }
            break;
        }
    }

    info!("done");
}
