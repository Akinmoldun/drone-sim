# drone-sim

A drone flight simulator with sensor fusion and signed telemetry. It runs as a command-line program and simulates a quadrotor in three dimensions.

## What it does

The simulator models a quadrotor in three dimensions. It includes:

- Physics: semi-implicit Euler integration of a rigid body with thrust, gravity, and drag.
- Sensors: an IMU (gyroscope and accelerometer) and a GPS receiver, both with additive Gaussian noise.
- Fusion: a linear Kalman filter for position and velocity from GPS, plus two attitude backends behind the `FusionEngine` trait: a complementary filter (default) and an error-state EKF that also estimates gyro bias.
- Control: a cascaded PID controller (position to acceleration, attitude to torque) with thrust mixing.
- Telemetry: signed messages sent over UDP to a ground station receiver, with replay and staleness checks.
- Logging: optional CSV output of the drone position and sensor readings for plotting.

## How to run

```bash
cargo run                      # hover in place
cargo run -- --path square     # fly a square path
cargo run -- --path circle --speed 10  # circle at 10x real time
cargo test                     # run all tests
cargo clippy                   # lint
cargo bench                    # run benchmarks
```

Command-line options:

- `--path <hover|square|circle>`: flight path. Default: `hover`.
- `--speed <f64>`: simulation speed multiplier. Default: `1.0`. Set to `0` to run as fast as possible.
- `--noise-level <f64>`: sensor noise scale applied to IMU and GPS standard deviations. Default: `1.0`. Set to `0` for a noise-free run.
- `--fusion <complementary|ekf>`: attitude backend. Default: `complementary`.
- `--drones <n>`: number of drones in the swarm. Default: `1`. Drones get distinct setpoint offsets and telemetry ports.
- `--wind <m/s>`: steady wind in the +X direction. Default: `0`.
- `--gust <m/s>`: gust standard deviation (Ornstein-Uhlenbeck). Default: `0`.
- `--log <path>`: write a CSV file with one row per drone per simulation step.

At `--speed` > 1, telemetry timestamps remain wall-clock; the 5 s staleness window is not scaled with simulation speed.

Plot a log file:

```bash
python3 tools/plot.py /tmp/out.csv
```

The plot tool reads the `x` and `y` columns by name, so extra columns are allowed.

## Architecture

Modules:

- `math`: 3D vectors, quaternions, and helpers.
- `physics`: drone state, configuration, the dynamics step function (with wind), and the wind/gust model.
- `sensors`: `ImuReading`, `GpsReading`, their configs, and `read_imu` / `read_gps` noise models.
- `fusion`: `KalmanFilter` (position/velocity), `AttitudeComplementaryFilter`, `AttitudeEkf` (error-state EKF with gyro bias), and the `FusionEngine` trait with `ComplementaryFusionEngine` and `EkfFusionEngine`.
- `control`: `FlightController`, `PositionController`, `AttitudeController`, and `PidController`.
- `telemetry`: `TelemetryMessage`, signing and verification (Ed25519), `Receiver`, and `encode_signed`.
- `ground`: `GroundReceiver` (UDP) and state formatting.
- `hardware`: traits `ImuSource`, `GpsSource`, `ActuatorSink`, simulator implementations, `SerialImu` file/UDP adapter, line-oriented `LineImu`/`LineGps` for real devices, and `PwmActuator` with `mix_pwm`.

Fixed loop (100 Hz, dt = 0.01 s):

1. Read IMU.
2. Feed IMU to the attitude filter.
3. Predict the Kalman filter.
4. Every 20 steps (5 Hz), read GPS and update the Kalman filter.
5. Compute the setpoint from the chosen path.
6. Run the flight controller to get thrust and torque.
7. Step the physics.
8. Every 10 steps (10 Hz), build and sign a telemetry message and send it over UDP.
9. Poll the ground receiver for incoming messages.
10. Optionally write a CSV row.

## Design decisions

- ENU world frame: X east, Y north, Z up.
- Fixed time step (dt = 0.01 s) for determinism.
- Ed25519 for telemetry signing (fast, small signatures).
- Linear Kalman filter for position/velocity from GPS; complementary attitude filter from IMU.
- Outlier gate: a GPS update is rejected when the Euclidean position residual (measured position minus predicted position) exceeds 50 m. This is a fixed innovation bound in meters, not a Mahalanobis distance, because the position residual scale is directly interpretable in meters and the 3 m GPS noise gives a wide margin. A Mahalanobis gate would couple the threshold to the changing covariance.
- Trade-off: a linear Kalman filter was chosen for position and velocity because it is simpler and fast enough for 100 Hz. The attitude EKF adds gyro-bias states behind the same `FusionEngine` trait, so the two backends can be swapped with `--fusion`.

## Sensors and rates

- IMU: 200 Hz config, sampled once per simulation step (100 Hz loop). Each reading carries gyro (rad/s) and accel (m/s^2) in the body frame, plus a timestamp (simulated seconds).
- GPS: 5 Hz config, sampled every 20 simulation steps. Each reading carries position (m) and velocity (m/s) in the world frame, plus a timestamp.
- Noise is additive Gaussian with configurable standard deviations.

## Telemetry and signing

- Each message carries `seq`, `timestamp_ms`, position, velocity, attitude, and a 64-byte Ed25519 signature.
- Signed bytes are all fields except the signature. The signature covers exactly those bytes.
- The ground receiver checks the signature, a 5 second timestamp window, and replay (`seq` must strictly increase).
- `timestamp_ms` uses wall-clock milliseconds in production. The clock source is injectable through the `Clock` trait (`SystemClock` in production, `FakeClock` in tests) so unit tests stay deterministic.
- The Ed25519 signing key is hardcoded to `[7u8; 32]` and is a demo key only. Replace it with a secret loaded from a file or environment variable before any production use.

## CSV log format

When `--log <path>` is given, the file has this header:

```
t,drone,x,y,z,vx,vy,vz,roll,pitch,yaw,imu_gx,imu_gy,imu_gz,imu_ax,imu_ay,imu_az,gps_x,gps_y,gps_z,fused_x,fused_y,fused_z,sp_x,sp_y,sp_z,wind_x,wind_y,wind_z
```

- One row per drone per simulation step (100 Hz).
- `t` is simulated time in seconds; `drone` is the drone index.
- `roll`/`pitch`/`yaw` come from the fused attitude.
- `imu_*` are the IMU readings for that step.
- `gps_*` are the last GPS reading (empty when no GPS arrived this step).
- `fused_*` is the fused position; `sp_*` is the setpoint.
- `wind_*` is the wind velocity applied that step.
- `plot.py` reads `x` and `y` by column name.

## Hardware traits (Phase 9)

`src/hardware.rs` defines three traits so the same control and fusion code can later drive real hardware:

- `ImuSource`: `read() -> Option<ImuReading>` (None when no data is available)
- `GpsSource`: `read() -> Option<GpsReading>` (None when no data is available)
- `ActuatorSink`: `write(thrust, torque)`

Implementations:

- `SimImuSource`, `SimGpsSource`: wrap the simulated sensors.
- `SimActuatorSink`: records the last thrust and torque.
- `SerialImu`: reads from a file (lines of 7 floats: gyro x/y/z, accel x/y/z, timestamp) or a UDP socket. Used to replay logged sensor data.
- `LineImu` / `LineGps`: line-oriented adapters for real serial devices (same text format).
- `PwmActuator`: writes four motor duty values using `mix_pwm` (quad-X mixer).

The replay test proves the round trip: it logs IMU readings from a simulated run, feeds them back through `SerialImu`, and checks that fusion and control output match the original run within 1e-9.

## Tests

70 tests in total:

- Unit tests in each module (physics, sensors, fusion, control, telemetry, hardware).
- Integration tests in `tests/failures.rs`: message loss (10% drop), UDP loss, tamper (header, payload, byte before signature), replay rejection, signature boundary, GPS spike, GPS dropout, and honest IMU bias drift.
- Integration tests in `tests/ekf.rs`: EKF gyro-bias estimation, both engines behind the trait, GPS spike/dropout.
- Integration tests in `tests/multi.rs`: two drones follow distinct setpoints; distinct telemetry ports.
- Property tests in `tests/props.rs`: quaternion normalization, PID limits, telemetry round trip.
- Replay test in `tests/replay.rs`: serial IMU replay matches the original run.
- Clock tests in `tests/clock_skew.rs`: real clock within and beyond the 5 s window.

Run with `cargo test`. Lint with `cargo clippy`. Format check with `cargo fmt --check`.

## Dependencies

- `nalgebra`, `rand`, `rand_distr`, `serde`, `bincode`, `ed25519-dalek`, `tracing`, `clap`.
- Dev: `criterion`, `proptest`.

## Benchmarks

Run `cargo bench`. Physics step and sign/verify are measured.

## Future work

- UKF or full 6-DOF EKF with position/velocity bias states.
- Real serial/GPS drivers and hardware-in-the-loop.
- Per-drone wind fields and obstacle avoidance.
- Richer telemetry (battery, motor RPM).