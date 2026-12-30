# drone-sim

A drone flight simulator with sensor fusion and signed telemetry. It runs as a command-line program and simulates a quadrotor in three dimensions.

## What it does

The simulator models a quadrotor in three dimensions. It includes:

- Physics: semi-implicit Euler integration of a rigid body with thrust, gravity, and drag.
- Sensors: an IMU (gyroscope and accelerometer) and a GPS receiver, both with additive Gaussian noise.
- Fusion: a linear Kalman filter for position and velocity from GPS, and a complementary filter for attitude from the IMU.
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
- `--noise-level <f64>`: sensor noise scale. Default: `1.0`. (Accepted by the CLI; the simulation loop does not apply it yet.)
- `--log <path>`: write a CSV file with one row per simulation step.

Plot a log file:

```bash
python3 tools/plot.py /tmp/out.csv
```

The plot tool reads the `x` and `y` columns by name, so extra columns are allowed.

## Architecture

Modules:

- `math`: 3D vectors, quaternions, and helpers.
- `physics`: drone state, configuration, and the dynamics step function.
- `sensors`: `ImuReading`, `GpsReading`, their configs, and `read_imu` / `read_gps` noise models.
- `fusion`: `KalmanFilter` (position/velocity) and `AttitudeEKF` (complementary attitude filter), plus `FusionEngine` that combines them.
- `control`: `FlightController`, `PositionController`, `AttitudeController`, and `PidController`.
- `telemetry`: `TelemetryMessage`, signing and verification (Ed25519), `Receiver`, and `encode_signed`.
- `ground`: `GroundReceiver` (UDP) and state formatting.
- `hardware`: traits `ImuSource`, `GpsSource`, `ActuatorSink`, simulator implementations, and the `SerialImu` file/UDP stub.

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
- Trade-off: a linear Kalman filter was chosen over an EKF for position and velocity because it is simpler and fast enough for 100 Hz. The cost is that it cannot estimate gyro bias, so attitude drifts under constant bias. Phase 4c would add bias states. An EKF or UKF can be added later as a second `FusionEngine` implementation.

## Sensors and rates

- IMU: 200 Hz config, sampled once per simulation step (100 Hz loop). Each reading carries gyro (rad/s) and accel (m/s^2) in the body frame, plus a timestamp (simulated seconds).
- GPS: 5 Hz config, sampled every 20 simulation steps. Each reading carries position (m) and velocity (m/s) in the world frame, plus a timestamp.
- Noise is additive Gaussian with configurable standard deviations.

## Telemetry and signing

- Each message carries `seq`, `timestamp_ms`, position, velocity, attitude, and a 64-byte Ed25519 signature.
- Signed bytes are all fields except the signature. The signature covers exactly those bytes.
- The ground receiver checks the signature, a 5 second timestamp window, and replay (`seq` must strictly increase).
- `timestamp_ms` uses wall-clock milliseconds in production. The clock source is injectable through the `Clock` trait (`SystemClock` in production, `FakeClock` in tests) so unit tests stay deterministic.

## CSV log format

When `--log <path>` is given, the file has this header:

```
t,x,y,imu_gx,imu_gy,imu_gz,imu_ax,imu_ay,imu_az,gps_x,gps_y,gps_z
```

- One row per simulation step (100 Hz).
- `t` is simulated time in seconds.
- `imu_*` are the IMU readings for that step.
- `gps_*` are the last GPS reading (empty when no GPS arrived this step).
- `plot.py` reads `x` and `y` by column name.

## Hardware traits (Phase 9)

`src/hardware.rs` defines three traits so the same control and fusion code can later drive real hardware:

- `ImuSource`: `read() -> ImuReading`
- `GpsSource`: `read() -> GpsReading`
- `ActuatorSink`: `write(thrust, torque)`

Implementations:

- `SimImuSource`, `SimGpsSource`: wrap the simulated sensors.
- `SimActuatorSink`: records the last thrust and torque.
- `SerialImu`: reads from a file (lines of 7 floats: gyro x/y/z, accel x/y/z, timestamp) or a UDP socket. Used to replay logged sensor data.

The replay test proves the round trip: it logs IMU readings from a simulated run, feeds them back through `SerialImu`, and checks that fusion and control output match the original run within 1e-9.

## Tests

52 tests in total:

- Unit tests in each module (physics, sensors, fusion, control, telemetry, hardware).
- Integration tests in `tests/failures.rs`: message loss (10% drop), UDP loss, tamper (header, payload, byte before signature), replay rejection, signature boundary, GPS spike, GPS dropout, and honest IMU bias drift.
- Property tests in `tests/props.rs`: quaternion normalization, PID limits, telemetry round trip.
- Replay test in `tests/replay.rs`: serial IMU replay matches the original run.
- Clock tests in `tests/clock_skew.rs`: real clock within and beyond the 5 s window.

Run with `cargo test`. Lint with `cargo clippy`. Format check with `cargo fmt --check`.

## Benchmarks

Run `cargo bench`. Physics step and sign/verify are measured.

## Future work

- Extended Kalman filter for attitude and gyro bias (as a second `FusionEngine`).
- Real hardware interface (serial IMU/GPS, PWM motors).
- Wind and gust model.
- Multi-drone support.
- Richer CSV columns if needed for plotting.
