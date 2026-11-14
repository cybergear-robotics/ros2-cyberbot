# Cyberbot ROS 2 Workflow

## Environment

- Enter the ROS 2 Jazzy environment with `nix-shell` from this directory.
- Build workspace packages with `colcon build`
  and source `install/local_setup.bash` before invoking workspace executables.
- The micro-ROS MCU node is `/mcu`.

## MuJoCo Simulation

- `cyberbot_mujoco` is the ROS workspace's simulation backend.
- Start with `ros2 launch cyberbot_mujoco mujoco.launch.py`; the viewer is the default.
  The standard launch calculates default gains, enables `/sim/balance_controller`,
  and runs physics. Use `paused:=true` to load a custom candidate before stepping.
  Simulation startup must never change or discover `/mcu` parameters.
- Simulation targets `/sim/balance_controller`, never the default physical `/mcu`.
  Always pass `--mcu-node /sim/balance_controller` when using the tuning tools.
- Simulation pause/reset/resume services are under `/sim/simulator/`; reset disables
  balancing and requires explicit re-enable. Only one simulator owns `/clock` per domain.
- `/sim/balance_controller/status` reports actual controller state and fault reason;
  `enabled=true` and lifecycle-active alone do not establish that balancing is running.
- MuJoCo explicitly enables read-only `model_housing_compensation`; the ESP default
  convention remains unchanged. Servo, friction and contact parameters are model assumptions.
- Tests: `colcon test --packages-select cyberbot_balance cyberbot_mujoco cyberbot_description`.
  Model and isolated DDS integration tests require the Nix-provided MuJoCo environment.
- An unconfigured run falls with zero commanded torque. A correctly applied default
  gain set held the exact neutral start for 10 s but drifted; do not report robust,
  stationary, or hardware-transfer validation merely because that run and the
  smoke/geometry tests pass.

## MCU Interfaces

### LQR Configuration

- Calculate gains without changing the robot:

  ```bash
  ros2 run cyberbot_balance configure --yaml-output lqr.yaml
  ```

- Apply a complete calculated gain set:

  ```bash
  ros2 run cyberbot_balance configure --apply --yaml-output lqr.yaml
  ```

- `configure` reads base mass plus pitch, roll, and yaw inertia; both wheel
  masses; and both linkage masses from `cyberbot_description/sdf/robot.sdf`.
- The MCU exposes forty-eight `lqr.k.*` double parameters for a coupled
  four-by-twelve gain matrix. The configurator sends
  them in one `SetParameters` request because micro-ROS does not implement
  `SetParametersAtomically`. Firmware accepts and activates gains only after
  receiving the complete set.
- The fourth LQR output controls differential leg height, not differential
  fore-aft offset. State indices 0/2 are `body_position`/`body_velocity`
  (sagittal base origin, not wheels or CoM). Gains use NVS key `lqr_body_v4`, including their nominal
  sample period. Old offset-based/50-ms gains are not reused. `/running` fails
  without an accepted set. Old `cost.q.forward_*` profiles are rejected; the
  gain-name change identifies the contract without an additional parameter.
- Body projection is `p = s + offset*cos(pitch) - H_base*sin(pitch)` with
  `H_base = 0.12510979 - 0.108809 m` (attachment height, not CoM).
  `body_position` is saved holding-position error only in HOLDING, never an
  integrated driving path. Velocity/settling suppresses position error.
  The solver requires stable HOLDING poles and eleven stable reduced
  velocity/settling poles, excluding the intentional translation pole at 1.
- `balance_pitch_rad` is a separate double parameter (default zero, +/-5
  degrees). It changes the LQR reference, not IMU calibration or attitude
  safety checks. Firmware accepts manually requested changes in `IDLE` or
  `RUNNING`; bundled gains/trim activate coherently for each control cycle.
  Persistence is deferred until `IDLE`. The configurator sends it with the
  48 gains (49 parameters total); tuner edits alone do not change hardware.
  This capability does not authorize automatic hardware gain tuning or
  unapproved live experiments; retain the safety workflow below.
- Locomotion remains IMU-notification-driven. The default solver period is
  `1/225 s`, matching nominal DMP output. The MCU exposes read-only
  `lqr.sample_period_s`; configure and simulation auto-apply check it before
  sending gains. For another DMP rate, set matching `--sample-period-s` at
  configure/tuner startup. Real execution intervals remain measured.
- Always store a YAML report for a gain set that is applied to hardware.

### Robot State Services

- `/running` has type `std_srvs/srv/Trigger` and changes the MCU from `IDLE`
  to `RUNNING`. It fails unless the MCU is idle.
- `/idle` has type `std_srvs/srv/Trigger` and changes the MCU from `RUNNING`
  to `IDLE`. It fails unless the MCU is running.
- Invoke services with `ros2 service call /running std_srvs/srv/Trigger '{}'`
  and `ros2 service call /idle std_srvs/srv/Trigger '{}'`.

### Measurement Topics

- `/imu/data` (`sensor_msgs/msg/Imu`): pitch orientation measurement.
- `/odom` (`nav_msgs/msg/Odometry`): wheel position and velocity.
- `/joint_state` (`sensor_msgs/msg/JointState`): joint positions, velocities,
  and reported efforts.

### Diagnostics

- `/diagnostics` has type `diagnostic_msgs/msg/DiagnosticArray`. Inspect the
  current report with:

  ```bash
  ros2 topic echo /diagnostics
  ```

- Every `DiagnosticStatus` has `hardware_id: mcu`, a severity level (`0` OK,
  `1` WARN, `2` ERROR), a human-readable `message`, and string key-value
  pairs. Never infer health from a fixed status-array position; select entries
  by `status.name`.
- `state` is the system health report. Its values are `state`, `error_count`,
  and `error_mask`; when unhealthy its message lists active MCU errors.
- Each motor reports under `joint/ID-<CAN-ID>`. Its values are `can_id`,
  `status_fault`, `fault_mask`, `warning`, `temperature`, `no_response`, and
  `status_stale`. An error level means missing/stale motor feedback or a motor
  fault; a warning level indicates a motor warning.
- `battery` reports battery communication, low-voltage, or latched discharge
  overcurrent conditions. `overcurrent_alarm` indicates the latched fault and
  `overcurrent_limit_a` reports the configured threshold (default 2 A). An
  overcurrent alarm logs an error, changes RUNNING to IDLE, and blocks further
  RUNNING requests until MCU restart. Alarm polling defaults to 500 ms; this is
  not a hardware current cutoff. The old `cold_boot` value is removed.
- `transport/can` exposes CAN transmit throughput and pressure through
  `tx_complete_rate_hz`, `tx_queue_in_use`, `tx_queue_high_watermark`, and
  `tx_queue_depth`. A warning means the transmit queue reached its capacity.
- `performance/imu`, `performance/locomotion`, and `performance/can_tx`
  contain interval statistics: `rate_hz`, `execution_us_avg`, and
  `execution_us_max`. Use them to detect control-rate loss or execution-time
  regressions during a tuning run.
- While RUNNING, `control/linkage_mean` and `control/linkage_height` expose
  `position_m`, `target_m`, `rate_raw_abs_max_mps`,
  `rate_filtered_abs_max_mps`, `rate_requested_abs_max_mps`, `rate_limit_mps`,
  `saturation_fraction`, and `feedback_age_ms_max`. Maxima and the rate-limit
  saturation fraction cover the preceding diagnostic window, not just one
  downsampled ROS message. Feedback ages are MCU receipt ages, not motor-side
  acquisition timestamps.

## Hardware LQR Safety Workflow

1. Do not start a physical tuning attempt without explicit user approval and a
   mechanically secured robot.
2. Confirm that `/mcu`, `/running`, `/idle`, the measurement topics, and
   `/diagnostics` are available before changing parameters. Require the
   `state` and every required `joint/ID-*` diagnostic to be level `OK`.
3. Keep the robot in `IDLE` while calculating and applying gains.
4. Record the YAML gain report and measurement data for every hardware run.
5. Start a run only through `/running`; require a successful service response.
6. Use a bounded test duration and stop immediately on excessive pitch, wheel
   speed, wheel travel, unexpected effort, lost telemetry, or any operator
   concern.
7. Always call `/idle` after a run, including after an error or interrupted
   experiment. Confirm a successful service response.
8. Do not automate closed-loop gain changes on physical hardware. Evaluate
   candidate gains offline first, then apply one explicitly approved set.

## Tuning Records

- Experiment CLI: `ros2 run cyberbot_balance experiment record --duration 30
  --profile PROFILE --report GAIN_REPORT --note CONDITIONS`. Start recording
  before the operator starts RUNNING; it is strictly passive and never calls
  `/running`, `/idle`, or parameter setters, including on timeout or errors.
- `experiment running` and `experiment idle` are separate explicit service calls,
  not part of recording or analysis routines. The operator controls run duration
  and stops manually. Do not start a hardware run without explicit approval.
- Use `ros2 run cyberbot_balance experiment analyse latest` for a short digest,
  `experiment compare latest previous` for deltas. Read the generated
  `summary.json`/`summary.md` and `run.json` only as needed; do not dump raw bags
  into context. Pass legacy JSONL paths explicitly. See
  `cyberbot_balance/EXPERIMENTS.md` for the full workflow. This ROS package is
  a symlink to `../esp-cyberbot/components/balance`; Python imports use `tuning`.

- Keep tuning artifacts under `docs/lqr_tuning/` using a timestamped YAML
  report and the matching recorded data.
- After each run, record Q/R values, model inputs, gains, start conditions,
  observed metrics, and the decision to retain or reject the candidate.
- Improve this workflow only when a repeated, verified operational finding
  justifies the change; retain the safety rules above.
