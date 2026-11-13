# Cyberbot MCU Tools

For passive rosbag recording, compact offline analysis, comparison, and explicit
`running`/`idle` service commands, see [EXPERIMENTS.md](EXPERIMENTS.md).
Recording never changes robot state or tuning parameters.

Analysis supports historical telemetry V1 (40 doubles, wheel-based position and
velocity errors) and current V2 (44 doubles, body-origin errors plus body position,
velocity, target position, and reference mode). The short digest shows available
`wheel_*` and `body_*` errors separately and V2 sample counts for HOLDING, DRIVING,
and SETTLING; wheel errors are never relabeled as body errors.

See [LQR_TUNING.md](LQR_TUNING.md) or the German
[LQR_TUNING_DE.md](LQR_TUNING_DE.md) for the model, every tuning parameter,
and their expected effect on the controller.

`configure` reads the base and wheel inertias from
`cyberbot_description/sdf/robot.sdf`, calculates the discrete LQR
gain matrix, and can atomically configure the MCU parameter server.

The coupled model uses separate left/right wheel and linkage masses together
with base pitch, roll, and yaw inertia. It produces four output rows: mean and
differential wheel torque, common fore-aft offset rate, and differential leg-height rate.

Build the workspace in `cyberbot_ros2/shell.nix`, then calculate a candidate
without modifying the robot:

```bash
ros2 run cyberbot_mcu configure --yaml-output lqr.yaml
```

With the micro-ROS agent running and the MCU available as `/mcu`, apply the
complete 48-parameter gain matrix plus `balance_pitch_rad` in one request. The MCU activates gains only
after it has received every gain:

```bash
ros2 run cyberbot_mcu configure --apply --yaml-output lqr.yaml
```

The tuner profile can also be passed to `configure`:

```bash
ros2 run cyberbot_mcu configure --profile docs/lqr_tuning/coupled_initial.yaml --yaml-output lqr.yaml
```

`balance_pitch_rad` is a signed manual reference, defaults to zero, and is
limited to +/-5 degrees. It is exposed by the tuner/TUI and included in the
configuration report. Manual MCU trim and complete gain updates are accepted
in IDLE or RUNNING, coherently on the next control snapshot. Flash persistence
is deferred until IDLE; rebooting earlier can discard the live edits. Large
live changes can cause abrupt outputs. Firmware using the
height roll contract must receive newly calculated gains; old persisted
differential-offset and 50-ms gains are intentionally not loaded.

The locomotion task remains IMU-driven. The solver defaults to `1/225 s`,
matching nominal 225 Hz DMP samples. `lqr.sample_period_s` is read-only on the
MCU and checked before gain transfer. Other IMU output rates require matching
`--sample-period-s` options on configure and tuner startup; the period is not
a live tuning knob.

`--q`, `--r`, `--rotational-damping`, and `--body-servo-time-constant`
override the calculation inputs. The command validates finite values and
discrete closed-loop stability before it contacts the MCU.

## Interactive Tuning

`lqr_tuner` exposes the values intended for runtime tuning as standard ROS
parameters: effective damping, body-servo lag, roll support stiffness/damping,
`balance_pitch_rad`, all twelve Q weights, and all four R
weights. Each parameter has a description and a valid floating-point range,
so other ROS tools can inspect and set them. Masses, pitch inertia, COM height,
wheel radius, gravity, and the nominal IMU sample period are fixed physical or
firmware properties; they cannot be changed through a profile or the TUI.

Start the node in one terminal:

```bash
ros2 run cyberbot_mcu lqr_tuner --profile docs/lqr_tuning/default.yaml
```

Open the terminal UI in another terminal:

```bash
ros2 run cyberbot_mcu lqr_tui --profile docs/lqr_tuning/default.yaml
```

The TUI uses up/down to select a value, `+`/`-` to adjust it, `e` for exact
numeric input, `g` to display the calculated gains, `l`/`s` to load/save the
selected profile, and `r` to refresh values from the node. Q and R weights
change logarithmically with `+`/`-`; physical parameters use a linear step.

Each press of `s` creates a new file next to the `--profile` path, for example
`default_v001_20261017_143025.yaml`. Versions increment across saves and TUI
restarts; existing profiles are never overwritten. The status line shows the
saved path, and `l` then reloads that latest snapshot. Restart with
`--profile PATH` to load a different saved profile.

Profiles contain inputs only, never stale calculated gains:

```yaml
parameters:
  model.body_servo_time_constant_s: 0.30
  balance_pitch_rad: 0.0
  cost.q.pitch: 150.0
  cost.r.torque_mean: 10.0
```

For simulation, `--auto-apply-simulation` debounces edits for 150 ms and
sends each stable candidate as 48 gains plus the pitch reference to `/mcu`:

```bash
ros2 run cyberbot_mcu lqr_tuner --auto-apply-simulation
```

This option deliberately has no robot-state gate because it is for simulation.
Do not use automatic closed-loop gain changes on physical hardware. For a
hardware candidate, retain the generated profile and explicitly use
`configure --apply --yaml-output` while the robot is idle.
