# Cyberbot Balance Tuning Tools

These tools live in `esp-cyberbot/components/balance/tuning/`. The ROS package
is `cyberbot_balance`, exposed in the ROS workspace by its `cyberbot_balance`
symlink to this component. Python imports use the top-level `tuning` module.

See the [LQR reference](lqr.md) for the model and controller parameters.

`configure` reads the base and wheel inertias from
`cyberbot_description/mjcf/robot.xml`, calculates the discrete LQR
gain matrix, and can atomically configure the MCU parameter server.

The coupled model uses separate left/right wheel and linkage masses together
with base pitch, roll, and yaw inertia. It produces four output rows: mean and
differential wheel torque, common fore-aft offset rate, and differential leg-height rate.

Enter `nix-shell` in `ros2-cyberbot` and build with
`cyberbot-build --packages-select cyberbot_balance`, then calculate a candidate
without modifying the robot:

```bash
ros2 run cyberbot_balance configure --yaml-output lqr.yaml
```

With the micro-ROS agent running and the MCU available as `/mcu`, apply the
complete 48-parameter gain matrix plus `balance_pitch_rad` in one request. The MCU activates gains only
after it has received every gain:

```bash
ros2 run cyberbot_balance configure --apply --yaml-output lqr.yaml
```

Pass your own tuner profile (see the example below) to `configure`:

```bash
ros2 run cyberbot_balance configure --profile ./profile.yaml --yaml-output lqr.yaml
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

Start the node in one terminal (without `--profile` it uses defaults):

```bash
ros2 run cyberbot_balance lqr_tuner
```

Open the terminal UI in another terminal:

```bash
ros2 run cyberbot_balance lqr_tui
```

The TUI uses up/down to select a value, `+`/`-` to adjust it, `e` for exact
numeric input, `g` to display the calculated gains, `l`/`s` to load/save the
selected profile, and `r` to refresh values from the node. Q and R weights
change logarithmically with `+`/`-`; physical parameters use a linear step.

To enable load/save, create `profile.yaml` from the example below and start
the TUI with `--profile ./profile.yaml`. Each press of `s` saves a new version
next to that path. Versions increment across saves and TUI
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
sends each stable candidate as 48 gains plus the pitch reference. Explicitly
select the simulation controller, since the tool's default target remains `/mcu`:

```bash
ros2 run cyberbot_balance lqr_tuner --mcu-node /sim/balance_controller --auto-apply-simulation
```

This option has no robot-state gate and does not enable the simulation controller.
Do not use automatic closed-loop gain changes on physical hardware. For a
hardware candidate, retain the generated profile and explicitly use
`configure --apply --yaml-output` while the robot is idle.

## Hardware Safety

Physical tuning requires explicit user approval and a mechanically secured robot.
Before applying gains in IDLE, verify `/mcu`, `/running`, `/idle`, measurement
topics, and `/diagnostics`; require the state and all required motor diagnostics
to be OK. Keep the YAML report and measurement data for each approved run.
Use a bounded run duration and stop immediately on excessive pitch, wheel speed
or travel, unexpected effort, lost telemetry, or operator concern. Always call
`/idle` after a run, including on errors or interruption, and confirm success.

## Python Tests

From `ros2-cyberbot` inside its `nix-shell`, run the migrated suite without
contacting hardware:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH="$PWD/cyberbot_balance:$PYTHONPATH" python -m pytest cyberbot_balance/test/test_*.py
```

The solver and profile tests do not require a running MCU. Plugin autoload is
disabled because this suite does not need the Nix ROS environment's
`launch_testing` plugin.
