# Cyberbot MCU Tools

See [LQR_TUNING.md](LQR_TUNING.md) or the German
[LQR_TUNING_DE.md](LQR_TUNING_DE.md) for the model, every tuning parameter,
and their expected effect on the controller.

`configure` reads the base and wheel inertias from
`cyberbot_description/sdf/robot.sdf`, calculates the discrete LQR
gain matrix, and can atomically configure the MCU parameter server.

The body model intentionally contains only the SDF `base` link. Moving leg
and linkage masses are not included. The two wheel-link masses are summed.

Build the workspace in `cyberbot_ros2/shell.nix`, then calculate a candidate
without modifying the robot:

```bash
ros2 run cyberbot_mcu configure --yaml-output lqr.yaml
```

With the micro-ROS agent running and the MCU available as `/mcu`, apply the
complete 12-parameter gain set in one request. The MCU activates it only
after it has received every gain:

```bash
ros2 run cyberbot_mcu configure --apply --yaml-output lqr.yaml
```

`--q`, `--r`, `--rotational-damping`, and `--body-servo-time-constant`
override the calculation inputs. The command validates finite values and
discrete closed-loop stability before it contacts the MCU.

## Interactive Tuning

`lqr_tuner` exposes the values intended for runtime tuning as standard ROS
parameters: effective damping, body-servo lag, all six Q weights, and both R
weights. Each parameter has a description and a valid floating-point range,
so other ROS tools can inspect and set them. Masses, pitch inertia, COM height,
wheel radius, gravity, and the 50 ms control period are fixed physical or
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

Profiles contain inputs only, never stale calculated gains:

```yaml
parameters:
  model.body_servo_time_constant_s: 0.30
  cost.q.wheel_pitch: 150.0
  cost.r.wheel_torque: 10.0
```

For simulation, `--auto-apply-simulation` debounces edits for 150 ms and
sends each stable candidate as one complete set of twelve gains to `/mcu`:

```bash
ros2 run cyberbot_mcu lqr_tuner --auto-apply-simulation
```

This option deliberately has no robot-state gate because it is for simulation.
Do not use automatic closed-loop gain changes on physical hardware. For a
hardware candidate, retain the generated profile and explicitly use
`configure --apply --yaml-output` while the robot is idle.
