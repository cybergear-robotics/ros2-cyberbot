# Cyberbot MCU Tools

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

`--q`, `--r`, `--sample-period`, `--com-height`, `--wheel-radius`,
`--rotational-damping`, and `--body-servo-time-constant` override the
calculation inputs. The command validates finite values and discrete
closed-loop stability before it contacts the MCU.
