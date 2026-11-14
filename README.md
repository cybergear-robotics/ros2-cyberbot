# CyberBot ROS2

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Maintenance](https://img.shields.io/badge/Maintained%3F-yes-green.svg)](https://github.com/cybergear-robotics/ros2-cyberbot/activity)
[![ROS_2](https://img.shields.io/badge/ROS_2-Jazzy-orange.svg)](https://docs.ros.org/en/jazzy/index.html)

This repository provides the integration of the Cyberbot in ROS2. In contains a 
custom controller for ros2_controll controller, which balances the robot. Furthermore,
the robot can be simulated in MuJoCo.

## Balance Tools

The ROS package `cyberbot_balance` is provided by the `cyberbot_balance` symlink
to `../esp-cyberbot/components/balance`. Keep the ESP and ROS repositories next
to each other. Python tools use the top-level `tuning` module; there is no
separate Python package named `cyberbot_balance`.

Enter `nix-shell` here and run `cyberbot-build --packages-select cyberbot_balance`.
Calculate a candidate without changing hardware:

```bash
ros2 run cyberbot_balance configure --yaml-output lqr.yaml
```

See [TUNING.md](cyberbot_balance/TUNING.md) for tools and hardware safety,
[EXPERIMENTS.md](cyberbot_balance/EXPERIMENTS.md) for passive recording and
analysis, and [LQR_TUNING.md](cyberbot_balance/LQR_TUNING.md) for the model.
Hardware experiments require explicit approval and a secured robot; recording
never starts or stops the robot or applies parameters.

The `cyberbot_balance/CyberbotController` ros2_control plugin executes the same C core as the
firmware. It replaces the previous height controller and `diff_drive_controller`,
commands four linkage positions and two wheel efforts, and starts disabled.
See [the adapter documentation](cyberbot_balance/ros/README.md) for its interfaces,
gain-transfer workflow, and simulation limitations.


## MuJoCo

An additional MuJoCo backend models the closed five-bar linkages and uses the
same `cyberbot_balance` controller. In this repository's `nix-shell`:

```bash
cyberbot-build
ros2 launch cyberbot_mujoco mujoco.launch.py
```

The simulation is isolated under `/sim`, starts with balancing disabled, and
provides IMU, joint states, truth odometry, pause/reset services and `/clock`.
See [cyberbot_mujoco/README.md](cyberbot_mujoco/README.md) for model assumptions,
headless tests, explicit simulation-only gain configuration and diagnostics.
The existing default gains have not demonstrated stable balancing in this plant.

# SDF-Format

The robot description is stored in SDF-format, which is transformed into URDF by the `robot_state_publisher`.
More information about that in [`sdfformat_urdf`](https://github.com/ros/sdformat_urdf/tree/rolling/sdformat_urdf).

## Auto-generating robot description

The robot is designed in onshape and the tool [`onshape-to-robot`](https://onshape-to-robot.readthedocs.io/en/latest/index.html) is
used in order to automatically generate the `robot.sdf` file. The generated file needs to be extended by further XML blocks:

* The `<ros2_control>` block describes the robot's actuated and passive joints.
* The IMU sensor definition is embedded in the `<link name="base">` and is used by the simulation model.

# Kinematic Loop
Each wheel is connected to the base through a five-bar linkage. The current CAD
export leaves the distal joints unclosed. The old controller drove passive
joint positions to animate that structure; this is not a valid dynamic model
for balance tuning. Passive joints are now state-only, not extra actuators.

Before enabling simulated balancing, repair and validate the closed-chain plant,
initialize its neutral pose coherently, and reconcile the documented housing-rate
conventions. The controller stays disabled by default; successful builds and
interface tests do not validate the simulation dynamics. `onshape-to-robot`
provides support for [kinematic loops](https://onshape-to-robot.readthedocs.io/en/latest/kinematic_loops.html),
but physics-backend support must also be verified.

# State of the work

![Onshape Screenshot](docs/onshape.png)
