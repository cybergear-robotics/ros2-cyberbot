# Cyberbot MuJoCo

MuJoCo is the simulation backend provided by this workspace.
It executes `cyberbot_controller/CyberbotController` through a small synchronous
ros2_control hardware adapter. There is no second balancing implementation.

## Build and Start

The `cyberbot_controller` package is part of this workspace; no firmware checkout
is needed for simulation. Enter `nix-shell` in the ROS repository:

```bash
cyberbot-build
ros2 launch cyberbot_mujoco mujoco.launch.py
```

The launch calculates the default LQR bundle from the installed SDF, loads all
48 gains into `/sim/balance_controller`, enables that controller and starts
physics. It never contacts `/mcu`.

The native viewer has a tracking camera: drag normally with the left/right mouse
buttons to rotate/move and scroll to zoom. Hold **Ctrl** and left-drag directly on
a robot body to push it in the camera plane. The selected point and force are
visualized while dragging; release the button to remove the force. Mouse forces
are bounded to 60 N and induced torque to 10 Nm. `headless:=true` requires no
graphics context and consequently has no mouse perturbation.

Run keyboard driving in a second terminal after starting the simulation:

```bash
ros2 run cyberbot_mujoco keyboard_teleop
```

The wrapper publishes `geometry_msgs/msg/TwistStamped` to
`/sim/balance_controller/cmd_vel` and uses simulation time. The controller
treats a command as zero after 0.5 seconds without another key event; hold or
repeat a movement key to keep driving. The standard `teleop_twist_keyboard`
keys control forward velocity and yaw. For a non-default simulation namespace,
set the complete target topic explicitly, for example:

```bash
CYBERBOT_CMD_VEL_TOPIC=/test/balance_controller/cmd_vel \
  ros2 run cyberbot_mujoco keyboard_teleop
```

This simulation command does not publish the unstamped `/cmd_vel` consumed by
the physical ESP node.
The same overlay shows the balance controller state, fault reason, numeric core
result, and current pitch/roll in degrees. An attitude shutdown is displayed as
`faulted / attitude`; the controller behavior itself is unchanged.
The launch defaults to the graphical viewer, balancing enabled, and physics
running. For a bounded headless smoke test:

```bash
ros2 launch cyberbot_mujoco mujoco.launch.py headless:=true realtime:=false duration_s:=2.0
```

To load a custom candidate instead of the calculated default, start paused and
configure the **simulation only**:

```bash
ros2 launch cyberbot_mujoco mujoco.launch.py paused:=true
ros2 run cyberbot_controller configure --mcu-node /sim/balance_controller --apply --yaml-output /tmp/cyberbot-sim-gains.yaml
ros2 service call /sim/simulator/resume std_srvs/srv/Trigger '{}'
```

Reproducible tuning candidates belong in a tuner profile. A profile name is
resolved below this package's `config/` directory; an absolute path can also be
used. The level stationary profile contains a fore/aft reference and Q/R weights:

```bash
ros2 launch cyberbot_mujoco mujoco.launch.py tuning_profile:=tuning.yaml
```

### Level balance and undisturbed baseline

With the workspace sourced, estimate whether a **level** base can bring the
exported robot's center of mass over the axle at neutral leg height:

```bash
python -m cyberbot_mujoco.equilibrium
```

After exporting a new description, preview the calibration for an existing profile:

```bash
python -m cyberbot_mujoco.equilibrium \
  --scene cyberbot_description/mjcf/scene.xml \
  --profile cyberbot_mujoco/config/tuning.yaml
```

Add `--write` to update only `parameters.balance_offset_m` in that file. An invalid
profile or an unreachable offset leaves the file unchanged. No ROS node is contacted.

This checks reachable common linkage offsets around neutral using the shared
kinematics. `offset_m` uses the controller convention, whereas `base_x_from_axle_m`
is measured along MuJoCo world +X. The estimate uses wheel centers, not simulated
ground contact forces; it neither changes the start pose nor configures a controller.

The profile `tuning.yaml` uses the estimated offset with a zero pitch reference.
`parameters.balance_offset_m` is a `cyberbot_controller` ROS controller startup
parameter; MuJoCo also uses it for the initial linkage positions. Profiles without
it retain the zero-offset default. The MCU parameter interface is unchanged.

Run the same no-command, no-pulse scenario first with defaults and then with a
simulation profile. Use a free ROS domain and a writable output directory:

```bash
ROS_DOMAIN_ID=196 ROS_LOCALHOST_ONLY=1 ros2 launch cyberbot_mujoco mujoco.launch.py \
  headless:=true realtime:=false duration_s:=6 stationary_start_s:=1 \
  metrics_path:="$PWD/build/stationary-default.json"
ROS_DOMAIN_ID=196 ROS_LOCALHOST_ONLY=1 ros2 launch cyberbot_mujoco mujoco.launch.py \
  headless:=true realtime:=false duration_s:=6 stationary_start_s:=1 \
  metrics_path:="$PWD/build/stationary-profile.json" \
  tuning_profile:="$PWD/cyberbot_mujoco/config/tuning.yaml"
```

Check `controller_state` and compare the `stationary` blocks: maximum horizontal
drift from the first sample, peak and final horizontal speed, signed mean and peak
absolute tilt, and RMS angular rates. These are measurements from simulation time
1 s through 6 s. To reproduce an unshifted start while keeping the same controller
reference, add `start_at_balance_offset:=false` and extend the run with
`stationary_start_s:=10 duration_s:=15`.

Run the stationary behavior regressions with the package tests:

```bash
colcon test --packages-select cyberbot_mujoco --return-code-on-test-failure
```

The two cases use `tuning.yaml` without a command or pulse. They measure from
1–6 s with the calibrated start and 10–15 s with the unshifted start. Both enforce
at most 1 cm drift, 2 cm/s peak speed, 1° absolute pitch and roll, and RMS pitch
and roll rates of 0.02 and 0.08 rad/s respectively. The unshifted case also limits
the whole-run excursion to 10 cm and absolute pitch and roll to 5°. These are
simulation regression limits, not hardware acceptance limits.

### Reproducible disturbance and stationary optimization

A visible run can apply a world-frame force pulse to the base. This is the
repeatable equivalent of a ball impact; force times duration is the impulse.
The following example applies `10 N * 0.08 s = 0.8 Ns` in the forward direction
and writes recovery metrics:

```bash
ros2 launch cyberbot_mujoco mujoco.launch.py \
  duration_s:=6 disturbance_start_s:=1 disturbance_duration_s:=0.08 \
  disturbance_force_n:=10,0,0 metrics_path:=/tmp/cyberbot-impact.json \
  tuning_profile:=tuning.yaml
```

The simulation-only optimizer uses CMA-ES in logarithmic parameter space,
evaluates the positive and negative pulse, and writes a new profile without
overwriting the input. A parallel unattended run can use a population of eight:

```bash
ros2 run cyberbot_mujoco optimize_stationary \
  --profile "$(ros2 pkg prefix cyberbot_mujoco)/share/cyberbot_mujoco/config/tuning.yaml" \
  --output /tmp/stationary_optimized.yaml --headless \
  --generations 20 --population 8 --workers 4
```

Workers receive distinct ROS domains. Without `--headless`, one serial viewer
shows every direction; replay the final profile visibly after a parallel run.
`--iterations` remains an alias for `--generations`.
The stationary search requires a zero pitch reference and leaves the profile's
fore/aft reference fixed. It optimizes the controller settings, not the pose targets.

The objective combines travelled path, final displacement, settling time,
pitch/roll RMS, angular-rate RMS and peaks, peak tilt and oscillation reversals. Settling
requires 0.5 continuous seconds below the angle, angular-rate and velocity
thresholds; candidates above 15 degrees or without a running controller are
rejected. Use `--axis y` and explicitly select roll-related Q/R parameters for a
lateral roll test. Parameters remain within a factor of ten of the starting
weights. The JSON report stores every candidate and whether it became a new best.
Results remain simulation candidates and are never applied to `/mcu`.

### Video recording

Set `video_output` to encode the MuJoCo camera and status overlay directly as an
H.264 MP4. Frames follow simulation time, so a non-real-time run still produces
a correctly timed video:

```bash
ros2 launch cyberbot_mujoco mujoco.launch.py \
  tuning_profile:=tuning.yaml duration_s:=6 \
  disturbance_start_s:=1 disturbance_force_n:=10,0,0 \
  video_output:=build/impact.mp4
```

Recording also works without a display. In this mode an EGL offscreen context is
created only for the requested video:

```bash
ros2 launch cyberbot_mujoco mujoco.launch.py \
  headless:=true realtime:=false duration_s:=6 \
  disturbance_start_s:=1 disturbance_force_n:=10,0,0 \
  video_output:=build/impact-headless.mp4 \
  video_width:=1200 video_height:=900 video_fps:=60
```

The output directory must already exist and be writable. Width and height must
be even; FPS is limited to 240. FFmpeg must be available (the provided Nix shell
includes it). Headless runs without `video_output` do not initialize EGL and
remain the fastest option for optimization.

After resuming, verify that regulation actually started:

```bash
ros2 topic echo --once /sim/balance_controller/status
```

The report must say `state: running`. `disabled` usually means reset disabled the
controller; `unconfigured` means no complete gain bundle was accepted.

The solver's reduced-model stability check is not a guarantee that this physical
plant balances. These are explicit simulation commands, not a hardware workflow.
The configurator still defaults to the physical `/mcu` if `--mcu-node` is omitted.
No tool in this package discovers or configures physical robot nodes.

```bash
ros2 service call /sim/simulator/pause std_srvs/srv/Trigger '{}'
ros2 service call /sim/simulator/reset std_srvs/srv/Trigger '{}'
```

Reset is queued, restores the neutral physical state and servo targets, clears
controller references, and disables balancing. It preserves monotonically
increasing `/clock`; re-enable explicitly after reset. Gains are retained.
Run only one `/clock`-publishing simulator per ROS domain. Tests use isolated
localhost DDS domains. The launch namespace must be `/sim` or a descendant.

## Interfaces

| Endpoint | Meaning |
| --- | --- |
| `/sim/controller_manager` | Standard ros2_control manager/services |
| `/sim/balance_controller` | Shared controller parameters; defaults enabled with calculated gains |
| `/sim/balance_controller/status` | Actual disabled/waiting/running/faulted state and reason |
| `/sim/balance_controller/cmd_vel` | Stamped forward/yaw reference |
| `/sim/imu/data` | Body-frame simulated IMU |
| `/sim/joint_state` | All ten measured active/passive joint states |
| `/sim/truth/odom` | Ground-truth CAD base pose/velocity, not estimator input |
| `/sim/simulator/{pause,resume,reset}` | Simulation-only Trigger services |
| `/clock` | Simulation time |

Physics runs at 1800 Hz, exactly eight substeps per 225 Hz control update. The
single simulation owner performs read, controller update, write and physics steps.
Positions drive bounded, damped MuJoCo servos; `write()` never overwrites qpos or
qvel. Wheels use torque actuators bounded to +/-4 Nm. Linkage target slew is
limited to 30 rad/s. `realtime:=false` removes wall-clock pacing; for interactive
ROS tuning use the default real-time pacing to avoid transport lag at high speed.

## Model and Assumptions

`generate_model` reads the checked-in or installed Cyberbot SDF and STL assets,
without Onshape credentials. All eleven bodies, full inertia tensors and COMs,
ten hinge coordinates, and the total 5.21171 kg mass are preserved. Neutral angles
come from `model_kinematics`, linked to the actual shared C core.

Each five-bar loop has a 3D point-connect equality between the straight lower
link's distal end and the existing wheel-carrying housing. Parallel hinge axes
provide the planar structure. The inferred axial mating offset is 58 mm from
the wheel-joint origin, yielding housing-local z=-23 mm. Rounded CAD rotations
and the inferred axial offset are tested but still require CAD/hardware validation.
No housing mass is duplicated and no passive joint is actuated.

Mesh visuals are massless/non-colliding. Cylinders approximate tires (85 mm
radius), and a box approximates the base collision. Link self-collision is not
modelled. Friction, damping, servo gains and force limits in `config/model.yaml`
are explicit assumptions, not identified motor/tire properties. A YAML override
can be passed with `model_config:=/absolute/path/overrides.yaml`.

The controller's read-only `model_housing_compensation: true` selects the verified
SDF/MuJoCo convention: left rear-branch rate minus pitch rate, right front-branch
rate minus pitch rate. The ESP/default convention remains unchanged. This option
is set explicitly only in the MuJoCo configuration; it is not an automatic
hardware calibration or a claim of closed-loop stability.

## Verification

```bash
colcon test --packages-select cyberbot_controller cyberbot_mujoco cyberbot_description
colcon test-result --test-result-base build/cyberbot_mujoco --verbose
```

Tests cover inertias/transforms, neutral and swept closure, floor loading, free
fall, bounded dynamic actuators, IMU mapping, no-slip compensation, native
read/write behavior, isolated ROS broadcasters and lifecycle, reset/pause,
monotonic clock, headless execution, and the installed launch entrypoint.

The Nix environment pins C++ and Python MuJoCo together. A custom bridge is used
because the inspected MoveIt bridge revision uses an incompatible ResourceManager
API; no third-party source is vendored. A newer released bridge is a possible
future replacement once its MuJoCo vendor dependencies are reproducibly packaged.

Successful smoke/geometry tests are not successful balancing. Motor response,
sensor delay/noise, model identification, timestep convergence, and bounded
closed-loop perturbation tests are needed before transferring optimized gains to
hardware. Nothing here authorizes automatic physical gain changes or flashing.

An isolated reproduction without a gain bundle reported `unconfigured`, commanded
exactly 0 Nm, exceeded 38 degrees pitch after roughly 0.6 s and then lay near 90
degrees. With the default calculated gains correctly applied, the same neutral
start remained below 0.30 degrees pitch for 10 s and stayed `running`; however,
wheel speed drifted to roughly 0.081 m/s, so this is not yet a stationary-balance,
perturbation, or hardware-transfer validation. Use the controller status topic to
distinguish configuration errors and latched safety shutdowns from regulation.
