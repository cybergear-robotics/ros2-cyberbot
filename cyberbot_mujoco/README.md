# Cyberbot MuJoCo

MuJoCo is the simulation backend provided by this workspace.
It executes `cyberbot_balance/CyberbotController` through a small synchronous
ros2_control hardware adapter. There is no second balancing implementation.

## Build and Start

Keep the firmware repository next to this ROS repository for the existing
`cyberbot_balance` symlink. Enter `nix-shell` in the ROS repository:

```bash
cyberbot-build
ros2 launch cyberbot_mujoco mujoco.launch.py headless:=false paused:=true
```

The native viewer has a tracking camera; drag with the left/right mouse buttons
to rotate/move and scroll to zoom. `headless:=true` requires no graphics context.
The launch defaults to headless, balancing disabled, and physics running unless
`paused:=true` is supplied. A disabled controller does not keep an unstable robot
upright: it can fall. For a bounded, unregulated headless smoke test:

```bash
ros2 launch cyberbot_mujoco mujoco.launch.py headless:=true realtime:=false duration_s:=2.0
```

Load a candidate into the **simulation only**, while paused:

```bash
ros2 run cyberbot_balance configure --mcu-node /sim/balance_controller --apply --yaml-output /tmp/cyberbot-sim-gains.yaml
ros2 param set /sim/balance_controller enabled true
ros2 service call /sim/simulator/resume std_srvs/srv/Trigger '{}'
```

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
| `/sim/balance_controller` | Shared controller parameters; defaults disabled |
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
colcon test --packages-select cyberbot_balance cyberbot_mujoco cyberbot_description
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

An initial isolated two-second run with the existing default gains produced
brief nonzero wheel effort but fell to approximately 90 degrees pitch. This was
not a successful balance validation or a gain optimization. Use the controller
status topic to distinguish latched safety shutdowns from continued regulation
before diagnosing or tuning the plant.
