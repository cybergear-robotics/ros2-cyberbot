# Mapping and localization

The first stage uses wheel odometry and IMU gyro data in `robot_localization`,
then a 2D laser in `slam_toolbox`. It does not start drivers, teleoperation,
Nav2 motion controllers, or MCU state transitions. The D435 is not fused into
localization yet; its cloud can be visualized, but obstacle avoidance and visual
odometry require a separate configuration.

## Prerequisites

Enter `nix-shell` after updating the workspace. The shell supplies
`robot_localization`, `slam_toolbox`, and `nav2_map_server` and builds the workspace.
The devcontainer installs the same packages when rebuilt.
SLLIDAR, micro-ROS and RealSense drivers must be provided separately as before.

Before using hardware, verify these contracts from recorded or live messages:

- `/odom`: `nav_msgs/msg/Odometry`, frame `odom`, child `base_footprint`;
  planar velocities in m/s. The EKF uses forward and lateral velocity, not pose.
  Lateral zero is a nonholonomic constraint: do not report it as highly precise
  if appreciable side slip occurs.
- `/imu/data`: `sensor_msgs/msg/Imu`, calibrated `base_link` axes, actual angular
  velocity in rad/s and meaningful angular-velocity covariance. The EKF uses gyro
  Z, not absolute yaw or acceleration. The default `body_pose` path additionally
  requires valid, fresh calibrated orientation, with a valid quaternion and
  `orientation_covariance[0] != -1`, to generate body/laser TF. Missing gyro fields must not look like
  precise zero measurements. Actual firmware support is not proven by this repo.
- `/scan`: `sensor_msgs/msg/LaserScan`, frame `laser`, valid acquisition stamps.
- `/joint_states`: measured model-space joints for robot state and body pose.
- All devices must use the same ROS time basis with realistic covariances and
  bounded latency. Check TF at measurement time, not just the latest transform.

Measure laser/camera mounts and check IMU axes, wheel radius and track width.
The current camera mount is provisional. This initial 2D stack requires a
near-level, effectively fixed body/linkage posture during initialization,
mapping and localization. SLAM Toolbox caches the laser's offset relative to
`base_footprint` when first seeing it; subsequent posture-dependent offsets are
not compensated merely by publishing accurate `body_pose` TF. Additionally,
a tilted 2D scan is not a horizontal floor slice. Appreciable pitch or linkage
motion therefore requires a separately validated sensor-processing approach;
this stack is not yet validated for normal balancing motion. Evaluate these
limitations with recorded data before driving.

## RPi and PC deployment

The development setup uses the Yocto RPi only for the hardware-facing drivers.
The PC runs the complete mapping/localization application:

| RPi (Yocto) | PC / notebook (Jazzy workspace) |
| --- | --- |
| micro-ROS agent connected to the MCU | `robot_state_publisher` and `body_pose` |
| SLLIDAR driver | Laser/body mounting TF and planar EKF |
| RealSense driver and camera mounting/internal TF | SLAM mapping or saved-map localization |
| No EKF, SLAM or RViz | RViz and map saving |

The MCU itself continues to run balancing/control and its safety logic.
`init.launch.py` starts only the three driver launches on the RPi; the camera
launch also publishes its provisional mount TF. Do not start navigation or
`description.launch.py` on the RPi in this setup.

On both machines, use the same `ROS_DOMAIN_ID` (for example `42`), compatible
ROS 2 Jazzy/DDS settings, working cross-host discovery, and synchronized system
clocks. Do not restrict discovery to localhost. On the RPi, source the installed
Yocto ROS environment and application workspace, then run:

```bash
export ROS_DOMAIN_ID=42
ros2 launch cyberbot_bringup init.launch.py
```

If Yocto already starts those drivers as services, keep those services instead
of launching a second instance. No Nix shell is needed on the RPi.

## Build a map

On the PC, enter the workspace and start the complete application:

```bash
nix-shell
export ROS_DOMAIN_ID=42
ros2 launch cyberbot_bringup navigation.launch.py rviz:=true
```

Keep the default `description:=true`: the PC needs to calculate body pose and
publish robot TF from the RPi's `/joint_states` and `/imu/data`. This launch does
not start any sensor drivers and does not require those drivers installed on
the PC. Sensor data must be visible across the network; check `/scan`, `/odom`,
`/imu/data`, and `/joint_states` with `ros2 topic list` on the PC.

Only if a separate description instance already runs on the PC, use
`description:=false` and ensure that instance has `ground_reference:=true`,
`odom_reference:=false`, and `preview_joint_states:=false`. Do not run raw
`odom_tf`, a second EKF, AMCL, or another SLAM instance alongside this stack.

TF ownership is:

```text
map --slam_toolbox--> odom --EKF--> base_footprint --body_pose--> base
                                                               |-- laser
                                                               `-- base_link -- camera_link
```

The EKF publishes `/odometry/filtered`; SLAM publishes `/map` and `map -> odom`.
Both SLAM lifecycle transitions (configure, activate) are issued by the launch.
Verify the result, including EKF diagnostics, before collecting mapping data:

```bash
ros2 lifecycle get /slam_toolbox
ros2 topic echo /diagnostics
ros2 run tf2_ros tf2_echo map base_footprint
```

To open the prepared live-map view together with navigation on the notebook:

```bash
ros2 launch cyberbot_bringup navigation.launch.py rviz:=true
```

RViz is opt-in; leave it disabled for headless operation. The layout
includes `/map` (Transient Local, including the last map for late subscribers),
`/scan` (Best Effort), RobotModel and robot-pose axes in the fixed `map` frame.
TF can be enabled in Displays, and **2D Pose Estimate** publishes `/initialpose`.
The view uses a top-down map perspective. Map updates currently arrive every
two seconds (`map_update_interval` in `config/slam.yaml`); scan and TF updates
are independent of that interval.

If navigation already runs elsewhere, start only RViz on the notebook:

```bash
ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix --share cyberbot_bringup)/config/navigation.rviz"
```

This does not start another EKF, SLAM, or description instance. Both machines
must share a ROS domain with working discovery, synchronized clocks and
reachable topics/TF. For bag replay, append `--ros-args -p use_sim_time:=true`.
For a custom scan topic, append `--ros-args -r /scan:=/custom/scan`.

Only move the physical robot with explicit approval and the hardware safety
workflow in `AGENTS.md`. This launch does not check MCU health or stop motion
on localization failure. Mapping is not obstacle avoidance.

## Save both map representations

Create a directory for maps and choose an absolute prefix (example:
`/home/USER/maps/room`). Export the occupancy grid for later Nav2 use:

```bash
ros2 run nav2_map_server map_saver_cli -f /home/USER/maps/room
```

Also save the pose graph used by this stack's localization mode:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/USER/maps/room'}"
```

Check successful responses and resulting files. The occupancy export produces
image/YAML files; serialization produces `.posegraph` and `.data`. They are
different formats, not interchangeable. Save a rosbag of `/odom`, `/imu/data`,
`/scan`, `/joint_states`, `/tf`, `/tf_static`, and `/diagnostics` for evaluation.

## Localize on the saved map

Stop the mapping launch first, then run:

```bash
ros2 launch cyberbot_bringup navigation.launch.py mode:=localization map_file:=/home/USER/maps/room
```

Pass the absolute pose-graph prefix without a suffix, not the occupancy YAML.
Localization initially assumes map pose `(x=0, y=0, yaw=0)`; this is not necessarily
the first recorded pose or a docking position. Use RViz's
**2D Pose Estimate** (`/initialpose`, frame `map`) if starting elsewhere.
There is only one `map -> odom` authority: do not additionally run AMCL.

## Offline evaluation

Replay recorded hardware topics with `ros2 bag play BAG --clock` and launch
with `use_sim_time:=true`. Ensure the bag does not also publish `odom ->
base_footprint`, `base_footprint -> base`, robot TF, or `map -> odom` already
generated by the running stack. Filter out duplicate TF publishers when preparing
the evaluation bag; do not blindly replay all recorded `/tf` and `/tf_static`.

Topic overrides are available as `odom_topic` and `scan_topic`; custom parameter
files use `ekf_config` and `slam_config`. Gazebo is not plug-and-play with this
hardware configuration: it uses different topics, frames and body-pose sources.

Compare loop-closure consistency, repeatability at known landmarks, and scan/map
alignment while rotating and pitching. Tune noise models from measurements,
not by inventing small covariances to make the reported pose look stable.
