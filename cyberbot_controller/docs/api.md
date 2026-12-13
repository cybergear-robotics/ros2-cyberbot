# Core API

Include `balance.h`, initialize `balance_state_t` with `balance_reset()`, and
call `balance_step()` with a coherent sensor and configuration snapshot. Use a
unit quaternion in w/x/y/z order, logical joint angles in radians, and rates in
rad/s. Joint order is left-front, left-back, right-front, right-back, left-wheel,
right-wheel. Configuration includes a row-major 4 × 12 gain matrix and pitch
trim. The step uses measured `dt_s`; the LQR model period is `1/225 s`.

The core returns four linkage positions and two wheel torques. On failure it
leaves state unchanged and clears the output; adapters must stop the actuators
instead of commanding the cleared positions. Adapters also handle sensor
freshness, command expiry, and coordinate conversion.

# ROS 2 adapter

The `cyberbot_controller/CyberbotController` ros2_control plugin uses the same C
core. In the MuJoCo launch its default node is `/sim/balance_controller`.

- Commands: position for `joint_left_front`, `joint_left_rear`,
  `joint_right_front`, and `joint_right_rear`; effort for `wheel_left` and
  `wheel_right`. All six provide position and velocity feedback. These interfaces
  have no acquisition timestamp; hardware needs driver-level freshness checks.
- `~/imu` (`sensor_msgs/msg/Imu`): calibrated body-frame orientation and gyro.
  The adapter does not transform frames. The default timeout is 0.05 s.
- `~/cmd_vel` (`geometry_msgs/msg/TwistStamped`): forward `linear.x` in m/s and
  yaw `angular.z` in rad/s. Stamp commands with the node clock; invalid or stale
  commands become zero (default timeout: 0.5 s).
- `~/status` (`diagnostic_msgs/msg/DiagnosticArray`): reports state, reason, and
  last core result at 10 Hz wall time. If updates pause, it reports the last
  state, not sensor freshness.

The plugin defaults to disabled and requires valid gains and fresh IMU data.
Supply all 48 `lqr.k.<input>.<state>` values followed by `balance_pitch_rad`
(±5°), or send all 49 atomically. Partial gains stay staged; parameter reads
may show staged rather than active values. Applying gains does not enable
balancing. On disable or fault, wheel effort goes to zero and the linkages hold
their last finite measured positions. This is not a hardware power-off. Rearm
a latched fault by toggling `enabled` off and on or reactivating the controller.

`balance_offset_m` is an independent, startup-only ROS controller parameter
(default `0.0`, range ±0.03 m, also checked for linkage reachability). The LQR
subtracts it from the measured mean fore/aft offset. Use `balance_pitch_rad: 0.0`
for a level pitch reference; this does not disable pitch feedback. The MCU
parameter interface does not expose `balance_offset_m`.

Physical forward is model base −X. Model-to-logical velocity signs are
`+ − − + − +` in the joint order above; wheel effort uses the same wheel signs.
Do not apply ESP motor direction calibration again. The startup-only option
`model_housing_compensation=true` selects the simulation housing convention;
the plugin default `false` preserves firmware behavior. Kinematic checks do not
establish closed-loop stability or hardware calibration.
