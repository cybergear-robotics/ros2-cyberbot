# Coupled LQR Parameter Reference

The controller is a neutral-pose, gain-scheduled-ready coupled LQR. It uses
common and differential coordinates, not independent left and right plants.

```text
x = [forward_position, pitch, forward_velocity, pitch_rate,
     mean_offset, mean_offset_rate, yaw, yaw_rate, roll, roll_rate,
     differential_height, differential_height_rate]
u = [torque_mean, torque_differential, offset_mean, height_differential]
u = -K x
```

The MCU maps the outputs to left/right wheel torques, one shared fore-aft
offset, and opposite leg heights. `Twist.angular.z` remains a yaw-rate command; without it the
controller holds its current heading.

`configure` publishes all 48 scalar entries of the `4 x 12` matrix in one
request, together with `balance_pitch_rad` (49 parameters total). The MCU
accepts a gain set only after it has received every gain. The height contract
uses the NVS key `lqr_height_v3`, storing the nominal sample period with the
gains. Old offset/50-ms gain sets and mismatched-period sets are not loaded.
RUNNING is refused until a new gain set has been accepted.

## Manual Pitch Reference

`balance_pitch_rad` defaults to zero, permits either sign within +/-5 degrees,
and is persisted separately on the MCU. The shared LQR pitch error is
`measured_pitch - balance_pitch_rad`; safety checks and wheel-housing odometry
still use measured pitch. Manual MCU updates are accepted in IDLE or RUNNING.
The new reference applies directly on the next control snapshot, without a
ramp; large steps can cause abrupt outputs.

The tuner/TUI exposes this value and stores it in profiles. Without simulation
auto-apply, tuner edits do not change hardware. Use the same profile with
`configure --profile ... --apply --yaml-output ...` in IDLE after preflight.
Changing trim does not change K; it is a manual reference, not automatic gain
or equilibrium adaptation.

## Manual Live Updates

The MCU accepts complete gain sets and manual pitch changes during RUNNING.
A bundled gain/trim update activates coherently; each control cycle reads one
snapshot. Invalid/incomplete batches activate nothing and accepted public
values are restored. Controller and odometry state are not reset.

Flash persistence is deferred until IDLE and retried on failure. Rebooting
before persistence can restore the previous saved values. Gain and trim NVS
entries are separate, not power-loss-atomic as a pair. The sample period
remains read-only. Tuner edits still require an explicit transfer to affect
hardware; automatic closed-loop hardware gain tuning is not enabled.

Manual live tests require a secured robot, an explicitly approved candidate,
recorded telemetry, and immediate abort capability. Firmware acceptance alone
does not prove a safe transition between arbitrary gain sets.

## Model Inputs

The model reads base mass plus pitch, roll, and yaw inertia from `base`; it
reads each wheel separately and includes the four moving links of each
linkage. The linkage masses are a neutral-pose approximation. Recalculate
gains after changing the neutral height, linkage geometry, wheel geometry, or
control period.

Roll is a supported, compliant mode, not a lateral inverted pendulum.
Positive differential height raises the right body attachment (positive y):
`roll_reference ~= 2 * differential_height / wheel_track`. The net roll support
stiffness/damping are configurable approximations requiring identification;
defaults `8 Nm/rad` and `0.8 Nm s/rad` are not hardware-validated measurements.

The fixed values are COM height, wheel radius, wheel track, gravity, and the
nominal control period. Runtime tuning exposes damping, servo lag, support stiffness,
manual pitch reference, all twelve Q weights, and all four R weights.
The locomotion task remains IMU-notification-driven: it runs immediately when
a complete sample is published, not on a separate timer. The solver default
is `1/225 s` (about 4.444 ms), matching the nominal DMP output rate. Measured
intervals remain in use for integration; scheduling jitter/coalesced samples
are visible in diagnostics and are not a guarantee of exact periodic timing.

The MCU exposes its configured period as read-only `lqr.sample_period_s`.
Configure and simulation auto-apply verify it before writing gains. For a
different DMP divider, set `--sample-period-s` identically at configure/tuner
startup. The tuner publishes `solver.sample_period_s` read-only and the TUI
reads it for gain previews. No online gain adaptation is performed.

## Safety Limits

The MCU limits each wheel to `4 Nm`, each linkage offset to `+-0.03 m`, and
the common fore-aft offset rate to `0.08 m/s`. Differential height is limited
to `+-0.01 m` (each leg relative to neutral), its rate to `0.02 m/s`, and the
mean height remains neutral. It enters `IDLE` on pitch above
`0.70 rad`, roll above `0.45 rad`, invalid linkage kinematics, or sustained
wheel overspeed. The LQR design does not model saturation, so validate every
candidate in simulation before a secured, explicitly approved hardware run.
