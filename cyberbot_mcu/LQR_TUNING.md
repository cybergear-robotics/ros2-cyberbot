# Coupled LQR Parameter Reference

The controller is a neutral-pose, gain-scheduled-ready coupled LQR. It uses
common and differential coordinates, not independent left and right plants.

```text
x = [body_position, pitch, body_velocity, pitch_rate,
     mean_offset, mean_offset_rate, yaw, yaw_rate, roll, roll_rate,
     differential_height, differential_height_rate]
u = [torque_mean, torque_differential, offset_mean, height_differential]
u = -K x
```

Indices 0 and 2 refer to the sagittal **base-frame origin**, not wheels or CoM.
Firmware evaluates exact body geometry; Python linearizes at neutral pose:
`body_position = wheel_position - H_base * pitch + mean_offset` and
`body_velocity = wheel_velocity - H_base * pitch_rate + mean_offset_rate`.
Physical forward is model -X, while `mean_offset` is axle +X relative to base.
The exact projection is `p = s + offset*cos(pitch) - H_base*sin(pitch)`.
The fixed geometric constant is `H_base = 0.12510979 - 0.108809 = 0.01630079 m`,
where `0.108809 m` is attachment height above base, NOT CoM height (the SDF
base CoM is at `0.102967 m`). This constant is independent of the model's
CoM-height dynamics parameter. Python transforms the
old continuous plant with `A_body = T A_wheel inv(T)`, `B_body = T B_wheel`
before discretization. Q remains diagonal in **body** coordinates; transforming
old gains or relabeling old diagonal wheel costs is not equivalent to retuning.

The MCU maps the outputs to left/right wheel torques, one shared fore-aft
offset, and opposite leg heights. `Twist.angular.z` remains a yaw-rate command; without it the
controller holds its current heading.

`configure` publishes all 48 scalar entries of the `4 x 12` matrix in one
request, together with `balance_pitch_rad` (49 parameters total). The MCU
accepts a gain set only after it has received every gain. The body contract
uses the NVS key `lqr_body_v4`, storing the nominal sample period with the
gains. Old wheel/offset/50-ms gain sets and mismatched-period sets are not loaded.
RUNNING is refused until a new gain set has been accepted.

All four input rows now use `lqr.k.<input>.body_position` and
`lqr.k.<input>.body_velocity`; the other ten columns and four inputs are unchanged.
The names identify the contract, with no extra contract parameter. Profiles use
`cost.q.body_position` and `cost.q.body_velocity`; old `cost.q.forward_*` keys
are rejected, including in mixed profiles, never silently migrated. Tuner/TUI
share these names. `configure --q` follows the state order above. Reports include
`state_names`, `input_names`, and `model.neutral_base_height_above_axle_m`.

`body_position` is the error relative to a saved holding position only in
HOLDING, not an integrated driving path. In velocity/settling mode runtime
supplies zero position error, equivalent to `K[:, 0] = 0`. The solver checks
both the full HOLDING loop and the reduced velocity/settling loop
`(Ad - Bd @ K_velocity)[1:, 1:]`. All eleven reduced poles must lie strictly
inside the unit circle; the full velocity loop intentionally retains one
translation pole at 1. Unstable candidates are rejected even if HOLDING is
stable. Reports include the eleven `velocity_settling_reduced_poles` in
addition to the twelve HOLDING `closed_loop_poles`. These checks are idealized
linear offline checks, not a guarantee under saturation or on hardware.

Telemetry V2 uses body-state labels; historical V1 recordings retain their
wheel-state `forward_*` labels and must not be reinterpreted.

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
