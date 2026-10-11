# LQR Parameter Reference

The controller uses the state vector

```text
x = [wheel_position, pitch, wheel_velocity, pitch_rate, body_offset, body_offset_rate]
u = [wheel_torque, requested_body_offset_rate]
u = -K x
```

`wheel_torque` is the torque command for each wheel. `requested_body_offset_rate`
is integrated to a leg/body position target by the MCU. The signs of the gain
matrix are calculated automatically; tune model values and weights, not the
individual twelve `lqr.k.*` parameters.

## Fixed Model Values

These values describe the robot or firmware. They are deliberately not exposed
by `lqr_tuner`, the TUI, or tuning profiles. Change them only when the physical
robot or the fixed control period changes, then calculate a new gain set.

| Value | Unit | Effect on the model |
| --- | --- | --- |
| `body_mass_kg` | kg | Rigid base mass. More mass needs more wheel force and changes the coupled balance dynamics. |
| `body_pitch_inertia_kg_m2` | kg m^2 | Resistance to pitching. A larger value makes the body rotate more slowly for the same torque. |
| `wheel_mass_kg` | kg | Combined mass of both wheel links. A larger value increases translational inertia. |
| `com_height_above_axle_m` | m | Distance from axle to body center of mass. A higher COM increases gravity's overturning effect and makes balancing less forgiving. |
| `wheel_radius_m` | m | Effective rolling radius. It converts wheel torque to ground force and rotational damping to linear damping. Use the measured loaded radius. |
| `gravity_mps2` | m/s^2 | Gravity in the model. This is normally the fixed local value `9.81`. |
| `sample_period_s` | s | Discrete LQR period. It is fixed at `0.05 s`; a different actual controller period requires a new discrete design. |

The masses and pitch inertia come from the SDF `base`, `wheel`, and `wheel_2`
links. Moving legs and linkages are not included in this planar approximation.

## Runtime Tuning Parameters

Only the following ten values are published by `/lqr_tuner` and adjustable in
`lqr_tui`.

| Parameter | Unit | Increasing the value generally does this |
| --- | --- | --- |
| `model.rotational_damping_nm_s_per_rad` | Nm s/rad | Models more passive wheel loss. The calculated controller generally relies less on active velocity damping. If set too high, the real robot can be underdamped. |
| `model.body_servo_time_constant_s` | s | Models a slower body-shift actuator. The body-offset control becomes more conservative; values that are too small assume unrealistically fast legs. |
| `cost.q.wheel_position` | 1/m^2 | Penalizes travel from the odometry origin more strongly. This improves return-to-origin behavior but can oppose intentional motion. |
| `cost.q.wheel_pitch` | 1/rad^2 | Prioritizes upright pitch. Higher values normally make balance tighter and increase wheel-torque demand. |
| `cost.q.wheel_velocity` | 1/(m/s)^2 | Penalizes rolling speed. It adds translational damping and reduces coasting. |
| `cost.q.wheel_pitch_rate` | 1/(rad/s)^2 | Penalizes angular rate. It damps pitch oscillation, but excessive weighting can react to gyro noise. |
| `cost.q.body_offset` | 1/m^2 | Keeps the leg/body shift near neutral. Higher values return the body to center more strongly. |
| `cost.q.body_offset_rate` | 1/(m/s)^2 | Penalizes measured body-shift speed. It smooths leg motion. |
| `cost.r.wheel_torque` | cost/(Nm)^2 | Makes wheel torque expensive. Higher values reduce torque, giving a slower and less aggressive balance response. |
| `cost.r.body_offset_rate` | cost/(m/s)^2 | Makes commanded body-shift rate expensive. Higher values reduce and slow body shifting. |

`Q` weights state errors; `R` weights actuator effort. Multiplying every Q and
R value by the same positive factor leaves the LQR trade-off essentially
unchanged. Tune their ratios instead.

## Practical Tuning Order

1. Keep all fixed model values fixed during a tuning session. Verify the 50 ms
   control period and the physical neutral pose before beginning.
2. Identify the body servo lag and effective wheel damping from measurements.
   These are model parameters, not preference settings.
3. Set `cost.q.wheel_pitch` and `cost.r.wheel_torque` for the basic balance
   versus wheel-torque trade-off.
4. Increase `cost.q.wheel_pitch_rate` or `cost.q.wheel_velocity` only enough
   to remove observed oscillation.
5. Tune the body-offset Q/R values after wheel balance is stable.
6. Change one ratio at a time and retain the YAML profile and matching logged
   telemetry for every candidate.

The MCU limits requested body-offset rate to `0.08 m/s` and body offset to
`+-0.03 m`. The linear LQR model does not include these saturations. A candidate
that is stable near the neutral pose can therefore behave differently after a
limit is reached.
