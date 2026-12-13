#include "balance.h"
#include "body_kinematics.h"

#include <math.h>
#include <string.h>

#define PI_F 3.14159265358979323846f
#define BODY_RATE_FILTER_S 0.04218276f
#define HOUSING_RATE_FILTER_S 0.01544915f

static float clamp(float value, float low, float high)
{
    return fminf(fmaxf(value, low), high);
}

static float normalize_angle(float angle)
{
    return remainderf(angle, 2.0f * PI_F);
}

static float configured_or_default(float configured, float fallback)
{
    return configured > 0.0f ? configured : fallback;
}

static bool finite_array(const float *values, unsigned count)
{
    for (unsigned i = 0; i < count; ++i) {
        if (!isfinite(values[i])) {
            return false;
        }
    }
    return true;
}

void balance_reset(balance_state_t *state)
{
    if (state) {
        memset(state, 0, sizeof(*state));
    }
}

bool balance_linkage_targets(float offset_m, float height_diff_m, float positions_rad[4])
{
    body_pose_t left, right;
    float positions[4];
    if (!positions_rad || !isfinite(offset_m) || !isfinite(height_diff_m)
        || !body_kinematics_get_safe_neutral_pose(&left)) {
        return false;
    }
    right = left;
    left.forward_m = right.forward_m = offset_m;
    left.height_m -= height_diff_m;
    right.height_m += height_diff_m;
    if (!body_kinematics_inverse(&left, &positions[0], &positions[1])
        || !body_kinematics_inverse(&right, &positions[2], &positions[3])) {
        return false;
    }
    memcpy(positions_rad, positions, sizeof(positions));
    return true;
}

balance_result_t balance_step(balance_state_t *state, const balance_config_t *config,
                              const balance_input_t *input, balance_output_t *output)
{
    if (!output) {
        return BALANCE_ERROR_ARGUMENT;
    }
    memset(output, 0, sizeof(*output));
    if (!state || !config || !input) {
        return BALANCE_ERROR_ARGUMENT;
    }
    if (!finite_array(config->gains, BALANCE_GAIN_COUNT)
        || !isfinite(config->pitch_trim_rad)
        || fabsf(config->pitch_trim_rad) > BALANCE_PITCH_TRIM_LIMIT_RAD
        || !isfinite(config->offset_reference_m)
        || fabsf(config->offset_reference_m) > BALANCE_OFFSET_LIMIT_M
        || !isfinite(config->height_limit_m) || config->height_limit_m < 0.0f
        || config->height_limit_m > BALANCE_HEIGHT_LIMIT_MAX_M
        || !isfinite(config->height_rate_limit_mps) || config->height_rate_limit_mps < 0.0f
        || config->height_rate_limit_mps > BALANCE_HEIGHT_RATE_LIMIT_MAX_MPS
        || !isfinite(config->terrain_roll_level_gain_mps_per_rad)
        || config->terrain_roll_level_gain_mps_per_rad < 0.0f
        || config->terrain_roll_level_gain_mps_per_rad
            > BALANCE_TERRAIN_ROLL_LEVEL_GAIN_MAX_MPS_PER_RAD) {
        return BALANCE_ERROR_CONFIG;
    }
    const float height_limit = configured_or_default(
        config->height_limit_m, BALANCE_HEIGHT_LIMIT_M);
    const float height_rate_limit = configured_or_default(
        config->height_rate_limit_mps, BALANCE_HEIGHT_RATE_LIMIT_MPS);
    if (!finite_array(input->quaternion, 4) || !finite_array(input->gyro_rad_s, 3)
        || !finite_array(input->joint_position_rad, BALANCE_JOINT_COUNT)
        || !finite_array(input->joint_speed_rad_s, BALANCE_JOINT_COUNT)
        || !isfinite(input->dt_s) || input->dt_s < 0.0f || input->dt_s > 1.0f
        || !isfinite(input->target_velocity_mps) || !isfinite(input->target_yaw_rate_rad_s)) {
        return BALANCE_ERROR_INPUT;
    }
    const float *q = input->quaternion;
    const float norm = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if (!isfinite(norm) || fabsf(norm - 1.0f) > 0.01f) {
        return BALANCE_ERROR_INPUT;
    }
    const float pitch = asinf(clamp(2.0f * (q[2]*q[0] - q[3]*q[1]), -1.0f, 1.0f));
    const float roll = atan2f(2.0f * (q[0]*q[1] + q[2]*q[3]),
                              1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]));
    const float yaw = atan2f(2.0f * (q[0]*q[3] + q[1]*q[2]),
                             1.0f - 2.0f * (q[2]*q[2] + q[3]*q[3]));
    if (fabsf(pitch) > 0.70f || fabsf(roll) > 0.45f) {
        return BALANCE_ERROR_ATTITUDE;
    }
    body_pose_t left, right;
    body_velocity_t lv, rv;
    const float *p = input->joint_position_rad;
    const float *v = input->joint_speed_rad_s;
    if (!body_kinematics_state(p[0], p[1], v[0], v[1], &left, &lv)
        || !body_kinematics_state(p[2], p[3], v[2], v[3], &right, &rv)) {
        return BALANCE_ERROR_KINEMATICS;
    }
    balance_state_t next = *state;
    balance_output_t out = {0};
    const bool first = !next.initialized;
    const float dt = input->dt_s;
    const float offset = (left.forward_m + right.forward_m) * 0.5f;
    const float mean_height = (left.height_m + right.height_m) * 0.5f;
    const float height = (right.height_m - left.height_m) * 0.5f;
    const float raw_offset_rate = (lv.forward_mps + rv.forward_mps) * 0.5f;
    const float raw_height_rate = (rv.height_mps - lv.height_mps) * 0.5f;
    const float raw_mean_height_rate = (lv.height_mps + rv.height_mps) * 0.5f;
    if (first) {
        next.target_offset_m = clamp(offset, -BALANCE_OFFSET_LIMIT_M, BALANCE_OFFSET_LIMIT_M);
        next.target_height_diff_m = clamp(height, -height_limit, height_limit);
        next.previous_pitch_rad = pitch;
        next.target_yaw_rad = yaw;
    }
    if (dt > 0.0f) {
        // Differentiate orientation, not biased gyro; CAN rates use the Jacobian.
        const float raw_pitch_rate = (pitch - next.previous_pitch_rad) / dt;
        const float alpha = -expm1f(-dt / HOUSING_RATE_FILTER_S);
        next.housing_pitch_rate_rad_s += alpha * (raw_pitch_rate - next.housing_pitch_rate_rad_s);
    }
    next.previous_pitch_rad = pitch;
    float left_housing_rate, right_housing_rate;
    if (!wheel_housing_get_world_rates_from_velocity(next.housing_pitch_rate_rad_s,
            &lv, &rv, &left_housing_rate, &right_housing_rate)) {
        return BALANCE_ERROR_NUMERIC;
    }
    if (config->model_housing_compensation) {
        // Logical forward is physical -X: negate world housing omega_Y.
        // SDF left wheel is carried by the rear branch, right by the front.
        left_housing_rate = lv.rear_housing_rate_rad_s - next.housing_pitch_rate_rad_s;
        right_housing_rate = rv.wheel_housing_rate_rad_s - next.housing_pitch_rate_rad_s;
    }
    out.corrected_wheel_rate_rad_s[0] = v[BALANCE_WHEEL_L] + left_housing_rate;
    out.corrected_wheel_rate_rad_s[1] = v[BALANCE_WHEEL_R] + right_housing_rate;
    balance_odometry_t *odom = &next.odometry;
    odom->left_velocity_mps = BALANCE_WHEEL_RADIUS_M * out.corrected_wheel_rate_rad_s[0];
    odom->right_velocity_mps = BALANCE_WHEEL_RADIUS_M * out.corrected_wheel_rate_rad_s[1];
    odom->velocity_mps = (odom->left_velocity_mps + odom->right_velocity_mps) * 0.5f;
    odom->left_position_m += odom->left_velocity_mps * dt;
    odom->right_position_m += odom->right_velocity_mps * dt;
    odom->position_m += odom->velocity_mps * dt;

    out.target_velocity_mps = fabsf(input->target_velocity_mps) < 0.01f
        ? 0.0f : input->target_velocity_mps;
    out.target_yaw_rate_rad_s = input->target_yaw_rate_rad_s;
    // Reduce in double precision before converting, avoiding float overflow.
    next.target_yaw_rad = (float)remainder((double)next.target_yaw_rad
        + (double)input->target_yaw_rate_rad_s * dt, 2.0 * (double)PI_F);
    if (dt > 0.0f) {
        const float alpha = -expm1f(-dt / BODY_RATE_FILTER_S);
        next.offset_rate_mps += alpha * (raw_offset_rate - next.offset_rate_mps);
        next.height_diff_rate_mps += alpha * (raw_height_rate - next.height_diff_rate_mps);
        next.mean_height_rate_mps += alpha * (raw_mean_height_rate - next.mean_height_rate_mps);
    }
    body_position_estimate(odom->position_m, odom->velocity_mps, offset, mean_height,
        next.offset_rate_mps, next.mean_height_rate_mps, pitch,
        next.housing_pitch_rate_rad_s, &out.body_position_m, &out.body_velocity_mps);
    if (first) {
        body_position_reference_reset(&next.body_reference, out.body_position_m);
    }
    out.error[BALANCE_BODY_POSITION] = body_position_reference_update(&next.body_reference,
        out.body_position_m, out.body_velocity_mps, pitch - config->pitch_trim_rad,
        input->gyro_rad_s[1], out.target_velocity_mps, dt);
    out.error[BALANCE_PITCH] = pitch - config->pitch_trim_rad;
    out.error[BALANCE_BODY_VELOCITY] = out.body_velocity_mps - out.target_velocity_mps;
    out.error[BALANCE_PITCH_RATE] = input->gyro_rad_s[1];
    out.error[BALANCE_MEAN_OFFSET] = offset - config->offset_reference_m;
    out.error[BALANCE_MEAN_OFFSET_RATE] = next.offset_rate_mps;
    out.error[BALANCE_YAW] = normalize_angle(yaw - next.target_yaw_rad);
    out.error[BALANCE_YAW_RATE] = input->gyro_rad_s[2] - input->target_yaw_rate_rad_s;
    out.error[BALANCE_ROLL] = roll;
    out.error[BALANCE_ROLL_RATE] = input->gyro_rad_s[0];
    if (dt > 0.0f && config->terrain_roll_level_gain_mps_per_rad > 0.0f) {
        const float reference_rate = clamp(
            -config->terrain_roll_level_gain_mps_per_rad * roll,
            -height_rate_limit, height_rate_limit);
        next.terrain_height_reference_m = clamp(
            next.terrain_height_reference_m + reference_rate * dt,
            -height_limit, height_limit);
    }
    out.error[BALANCE_DIFFERENTIAL_HEIGHT] =
        height - next.terrain_height_reference_m;
    out.error[BALANCE_DIFFERENTIAL_HEIGHT_RATE] = next.height_diff_rate_mps;
    if (!finite_array(out.error, BALANCE_STATE_COUNT)) {
        return BALANCE_ERROR_NUMERIC;
    }
    for (int row = 0; row < BALANCE_INPUT_COUNT; ++row) {
        for (int col = 0; col < BALANCE_STATE_COUNT; ++col) {
            out.requested[row] -= config->gains[row * BALANCE_STATE_COUNT + col] * out.error[col];
        }
    }
    if (!finite_array(out.requested, BALANCE_INPUT_COUNT)) {
        return BALANCE_ERROR_NUMERIC;
    }
    out.wheel_torque_nm[0] = clamp(out.requested[0] - out.requested[1], -4.0f, 4.0f);
    out.wheel_torque_nm[1] = clamp(out.requested[0] + out.requested[1], -4.0f, 4.0f);
    out.limited[0] = (out.wheel_torque_nm[0] + out.wheel_torque_nm[1]) * 0.5f;
    out.limited[1] = (out.wheel_torque_nm[1] - out.wheel_torque_nm[0]) * 0.5f;
    out.limited[2] = clamp(out.requested[2], -BALANCE_OFFSET_RATE_LIMIT_MPS, BALANCE_OFFSET_RATE_LIMIT_MPS);
    out.limited[3] = clamp(out.requested[3], -height_rate_limit, height_rate_limit);
    next.target_offset_m = clamp(next.target_offset_m + out.limited[2] * dt,
        -BALANCE_OFFSET_LIMIT_M, BALANCE_OFFSET_LIMIT_M);
    next.target_height_diff_m = clamp(
        next.target_height_diff_m + out.limited[3] * dt, -height_limit, height_limit);
    if (!balance_linkage_targets(
            next.target_offset_m, next.target_height_diff_m, out.linkage_position_rad)) {
        /* Fore-aft and height authority share the same joint workspace. Preserve
         * the balance-critical fore-aft target and reduce only differential
         * height to the largest currently reachable value. */
        const float sign = next.target_height_diff_m < 0.0f ? -1.0f : 1.0f;
        float low = 0.0f;
        float high = fabsf(next.target_height_diff_m);
        for (int i = 0; i < 16; ++i) {
            const float candidate = (low + high) * 0.5f;
            float ignored[4];
            if (balance_linkage_targets(next.target_offset_m, sign * candidate, ignored)) {
                low = candidate;
            } else {
                high = candidate;
            }
        }
        next.target_height_diff_m = sign * low;
        if (!balance_linkage_targets(
                next.target_offset_m, next.target_height_diff_m, out.linkage_position_rad)) {
            return BALANCE_ERROR_KINEMATICS;
        }
    }
    for (int i = 0; i < 2; ++i) {
        // Retain the firmware's microsecond accumulator and threshold rounding.
        next.overspeed_time_usec[i] = fabsf(v[BALANCE_WHEEL_L + i]) > 16.0f
            ? next.overspeed_time_usec[i] + dt * 1000000.0f : 0.0f;
        if (next.overspeed_time_usec[i] >= 500000.0f) {
            return BALANCE_ERROR_OVERSPEED;
        }
    }
    out.position_m[0] = offset;
    out.position_m[1] = height;
    out.target_m[0] = next.target_offset_m;
    out.target_m[1] = next.target_height_diff_m;
    out.raw_rate_mps[0] = raw_offset_rate;
    out.raw_rate_mps[1] = raw_height_rate;
    out.filtered_rate_mps[0] = next.offset_rate_mps;
    out.filtered_rate_mps[1] = next.height_diff_rate_mps;
    out.body_target_position_m = next.body_reference.target_position_m;
    out.body_reference_mode = next.body_reference.mode;
    out.odometry = next.odometry;
    if (!isfinite(out.body_position_m) || !isfinite(out.body_velocity_mps)
        || !isfinite(odom->position_m) || !isfinite(odom->left_position_m)
        || !isfinite(odom->right_position_m) || !isfinite(odom->left_velocity_mps)
        || !isfinite(odom->right_velocity_mps)) {
        return BALANCE_ERROR_NUMERIC;
    }
    next.initialized = true;
    *state = next;
    *output = out;
    return BALANCE_OK;
}
