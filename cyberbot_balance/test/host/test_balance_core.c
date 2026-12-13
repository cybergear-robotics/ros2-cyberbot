#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "balance.h"
#include "body_kinematics.h"

static balance_input_t neutral(void)
{
    balance_input_t in = {.quaternion = {1, 0, 0, 0}, .dt_s = BALANCE_SAMPLE_PERIOD_S};
    assert(body_kinematics_get_safe_neutral_angles(&in.joint_position_rad[0],
                                                 &in.joint_position_rad[1]));
    in.joint_position_rad[2] = in.joint_position_rad[0];
    in.joint_position_rad[3] = in.joint_position_rad[1];
    return in;
}

static void rejected(balance_state_t *s, balance_config_t *cfg, balance_input_t *in,
                     balance_result_t expected)
{
    const balance_state_t before = *s;
    balance_output_t out, zero = {0};
    memset(&out, 0xA5, sizeof(out));
    assert(balance_step(s, cfg, in, &out) == expected);
    assert(memcmp(&before, s, sizeof(before)) == 0);
    assert(memcmp(&out, &zero, sizeof(out)) == 0);
}

static void test_model_housing(void)
{
    const float motions[][3] = {
        {0, 0, .3f}, {.12f, .12f, 0}, {.12f, -.08f, 0},
        {-.07f, .11f, .3f}, {0, .15f, -.2f}, {.15f, 0, .2f},
    };
    for (unsigned i = 0; i < sizeof(motions) / sizeof(motions[0]); ++i) {
        balance_input_t in = neutral();
        balance_config_t cfg = {.model_housing_compensation = true};
        balance_state_t s;
        balance_output_t out;
        balance_reset(&s);
        in.dt_s = 0; // Evaluate instantaneous geometry independently of filter lag.
        const float pitch = .08f, pitch_rate = motions[i][2];
        in.quaternion[0] = cosf(pitch / 2);
        in.quaternion[2] = sinf(pitch / 2);
        in.joint_position_rad[0] = -.2f;
        in.joint_position_rad[1] = -.4f;
        in.joint_position_rad[2] = -.5f;
        in.joint_position_rad[3] = -.3f;
        body_pose_t poses[2];
        body_velocity_t velocities[2];
        float axle_rate[2];
        for (int side = 0; side < 2; ++side) {
            const int j = 2 * side;
            in.joint_speed_rad_s[j] = motions[i][side];
            in.joint_speed_rad_s[j + 1] = motions[i][1 - side];
            assert(body_kinematics_state(in.joint_position_rad[j], in.joint_position_rad[j + 1],
                in.joint_speed_rad_s[j], in.joint_speed_rad_s[j + 1], &poses[side], &velocities[side]));
            const body_pose_t p = poses[side];
            const body_velocity_t v = velocities[side];
            // Stationary base, no slip: axle motion is minus body projection motion.
            axle_rate[side] = -v.forward_mps * cosf(pitch) + v.height_mps * sinf(pitch)
                + (p.forward_m * sinf(pitch)
                   + (p.height_m - BODY_BASE_ATTACHMENT_HEIGHT_M) * cosf(pitch)) * pitch_rate;
            const float housing = (side ? v.wheel_housing_rate_rad_s : v.rear_housing_rate_rad_s)
                - pitch_rate;
            in.joint_speed_rad_s[BALANCE_WHEEL_L + side] = axle_rate[side] / BALANCE_WHEEL_RADIUS_M - housing;
        }
        assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
        s.housing_pitch_rate_rad_s = pitch_rate;
        s.offset_rate_mps = (velocities[0].forward_mps + velocities[1].forward_mps) / 2;
        s.mean_height_rate_mps = (velocities[0].height_mps + velocities[1].height_mps) / 2;
        assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
        assert(fabsf(out.odometry.left_velocity_mps - axle_rate[0]) < 1e-7f);
        assert(fabsf(out.odometry.right_velocity_mps - axle_rate[1]) < 1e-7f);
        assert(fabsf(out.body_velocity_mps) < 1e-7f);
        const float body_position = out.body_position_m;
        // Integrate one small physical no-slip step with settled rate filters.
        in.dt_s = .0001f;
        const float next_pitch = pitch + pitch_rate * in.dt_s;
        in.quaternion[0] = cosf(next_pitch / 2);
        in.quaternion[2] = sinf(next_pitch / 2);
        for (int j = 0; j < 4; ++j) {
            in.joint_position_rad[j] += in.joint_speed_rad_s[j] * in.dt_s;
        }
        assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
        assert(fabsf(out.body_position_m - body_position) < 1e-7f);
    }
    // Actual angle-derived pitch filter is retained, with the opt-in sign only.
    balance_state_t s;
    balance_reset(&s);
    balance_config_t cfg = {.model_housing_compensation = true};
    balance_input_t in = neutral();
    balance_output_t out;
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    in.quaternion[0] = cosf(.005f);
    in.quaternion[2] = sinf(.005f);
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    const float rate = -expm1f(-in.dt_s / .01544915f) * .01f / in.dt_s;
    assert(fabsf(out.corrected_wheel_rate_rad_s[0] + rate) < 1e-6f);
    assert(fabsf(out.corrected_wheel_rate_rad_s[1] + rate) < 1e-6f);
}

int main(void)
{
    test_model_housing();
    balance_state_t s;
    balance_reset(&s);
    balance_config_t cfg = {0};
    balance_input_t in = neutral();
    balance_output_t out;
    assert(BALANCE_STATE_COUNT == 12 && BALANCE_INPUT_COUNT == 4 && BALANCE_GAIN_COUNT == 48);
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(s.initialized && out.body_reference_mode == BODY_REFERENCE_HOLDING);
    assert(out.error[0] == 0 && out.wheel_torque_nm[0] == 0);
    // Gyro is rad/s, including axes/order; it must never create displacement.
    in.gyro_rad_s[0] = 0.1f;
    in.gyro_rad_s[1] = 0.2f;
    in.gyro_rad_s[2] = 0.3f;
    for (int i = 0; i < 13500; ++i) {
        assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
        assert(out.odometry.position_m == 0 && out.body_velocity_mps == 0);
    }
    assert(out.error[BALANCE_ROLL_RATE] == 0.1f);
    assert(out.error[BALANCE_PITCH_RATE] == 0.2f);
    assert(out.error[BALANCE_YAW_RATE] == 0.3f);
    cfg.gains[BALANCE_PITCH_RATE] = 100;
    cfg.gains[BALANCE_STATE_COUNT + BALANCE_YAW_RATE] = 10;
    cfg.gains[2 * BALANCE_STATE_COUNT + BALANCE_PITCH_RATE] = -10;
    cfg.gains[3 * BALANCE_STATE_COUNT + BALANCE_ROLL_RATE] = -10;
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(out.requested[0] == -20 && out.requested[1] == -3);
    assert(out.wheel_torque_nm[0] == -4 && out.wheel_torque_nm[1] == -4);
    assert(out.limited[2] == BALANCE_OFFSET_RATE_LIMIT_MPS);
    assert(out.limited[3] == BALANCE_HEIGHT_RATE_LIMIT_MPS);
    for (int i = 0; i < 300; ++i) assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(out.target_m[0] == 0.03f && out.target_m[1] == 0.01f);

    // Explicit simulation limits provide five centimetres per side, enough for
    // a ten-centimetre one-wheel obstacle at neutral fore-aft offset.
    cfg = (balance_config_t){.height_limit_m = 0.05f, .height_rate_limit_mps = 0.05f};
    cfg.gains[3 * BALANCE_STATE_COUNT + BALANCE_ROLL_RATE] = -10.0f;
    in = neutral();
    in.gyro_rad_s[0] = 0.1f;
    balance_reset(&s);
    for (int i = 0; i < 300; ++i) {
        assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    }
    assert(out.target_m[1] > 0.0499f && out.target_m[1] <= 0.05f);
    assert(balance_linkage_targets(out.target_m[0], out.target_m[1], out.linkage_position_rad));

    // Simultaneous fore-aft travel reduces available height. The core must
    // project height into the reachable workspace instead of faulting.
    cfg.gains[2 * BALANCE_STATE_COUNT + BALANCE_PITCH_RATE] = -10.0f;
    in.gyro_rad_s[1] = 0.1f;
    balance_reset(&s);
    for (int i = 0; i < 300; ++i) {
        assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    }
    assert(out.target_m[0] == 0.03f);
    assert(out.target_m[1] > 0.0f && out.target_m[1] < 0.05f);
    assert(balance_linkage_targets(out.target_m[0], out.target_m[1], out.linkage_position_rad));

    // Persistent positive roll means the right wheel support is high. Terrain
    // levelling must learn a negative reference and shorten the right side.
    cfg = (balance_config_t){
        .height_limit_m = 0.05f,
        .height_rate_limit_mps = 0.05f,
        .terrain_roll_level_gain_mps_per_rad = 0.5f,
    };
    cfg.gains[3 * BALANCE_STATE_COUNT + BALANCE_DIFFERENTIAL_HEIGHT] = 10.0f;
    in = neutral();
    in.quaternion[0] = cosf(0.05f);
    in.quaternion[1] = sinf(0.05f); // +0.1 rad roll.
    balance_reset(&s);
    for (int i = 0; i < 300; ++i) {
        assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    }
    assert(s.terrain_height_reference_m < -0.0499f);
    assert(out.target_m[1] < -0.049f);

    cfg = (balance_config_t){0};
    in = neutral();
    balance_reset(&s);
    in.dt_s = 0;
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    const float initial_body = out.body_position_m;
    in.dt_s = BALANCE_SAMPLE_PERIOD_S;
    in.joint_speed_rad_s[4] = 1;
    in.joint_speed_rad_s[5] = 2;
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(fabsf(out.odometry.velocity_mps - 0.1275f) < 1e-7f);
    assert(fabsf(out.odometry.position_m - 0.1275f * in.dt_s) < 1e-7f);
    assert(fabsf(out.error[0] - out.odometry.position_m) < 1e-7f);
    in.joint_speed_rad_s[4] = in.joint_speed_rad_s[5] = 0;
    in.target_velocity_mps = 0.005f;
    in.target_yaw_rate_rad_s = 0.4f;
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(out.target_velocity_mps == 0 && out.body_reference_mode == BODY_REFERENCE_HOLDING);
    in.target_velocity_mps = 0.2f;
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(out.body_reference_mode == BODY_REFERENCE_DRIVING && out.error[0] == 0);
    in.target_velocity_mps = 0;
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(out.body_reference_mode == BODY_REFERENCE_SETTLING);
    for (int i = 0; i < 100; ++i) assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(out.body_reference_mode == BODY_REFERENCE_HOLDING);
    s.odometry.position_m += 0.09f;
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(out.body_reference_mode == BODY_REFERENCE_SETTLING && out.error[0] == 0);
    balance_reset(&s);
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(out.odometry.position_m == 0 && out.body_position_m == initial_body);
    // Angle-derived housing rate and analytic linkage-rate compensation.
    in.quaternion[0] = cosf(0.005f);
    in.quaternion[2] = sinf(0.005f);
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    const float rate = -expm1f(-in.dt_s / 0.01544915f) * 0.01f / in.dt_s;
    assert(fabsf(out.corrected_wheel_rate_rad_s[0] - rate) < 1e-6f);
    assert(fabsf(out.corrected_wheel_rate_rad_s[1] - rate) < 1e-6f);
    in = neutral();
    in.joint_speed_rad_s[0] = 0.1f;
    in.joint_speed_rad_s[3] = 0.2f;
    balance_reset(&s);
    body_velocity_t lv, rv;
    assert(body_kinematics_velocity(in.joint_position_rad[0], in.joint_position_rad[1], 0.1f, 0, &lv));
    assert(body_kinematics_velocity(in.joint_position_rad[2], in.joint_position_rad[3], 0, 0.2f, &rv));
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(out.corrected_wheel_rate_rad_s[0] == lv.wheel_housing_rate_rad_s);
    assert(out.corrected_wheel_rate_rad_s[1] == -rv.wheel_housing_rate_rad_s);
    // Every external float, including unused wheel positions, is validated.
    in = neutral();
    float *arrays[] = {in.quaternion, in.gyro_rad_s, in.joint_position_rad, in.joint_speed_rad_s};
    const int sizes[] = {4, 3, BALANCE_JOINT_COUNT, BALANCE_JOINT_COUNT};
    for (int a = 0; a < 4; ++a) {
        for (int i = 0; i < sizes[a]; ++i) {
            float saved = arrays[a][i];
            arrays[a][i] = NAN;
            rejected(&s, &cfg, &in, BALANCE_ERROR_INPUT);
            arrays[a][i] = INFINITY;
            rejected(&s, &cfg, &in, BALANCE_ERROR_INPUT);
            arrays[a][i] = saved;
        }
    }
    for (int i = 0; i < BALANCE_GAIN_COUNT; ++i) {
        cfg.gains[i] = NAN;
        rejected(&s, &cfg, &in, BALANCE_ERROR_CONFIG);
        cfg.gains[i] = 0;
    }
    cfg.pitch_trim_rad = 0.088f;
    rejected(&s, &cfg, &in, BALANCE_ERROR_CONFIG);
    cfg.pitch_trim_rad = 0;
    cfg.pitch_trim_rad = BALANCE_PITCH_TRIM_LIMIT_RAD;
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    cfg.pitch_trim_rad = -BALANCE_PITCH_TRIM_LIMIT_RAD;
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    cfg.pitch_trim_rad = NAN;
    rejected(&s, &cfg, &in, BALANCE_ERROR_CONFIG);
    cfg.pitch_trim_rad = 0;
    cfg.height_limit_m = BALANCE_HEIGHT_LIMIT_MAX_M + 0.001f;
    rejected(&s, &cfg, &in, BALANCE_ERROR_CONFIG);
    cfg.height_limit_m = 0;
    cfg.height_rate_limit_mps = BALANCE_HEIGHT_RATE_LIMIT_MAX_MPS + 0.001f;
    rejected(&s, &cfg, &in, BALANCE_ERROR_CONFIG);
    cfg.height_rate_limit_mps = 0;
    cfg.terrain_roll_level_gain_mps_per_rad =
        BALANCE_TERRAIN_ROLL_LEVEL_GAIN_MAX_MPS_PER_RAD + 0.001f;
    rejected(&s, &cfg, &in, BALANCE_ERROR_CONFIG);
    cfg.terrain_roll_level_gain_mps_per_rad = 0;
    in.target_velocity_mps = NAN;
    rejected(&s, &cfg, &in, BALANCE_ERROR_INPUT);
    in.target_velocity_mps = 0;
    in.target_yaw_rate_rad_s = INFINITY;
    rejected(&s, &cfg, &in, BALANCE_ERROR_INPUT);
    in.target_yaw_rate_rad_s = 0;
    in.dt_s = -0.1f;
    rejected(&s, &cfg, &in, BALANCE_ERROR_INPUT);
    in.dt_s = NAN;
    rejected(&s, &cfg, &in, BALANCE_ERROR_INPUT);
    in.dt_s = 1.01f;
    rejected(&s, &cfg, &in, BALANCE_ERROR_INPUT);
    in = neutral();
    in.quaternion[0] = 0;
    rejected(&s, &cfg, &in, BALANCE_ERROR_INPUT);
    in.quaternion[0] = cosf(0.36f);
    in.quaternion[2] = sinf(0.36f);
    rejected(&s, &cfg, &in, BALANCE_ERROR_ATTITUDE);
    in = neutral();
    in.joint_position_rad[0] = 1;
    rejected(&s, &cfg, &in, BALANCE_ERROR_KINEMATICS);
    in = neutral();
    cfg.gains[BALANCE_BODY_VELOCITY] = FLT_MAX;
    in.target_velocity_mps = 10;
    rejected(&s, &cfg, &in, BALANCE_ERROR_NUMERIC);
    cfg = (balance_config_t){0};
    in = neutral();
    balance_reset(&s);
    in.dt_s = 0.125f;
    in.joint_speed_rad_s[4] = 17;
    for (int i = 0; i < 3; ++i) assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    rejected(&s, &cfg, &in, BALANCE_ERROR_OVERSPEED);
    in.joint_speed_rad_s[4] = 0;
    assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    assert(s.overspeed_time_usec[0] == 0);
    balance_reset(&s);
    in.dt_s = 0.01f;
    in.joint_speed_rad_s[5] = -17;
    for (int i = 0; i < 49; ++i) assert(balance_step(&s, &cfg, &in, &out) == BALANCE_OK);
    rejected(&s, &cfg, &in, BALANCE_ERROR_OVERSPEED);
    puts("portable balance state, control, filters, reference, odometry and safety passed");
    return 0;
}
