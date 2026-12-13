#ifndef CYBERBOT_BALANCE_H
#define CYBERBOT_BALANCE_H

#include <stdbool.h>
#include "body_position_reference.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BALANCE_SAMPLE_PERIOD_S (1.0f / 225.0f)
#define BALANCE_WHEEL_RADIUS_M 0.085f
#define BALANCE_OFFSET_RATE_LIMIT_MPS 0.08f
#define BALANCE_HEIGHT_RATE_LIMIT_MPS 0.02f
#define BALANCE_HEIGHT_LIMIT_M 0.01f
#define BALANCE_HEIGHT_LIMIT_MAX_M 0.05f
#define BALANCE_HEIGHT_RATE_LIMIT_MAX_MPS 0.10f
#define BALANCE_TERRAIN_ROLL_LEVEL_GAIN_MAX_MPS_PER_RAD 1.0f
#define BALANCE_LINKAGE_SPEED_LIMIT_RAD_S 100.0f
#define BALANCE_PITCH_TRIM_LIMIT_RAD 0.0872664626f
#define BALANCE_OFFSET_LIMIT_M 0.03f

enum { BALANCE_LF, BALANCE_LB, BALANCE_RF, BALANCE_RB,
       BALANCE_WHEEL_L, BALANCE_WHEEL_R, BALANCE_JOINT_COUNT };
enum {
    BALANCE_BODY_POSITION, BALANCE_PITCH, BALANCE_BODY_VELOCITY,
    BALANCE_PITCH_RATE, BALANCE_MEAN_OFFSET, BALANCE_MEAN_OFFSET_RATE,
    BALANCE_YAW, BALANCE_YAW_RATE, BALANCE_ROLL, BALANCE_ROLL_RATE,
    BALANCE_DIFFERENTIAL_HEIGHT, BALANCE_DIFFERENTIAL_HEIGHT_RATE,
    BALANCE_STATE_COUNT
};
enum { BALANCE_TORQUE_MEAN, BALANCE_TORQUE_DIFFERENTIAL,
       BALANCE_OFFSET_MEAN, BALANCE_HEIGHT_DIFFERENTIAL, BALANCE_INPUT_COUNT,
       BALANCE_GAIN_COUNT = BALANCE_STATE_COUNT * BALANCE_INPUT_COUNT };

typedef enum {
    BALANCE_OK = 0, BALANCE_ERROR_ARGUMENT, BALANCE_ERROR_CONFIG,
    BALANCE_ERROR_INPUT, BALANCE_ERROR_ATTITUDE, BALANCE_ERROR_KINEMATICS,
    BALANCE_ERROR_OVERSPEED, BALANCE_ERROR_NUMERIC
} balance_result_t;

typedef struct {
    /* Row-major K[4][12], output = -K * error; linkage outputs are m/s. */
    float gains[BALANCE_GAIN_COUNT];
    float pitch_trim_rad; /* Accepted range +/- BALANCE_PITCH_TRIM_LIMIT_RAD. */
    /* Zero selects the safe hardware defaults above. Larger values are intended
     * for explicitly configured simulation and remain bounded by the maxima. */
    float height_limit_m;
    float height_rate_limit_mps;
    /* Simulation-only integral terrain levelling. Zero disables it. Positive
     * roll lowers the right linkage reference and raises the left. */
    float terrain_roll_level_gain_mps_per_rad;
    /* Opt-in SDF/MuJoCo physical -X forward housing convention. Zero/false
     * retains shipped firmware compensation; initialize the entire config. */
    bool model_housing_compensation;
    /* Common fore/aft reference, in logical coordinates. Defaults to zero. */
    float offset_reference_m;
} balance_config_t;

typedef struct {
    float quaternion[4]; /* w, x, y, z; unit quaternion required. */
    float gyro_rad_s[3]; /* x, y, z; NOT degrees/s. */
    float joint_position_rad[BALANCE_JOINT_COUNT];
    float joint_speed_rad_s[BALANCE_JOINT_COUNT];
    float dt_s; /* Finite, [0, 1]; zero evaluates without integration. */
    float target_velocity_mps; /* Physical forward; deadband <0.01 m/s. */
    float target_yaw_rate_rad_s;
} balance_input_t;

typedef struct {
    float position_m, velocity_mps;
    float left_position_m, right_position_m;
    float left_velocity_mps, right_velocity_mps;
} balance_odometry_t;

typedef struct {
    float linkage_position_rad[4]; /* LF, LB, RF, RB */
    float wheel_torque_nm[2]; /* L, R, clamped to +/-4 Nm */
    float error[BALANCE_STATE_COUNT];
    float requested[BALANCE_INPUT_COUNT];
    float limited[BALANCE_INPUT_COUNT];
    float position_m[2], target_m[2]; /* Mean offset, half (right-left) height */
    float raw_rate_mps[2], filtered_rate_mps[2];
    float corrected_wheel_rate_rad_s[2]; /* Encoder + world housing rate */
    float body_position_m, body_velocity_mps, body_target_position_m;
    body_reference_mode_t body_reference_mode;
    float target_velocity_mps, target_yaw_rate_rad_s;
    balance_odometry_t odometry;
} balance_output_t;

/* Explicit per-controller storage. Initialize with balance_reset, not memcpy of
 * another live controller. Fields are public for allocation, not tuning. */
typedef struct {
    bool initialized;
    float target_offset_m, target_height_diff_m;
    float terrain_height_reference_m;
    float offset_rate_mps, height_diff_rate_mps, mean_height_rate_mps;
    float previous_pitch_rad, housing_pitch_rate_rad_s, target_yaw_rad;
    float overspeed_time_usec[2];
    body_position_reference_t body_reference;
    balance_odometry_t odometry;
} balance_state_t;

/* Reset on every transition into balancing. The next successful step seeds
 * targets from measured linkage pose/yaw and anchors the body reference after
 * that sample's odometry update, matching firmware RUNNING entry behavior.
 * Reset clears all control odometry; platform world pose is managed separately. */
void balance_reset(balance_state_t *state);
/* No allocation, clocks, I/O, or platform dependencies. All floats in config
 * and input are validated. Failure leaves state unchanged and zeros output;
 * callers MUST stop actuators rather than apply output on failure. Config may
 * change atomically between calls without resetting filters/references.
 * Caller owns timestamp freshness, command timeout and actuator enable/limits. */
balance_result_t balance_step(balance_state_t *state, const balance_config_t *config,
                              const balance_input_t *input, balance_output_t *output);
/* Validates both IK solutions before exposing any targets. */
bool balance_linkage_targets(float offset_m, float height_diff_m, float positions_rad[4]);

#ifdef __cplusplus
}
#endif
#endif
