#ifndef LOCOMOTION_BODY_KINEMATICS_H
#define LOCOMOTION_BODY_KINEMATICS_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float forward_m;
    float height_m;
    float wheel_housing_angle_rad;
} body_pose_t;

typedef struct {
    float forward_mps;
    float height_mps;
    /* alpha_dot: front lower-link angle derivative, same logical plane as pose. */
    float wheel_housing_rate_rad_s;
    /* beta_dot: rear lower-link angle atan2(axle.z - rear_hinge.z,
     * axle.x - rear_hinge.x) in the same logical plane as the front angle.
     * SDF left housing follows this branch; right follows the front branch. */
    float rear_housing_rate_rad_s;
} body_velocity_t;

typedef struct {
    float front_rad;
    float back_rad;
    float passive_front_rad;
    float passive_back_rad;
} body_model_joints_t;

// Model-relative rotations for cyberbot_description/sdf/robot.sdf, not motor
// commands. Same assembly branch and [-pi/4, 0] range as forward kinematics.
// Output unchanged on invalid input. No geometry is solved outside this module.
bool body_kinematics_model_joints(float front_angle_rad, float back_angle_rad,
                                 bool right_side, body_model_joints_t *joints);

// Angles are logical joint angles: 0 rad points outward and negative angles
// move the upper links down toward the wheel axle.
bool body_kinematics_forward(float front_angle_rad, float back_angle_rad,
                             body_pose_t *body_pose);
// Combined pose and analytic velocity with one forward-kinematics solve.
// Both outputs are required and unchanged on invalid input or singular geometry.
bool body_kinematics_state(float front_angle_rad, float back_angle_rad,
                           float front_rate_rad_s, float back_rate_rad_s,
                           body_pose_t *body_pose, body_velocity_t *velocity);
// Analytic circle-constraint Jacobian using logical rad/s joint feedback.
// Housing rate is the derivative of body_pose_t.wheel_housing_angle_rad.
// Rejects invalid poses/rates and singular geometry; output unchanged on failure.
bool body_kinematics_velocity(float front_angle_rad, float back_angle_rad,
                              float front_rate_rad_s, float back_rate_rad_s,
                              body_velocity_t *velocity);
bool body_kinematics_inverse(const body_pose_t *body_pose,
                             float *front_angle_rad, float *back_angle_rad);
bool body_kinematics_get_safe_neutral_pose(body_pose_t *body_pose);
bool body_kinematics_get_safe_neutral_angles(float *front_angle_rad, float *back_angle_rad);
// Positive differential height raises the right side; forward is common to both.
// Returns false unless both targets satisfy the linkage joint limits.
bool body_kinematics_balance_targets(float mean_forward_m, float height_diff_m,
                                     body_pose_t *left_pose, body_pose_t *right_pose);

/* Shipped firmware housing convention: front-link sign L +1 / R -1,
 * body pitch +1. This is NOT the SDF physical -X forward convention selected
 * by balance_config_t.model_housing_compensation. Rates are rad/s.
 * Outputs remain unchanged on invalid input. */
bool wheel_housing_get_world_rates_from_velocity(float body_pitch_rate_rad_s,
                                                 const body_velocity_t *left_velocity,
                                                 const body_velocity_t *right_velocity,
                                                 float *left_rate_rad_s, float *right_rate_rad_s);
bool wheel_housing_get_world_angles_from_pose(float body_pitch_rad,
                                             const body_pose_t *left_pose,
                                             const body_pose_t *right_pose,
                                             float *left_angle_rad, float *right_angle_rad);

#ifdef __cplusplus
}
#endif
#endif
