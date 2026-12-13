#include <math.h>
#include <stddef.h>

#include "body_kinematics.h"

bool wheel_housing_get_world_rates_from_velocity(float body_pitch_rate_rad_s,
                                                 const body_velocity_t *left_velocity,
                                                 const body_velocity_t *right_velocity,
                                                 float *left_rate_rad_s, float *right_rate_rad_s)
{
    if (!left_velocity || !right_velocity || !left_rate_rad_s || !right_rate_rad_s
        || !isfinite(body_pitch_rate_rad_s) || !isfinite(left_velocity->wheel_housing_rate_rad_s)
        || !isfinite(right_velocity->wheel_housing_rate_rad_s)) {
        return false;
    }
    const float left = left_velocity->wheel_housing_rate_rad_s + body_pitch_rate_rad_s;
    const float right = -right_velocity->wheel_housing_rate_rad_s + body_pitch_rate_rad_s;
    if (!isfinite(left) || !isfinite(right)) {
        return false;
    }
    *left_rate_rad_s = left;
    *right_rate_rad_s = right;
    return true;
}

bool wheel_housing_get_world_angles_from_pose(float body_pitch_rad,
                                             const body_pose_t *left_pose,
                                             const body_pose_t *right_pose,
                                             float *left_angle_rad, float *right_angle_rad)
{
    if (!left_pose || !right_pose || !left_angle_rad || !right_angle_rad
        || !isfinite(body_pitch_rad) || !isfinite(left_pose->wheel_housing_angle_rad)
        || !isfinite(right_pose->wheel_housing_angle_rad)) {
        return false;
    }
    const float left = left_pose->wheel_housing_angle_rad + body_pitch_rad;
    const float right = -right_pose->wheel_housing_angle_rad + body_pitch_rad;
    if (!isfinite(left) || !isfinite(right)) {
        return false;
    }
    *left_angle_rad = left;
    *right_angle_rad = right;
    return true;
}

#define UPPER_LINK_LENGTH_M 0.12f
#define LOWER_LINK_LENGTH_M 0.18f
#define MOTOR_DISTANCE_M 0.10f
#define PI_F 3.14159265358979323846f
#define JOINT_MIN_ANGLE_RAD (-45.0f * PI_F / 180.0f)
#define JOINT_MAX_ANGLE_RAD 0.0f
#define SAFE_NEUTRAL_HEIGHT_M 0.12510979f
#define EPSILON 0.000001f

typedef struct {
    float x;
    float z;
} point_t;

static float clamp(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

static float distance(point_t first, point_t second)
{
    return hypotf(second.x - first.x, second.z - first.z);
}

static float normalize_angle(float angle)
{
    while (angle > PI_F) {
        angle -= 2.0f * PI_F;
    }
    while (angle < -PI_F) {
        angle += 2.0f * PI_F;
    }
    return angle;
}

static bool is_joint_angle_valid(float angle)
{
    return angle >= JOINT_MIN_ANGLE_RAD - EPSILON && angle <= JOINT_MAX_ANGLE_RAD + EPSILON;
}

static bool select_joint_angle(point_t motor, point_t wheel, bool front_link, float *joint_angle)
{
    const float wheel_distance = distance(motor, wheel);
    if (wheel_distance < EPSILON
        || wheel_distance > UPPER_LINK_LENGTH_M + LOWER_LINK_LENGTH_M
        || wheel_distance < fabsf(UPPER_LINK_LENGTH_M - LOWER_LINK_LENGTH_M)) {
        return false;
    }

    const float base_angle = atan2f(wheel.z - motor.z, wheel.x - motor.x);
    const float cosine = clamp((UPPER_LINK_LENGTH_M * UPPER_LINK_LENGTH_M
        + wheel_distance * wheel_distance - LOWER_LINK_LENGTH_M * LOWER_LINK_LENGTH_M)
        / (2.0f * UPPER_LINK_LENGTH_M * wheel_distance), -1.0f, 1.0f);
    const float offset = acosf(cosine);

    for (int sign = -1; sign <= 1; sign += 2) {
        const float link_angle = normalize_angle(base_angle + sign * offset);
        const float candidate = front_link
            ? -link_angle
            : normalize_angle(link_angle - PI_F);
        if (is_joint_angle_valid(candidate)) {
            *joint_angle = candidate;
            return true;
        }
    }
    return false;
}

static bool forward(float front_angle_rad, float back_angle_rad,
                    body_pose_t *body_pose, float *back_lower_angle_rad)
{
    if (!body_pose || !is_joint_angle_valid(front_angle_rad)
        || !is_joint_angle_valid(back_angle_rad)) {
        return false;
    }

    const point_t front_motor = {MOTOR_DISTANCE_M * 0.5f, 0.0f};
    const point_t back_motor = {-MOTOR_DISTANCE_M * 0.5f, 0.0f};
    const point_t front_hinge = {
        front_motor.x + UPPER_LINK_LENGTH_M * cosf(front_angle_rad),
        front_motor.z - UPPER_LINK_LENGTH_M * sinf(front_angle_rad),
    };
    const point_t back_hinge = {
        back_motor.x - UPPER_LINK_LENGTH_M * cosf(back_angle_rad),
        back_motor.z - UPPER_LINK_LENGTH_M * sinf(back_angle_rad),
    };
    const float hinge_distance = distance(front_hinge, back_hinge);
    if (hinge_distance < EPSILON || hinge_distance > 2.0f * LOWER_LINK_LENGTH_M) {
        return false;
    }

    const point_t midpoint = {
        (front_hinge.x + back_hinge.x) * 0.5f,
        (front_hinge.z + back_hinge.z) * 0.5f,
    };
    const float height_from_hinges = sqrtf(fmaxf(0.0f,
        LOWER_LINK_LENGTH_M * LOWER_LINK_LENGTH_M - hinge_distance * hinge_distance * 0.25f));
    const float perpendicular_x = -(back_hinge.z - front_hinge.z) / hinge_distance;
    const float perpendicular_z = (back_hinge.x - front_hinge.x) / hinge_distance;
    const point_t first_wheel = {
        midpoint.x + height_from_hinges * perpendicular_x,
        midpoint.z + height_from_hinges * perpendicular_z,
    };
    const point_t second_wheel = {
        midpoint.x - height_from_hinges * perpendicular_x,
        midpoint.z - height_from_hinges * perpendicular_z,
    };
    const point_t wheel = first_wheel.z > second_wheel.z ? first_wheel : second_wheel;

    body_pose->forward_m = -wheel.x;
    body_pose->height_m = wheel.z;
    body_pose->wheel_housing_angle_rad = atan2f(wheel.z - front_hinge.z,
                                                wheel.x - front_hinge.x);
    if (back_lower_angle_rad) {
        *back_lower_angle_rad = atan2f(wheel.z - back_hinge.z, wheel.x - back_hinge.x);
    }
    return true;
}

bool body_kinematics_forward(float front_angle_rad, float back_angle_rad,
                             body_pose_t *body_pose)
{
    return forward(front_angle_rad, back_angle_rad, body_pose, NULL);
}

bool body_kinematics_model_joints(float front_angle_rad, float back_angle_rad,
                                 bool right_side, body_model_joints_t *joints)
{
    body_pose_t pose;
    float back_lower;
    if (!joints || !forward(front_angle_rad, back_angle_rad, &pose, &back_lower)) {
        return false;
    }
    const float front_lower = pose.wheel_housing_angle_rad;
    body_model_joints_t result;
    /* SDF joint-frame zeros, not motor calibration. Housing endpoints are
       (0.169804, 0.0597219) left and (0.169924, 0.0593792) right. */
    if (right_side) {
        result.front_rad = -front_angle_rad - 0.00294486f;
        result.back_rad = back_angle_rad - 0.00176296f;
        result.passive_front_rad = PI_F - front_lower - front_angle_rad
            - 0.3361808672473440f;
        result.passive_back_rad = back_angle_rad + 0.334797f - back_lower;
    } else {
        result.front_rad = front_angle_rad + 0.00691612f;
        result.back_rad = -back_angle_rad - 0.00130149f;
        result.passive_front_rad = front_lower + front_angle_rad + 0.339850f - PI_F;
        result.passive_back_rad = back_lower - back_angle_rad - 0.3381981000508269f;
    }
    *joints = result;
    return true;
}

bool body_kinematics_inverse(const body_pose_t *body_pose,
                             float *front_angle_rad, float *back_angle_rad)
{
    if (body_pose->height_m <= 0.0f) {
        return false;
    }

    const point_t front_motor = {MOTOR_DISTANCE_M * 0.5f, 0.0f};
    const point_t back_motor = {-MOTOR_DISTANCE_M * 0.5f, 0.0f};
    const point_t wheel = {-body_pose->forward_m, body_pose->height_m};

    return select_joint_angle(front_motor, wheel, true, front_angle_rad)
        && select_joint_angle(back_motor, wheel, false, back_angle_rad);
}

bool body_kinematics_state(float front_angle_rad, float back_angle_rad,
                           float front_rate_rad_s, float back_rate_rad_s,
                           body_pose_t *body_pose, body_velocity_t *velocity)
{
    body_pose_t pose;
    if (!body_pose || !velocity || !isfinite(front_angle_rad) || !isfinite(back_angle_rad)
        || !isfinite(front_rate_rad_s) || !isfinite(back_rate_rad_s)
        || !body_kinematics_forward(front_angle_rad, back_angle_rad, &pose)
        || !isfinite(pose.forward_m) || !isfinite(pose.height_m)
        || !isfinite(pose.wheel_housing_angle_rad)) {
        return false;
    }

    const float front_sin = sinf(front_angle_rad);
    const float front_cos = cosf(front_angle_rad);
    const float back_sin = sinf(back_angle_rad);
    const float back_cos = cosf(back_angle_rad);
    const point_t a = {
        -pose.forward_m - (MOTOR_DISTANCE_M * 0.5f + UPPER_LINK_LENGTH_M * front_cos),
        pose.height_m + UPPER_LINK_LENGTH_M * front_sin,
    };
    const point_t b = {
        -pose.forward_m - (-MOTOR_DISTANCE_M * 0.5f - UPPER_LINK_LENGTH_M * back_cos),
        pose.height_m + UPPER_LINK_LENGTH_M * back_sin,
    };
    const float determinant = a.x * b.z - a.z * b.x;
    // Determinant has units m^2; near-collinear lower links cannot be inverted.
    if (!isfinite(determinant) || fabsf(determinant) < EPSILON) {
        return false;
    }
    const float rhs_a = -UPPER_LINK_LENGTH_M * front_rate_rad_s
        * (a.x * front_sin + a.z * front_cos);
    const float rhs_b = UPPER_LINK_LENGTH_M * back_rate_rad_s
        * (b.x * back_sin - b.z * back_cos);
    body_velocity_t result = {
        .forward_mps = -(rhs_a * b.z - a.z * rhs_b) / determinant,
        .height_mps = (a.x * rhs_b - rhs_a * b.x) / determinant,
    };
    // Differentiate atan2(a.z, a.x) using axle velocity relative to the front hinge.
    const float relative_x_mps = -result.forward_mps
        + UPPER_LINK_LENGTH_M * front_sin * front_rate_rad_s;
    const float relative_z_mps = result.height_mps
        + UPPER_LINK_LENGTH_M * front_cos * front_rate_rad_s;
    result.wheel_housing_rate_rad_s = (a.x * relative_z_mps - a.z * relative_x_mps)
        / (a.x * a.x + a.z * a.z);
    const float rear_relative_x_mps = -result.forward_mps
        - UPPER_LINK_LENGTH_M * back_sin * back_rate_rad_s;
    const float rear_relative_z_mps = result.height_mps
        + UPPER_LINK_LENGTH_M * back_cos * back_rate_rad_s;
    result.rear_housing_rate_rad_s = (b.x * rear_relative_z_mps - b.z * rear_relative_x_mps)
        / (b.x * b.x + b.z * b.z);
    if (!isfinite(result.forward_mps) || !isfinite(result.height_mps)
        || !isfinite(result.wheel_housing_rate_rad_s)
        || !isfinite(result.rear_housing_rate_rad_s)) {
        return false;
    }
    *body_pose = pose;
    *velocity = result;
    return true;
}

bool body_kinematics_velocity(float front_angle_rad, float back_angle_rad,
                              float front_rate_rad_s, float back_rate_rad_s,
                              body_velocity_t *velocity)
{
    body_pose_t pose;
    return body_kinematics_state(front_angle_rad, back_angle_rad,
                                 front_rate_rad_s, back_rate_rad_s, &pose, velocity);
}

bool body_kinematics_get_safe_neutral_pose(body_pose_t *body_pose)
{
    body_pose->forward_m = 0.0f;
    body_pose->height_m = SAFE_NEUTRAL_HEIGHT_M;
    return true;
}

bool body_kinematics_get_safe_neutral_angles(float *front_angle_rad, float *back_angle_rad)
{
    const body_pose_t pose = {.forward_m = 0.0f, .height_m = SAFE_NEUTRAL_HEIGHT_M};
    return body_kinematics_inverse(&pose, front_angle_rad, back_angle_rad);
}

bool body_kinematics_balance_targets(float mean_forward_m, float height_diff_m,
                                     body_pose_t *left_pose, body_pose_t *right_pose)
{
    if (!left_pose || !right_pose || !isfinite(mean_forward_m) || !isfinite(height_diff_m)) {
        return false;
    }
    body_pose_t left = {.forward_m = mean_forward_m,
                        .height_m = SAFE_NEUTRAL_HEIGHT_M - height_diff_m};
    body_pose_t right = {.forward_m = mean_forward_m,
                         .height_m = SAFE_NEUTRAL_HEIGHT_M + height_diff_m};
    float front_angle;
    float back_angle;
    if (!body_kinematics_inverse(&left, &front_angle, &back_angle)
        || !body_kinematics_forward(front_angle, back_angle, &left)
        || !body_kinematics_inverse(&right, &front_angle, &back_angle)
        || !body_kinematics_forward(front_angle, back_angle, &right)) {
        return false;
    }
    // Keep the requested coordinates exact; FK supplies the housing angles.
    left.forward_m = right.forward_m = mean_forward_m;
    left.height_m = SAFE_NEUTRAL_HEIGHT_M - height_diff_m;
    right.height_m = SAFE_NEUTRAL_HEIGHT_M + height_diff_m;
    *left_pose = left;
    *right_pose = right;
    return true;
}
