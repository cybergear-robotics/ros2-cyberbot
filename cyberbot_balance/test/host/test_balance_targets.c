#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "body_kinematics.h"

static void near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.000002f);
}

static void roundtrip(const body_pose_t *pose)
{
    float front;
    float back;
    body_pose_t measured;
    assert(body_kinematics_inverse(pose, &front, &back));
    assert(front >= -(float)M_PI / 4.0f && front <= 0.0f);
    assert(back >= -(float)M_PI / 4.0f && back <= 0.0f);
    assert(body_kinematics_forward(front, back, &measured));
    near(measured.forward_m, pose->forward_m);
    near(measured.height_m, pose->height_m);
    near(measured.wheel_housing_angle_rad, pose->wheel_housing_angle_rad);
}

int main(void)
{
    body_pose_t neutral;
    assert(body_kinematics_get_safe_neutral_pose(&neutral));
    // Exercise the entire commanded rectangle, including all four corners.
    for (int forward_step = -3; forward_step <= 3; ++forward_step) {
        for (int height_step = -2; height_step <= 2; ++height_step) {
            const float forward = forward_step * 0.01f;
            const float height_diff = height_step * 0.005f;
            body_pose_t left;
            body_pose_t right;
            assert(body_kinematics_balance_targets(forward, height_diff, &left, &right));
            near(left.forward_m, forward);
            near(right.forward_m, forward);
            near(left.height_m, neutral.height_m - height_diff);
            near(right.height_m, neutral.height_m + height_diff);
            near((left.height_m + right.height_m) * 0.5f, neutral.height_m);
            near((right.height_m - left.height_m) * 0.5f, height_diff);
            if (height_diff > 0.0f) {
                assert(right.height_m > left.height_m); // Positive roll: right up.
            } else if (height_diff < 0.0f) {
                assert(right.height_m < left.height_m);
            }
            roundtrip(&left);
            roundtrip(&right);
        }
    }
    body_pose_t left;
    body_pose_t right;
    // Height travel and fore-aft authority cannot be enlarged independently.
    for (int forward_sign = -1; forward_sign <= 1; forward_sign += 2) {
        for (int height_sign = -1; height_sign <= 1; height_sign += 2) {
            assert(body_kinematics_balance_targets(forward_sign * 0.03f,
                height_sign * 0.011f, &left, &right));
            assert(!body_kinematics_balance_targets(forward_sign * 0.03f,
                height_sign * 0.013f, &left, &right));
            assert(!body_kinematics_balance_targets(forward_sign * 0.03f,
                height_sign * 0.02f, &left, &right));
        }
    }
    assert(!body_kinematics_balance_targets(1.0f, 0.0f, &left, &right));
    assert(!body_kinematics_balance_targets(0.0f, 0.2f, &left, &right));
    assert(!body_kinematics_balance_targets(NAN, 0.0f, &left, &right));
    assert(!body_kinematics_balance_targets(0.0f, INFINITY, &left, &right));
    assert(!body_kinematics_balance_targets(0.0f, 0.0f, NULL, &right));

    puts("balance target kinematics tests passed");
    return 0;
}
