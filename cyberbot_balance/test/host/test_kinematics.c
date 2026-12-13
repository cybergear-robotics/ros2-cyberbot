#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <time.h>

#include "body_kinematics.h"

static void near(float actual, float expected, float tolerance)
{
    assert(isfinite(actual));
    if (fabsf(actual - expected) >= tolerance) {
        fprintf(stderr, "actual %.9f, expected %.9f, tolerance %.9f\n", actual, expected, tolerance);
    }
    assert(fabsf(actual - expected) < tolerance);
}

static void test_jacobian(void)
{
    unsigned tested = 0;
    // Large enough to avoid cancellation in the single-precision FK oracle.
    const float step_s = 0.002f;
    const float rates[][2] = {{0.0f, 0.0f}, {0.4f, 0.4f}, {0.3f, -0.2f}, {-0.7f, 0.1f}};
    for (int front_step = 1; front_step < 32; ++front_step) {
        for (int back_step = 1; back_step < 32; ++back_step) {
            const float front = -(float)M_PI * front_step / 128.0f;
            const float back = -(float)M_PI * back_step / 128.0f;
            for (unsigned r = 0; r < sizeof(rates) / sizeof(rates[0]); ++r) {
                body_pose_t before;
                body_pose_t after;
                body_velocity_t velocity;
                body_pose_t pose;
                body_pose_t expected_pose;
                body_velocity_t expected_velocity;
                assert(body_kinematics_forward(front - step_s * rates[r][0],
                                               back - step_s * rates[r][1], &before));
                assert(body_kinematics_forward(front + step_s * rates[r][0],
                                               back + step_s * rates[r][1], &after));
                assert(body_kinematics_state(front, back, rates[r][0], rates[r][1],
                                             &pose, &velocity));
                assert(body_kinematics_forward(front, back, &expected_pose));
                assert(body_kinematics_velocity(front, back, rates[r][0], rates[r][1],
                                                &expected_velocity));
                assert(pose.forward_m == expected_pose.forward_m);
                assert(pose.height_m == expected_pose.height_m);
                assert(pose.wheel_housing_angle_rad == expected_pose.wheel_housing_angle_rad);
                assert(velocity.forward_mps == expected_velocity.forward_mps);
                assert(velocity.height_mps == expected_velocity.height_mps);
                assert(velocity.wheel_housing_rate_rad_s
                       == expected_velocity.wheel_housing_rate_rad_s);
                near(velocity.forward_mps, (after.forward_m - before.forward_m) / (2.0f * step_s),
                     0.00004f);
                near(velocity.height_mps, (after.height_m - before.height_m) / (2.0f * step_s),
                     0.00004f);
                near(velocity.wheel_housing_rate_rad_s,
                     remainderf(after.wheel_housing_angle_rad - before.wheel_housing_angle_rad,
                                2.0f * (float)M_PI) / (2.0f * step_s), 0.00015f);
                const float beta_before = atan2f(before.height_m + .12f * sinf(back - step_s * rates[r][1]),
                    -before.forward_m + .05f + .12f * cosf(back - step_s * rates[r][1]));
                const float beta_after = atan2f(after.height_m + .12f * sinf(back + step_s * rates[r][1]),
                    -after.forward_m + .05f + .12f * cosf(back + step_s * rates[r][1]));
                near(velocity.rear_housing_rate_rad_s,
                     (beta_after - beta_before) / (2.0f * step_s), 0.00015f);
                assert(velocity.rear_housing_rate_rad_s == expected_velocity.rear_housing_rate_rad_s);
                if (r == 0) {
                    assert(velocity.forward_mps == 0.0f && velocity.height_mps == 0.0f);
                    assert(velocity.wheel_housing_rate_rad_s == 0.0f);
                    assert(velocity.rear_housing_rate_rad_s == 0.0f);
                }
                ++tested;
            }
        }
    }
    printf("analytic Jacobian matches %u symmetric derivative cases\n", tested);
}

static void test_held_feedback(void)
{
    const float imu_dt = 1.0f / 225.0f;
    const float motor_dt = 0.05f;
    const float rate = 0.1f;
    float previous_height = 0.0f;
    float next_motor_time = 0.0f;
    float held_angle = -0.5f;
    float analytic_peak = 0.0f;
    float difference_peak = 0.0f;
    float previous_analytic_rate = 0.0f;
    unsigned held_samples = 0;
    for (int tick = 0; tick < 225; ++tick) {
        const float now = tick * imu_dt;
        const bool updated = now >= next_motor_time;
        if (updated) {
            held_angle = -0.5f + rate * next_motor_time;
            next_motor_time += motor_dt;
        }
        body_pose_t pose;
        body_velocity_t velocity;
        assert(body_kinematics_forward(held_angle, held_angle, &pose));
        assert(body_kinematics_velocity(held_angle, held_angle, rate, rate, &velocity));
        assert(velocity.height_mps < -0.005f && velocity.height_mps > -0.03f);
        near(velocity.forward_mps, 0.0f, 0.000001f);
        analytic_peak = fmaxf(analytic_peak, fabsf(velocity.height_mps));
        if (tick > 0) {
            assert(fabsf(velocity.height_mps - previous_analytic_rate) < 0.0002f);
            const float difference_rate = (pose.height_m - previous_height) / imu_dt;
            difference_peak = fmaxf(difference_peak, fabsf(difference_rate));
            if (!updated) {
                assert(difference_rate == 0.0f);
                assert(velocity.height_mps == previous_analytic_rate);
                ++held_samples;
            }
        }
        previous_height = pose.height_m;
        previous_analytic_rate = velocity.height_mps;
    }
    assert(held_samples > 190);
    assert(difference_peak > 8.0f * analytic_peak);
    printf("50-ms feedback / 225-Hz IMU: analytic peak %.6f, differenced peak %.6f m/s\n",
           analytic_peak, difference_peak);
}

static void test_invalid_velocity(void)
{
    body_velocity_t velocity = {123.0f, 456.0f, 789.0f, 321.0f};
    const float invalid[] = {NAN, INFINITY, -INFINITY};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        assert(!body_kinematics_velocity(invalid[i], -0.3f, 0.1f, 0.1f, &velocity));
        assert(!body_kinematics_velocity(-0.3f, invalid[i], 0.1f, 0.1f, &velocity));
        assert(!body_kinematics_velocity(-0.3f, -0.3f, invalid[i], 0.1f, &velocity));
        assert(!body_kinematics_velocity(-0.3f, -0.3f, 0.1f, invalid[i], &velocity));
    }
    assert(!body_kinematics_velocity(0.1f, -0.3f, 0.0f, 0.0f, &velocity));
    assert(!body_kinematics_velocity(-0.3f, -0.3f, 0.0f, 0.0f, NULL));
    // Coincident hinges are singular, but outside the allowed [-pi/4, 0] range.
    // Within that range the geometry cannot reach a zero determinant.
    const float coincident = acosf(-0.05f / 0.12f);
    assert(!body_kinematics_velocity(coincident, coincident, 0.1f, 0.1f, &velocity));
    assert(velocity.forward_mps == 123.0f && velocity.height_mps == 456.0f);
    assert(velocity.wheel_housing_rate_rad_s == 789.0f);
    assert(velocity.rear_housing_rate_rad_s == 321.0f);
    assert(body_kinematics_velocity(0.0f, 0.0f, 0.0f, 0.0f, &velocity));
    assert(body_kinematics_velocity(-(float)M_PI / 4.0f, -(float)M_PI / 4.0f,
                                    0.0f, 0.0f, &velocity));
}

static void test_invalid_state(void)
{
    const float invalid[] = {NAN, INFINITY, -INFINITY};
    float inputs[][4] = {
        {-0.3f, -0.3f, 0.1f, 0.1f},
        {0.1f, -0.3f, 0.1f, 0.1f},
        {-0.3f, 0.1f, 0.1f, 0.1f},
        {-0.8f, -0.3f, 0.1f, 0.1f},
        {-0.3f, -0.8f, 0.1f, 0.1f},
        {acosf(-0.05f / 0.12f), acosf(-0.05f / 0.12f), 0.1f, 0.1f},
    };
    for (unsigned i = 0; i < sizeof(inputs) / sizeof(inputs[0]); ++i) {
        body_pose_t pose = {12.0f, 34.0f, 56.0f};
        body_velocity_t velocity = {123.0f, 456.0f, 789.0f, 321.0f};
        if (i == 0) {
            for (unsigned j = 0; j < sizeof(invalid) / sizeof(invalid[0]); ++j) {
                for (unsigned k = 0; k < 4; ++k) {
                    const float saved = inputs[i][k];
                    inputs[i][k] = invalid[j];
                    assert(!body_kinematics_state(inputs[i][0], inputs[i][1], inputs[i][2],
                                                  inputs[i][3], &pose, &velocity));
                    inputs[i][k] = saved;
                    assert(pose.forward_m == 12.0f && pose.height_m == 34.0f
                           && pose.wheel_housing_angle_rad == 56.0f);
        assert(velocity.forward_mps == 123.0f && velocity.height_mps == 456.0f
                && velocity.wheel_housing_rate_rad_s == 789.0f);
        assert(velocity.rear_housing_rate_rad_s == 321.0f);
                }
            }
            assert(!body_kinematics_state(-0.3f, -0.3f, 0.1f, 0.1f, NULL, &velocity));
            assert(!body_kinematics_state(-0.3f, -0.3f, 0.1f, 0.1f, &pose, NULL));
            assert(!body_kinematics_state(-0.3f, -0.3f, 0.1f, 0.1f, NULL, NULL));
        } else {
            assert(!body_kinematics_state(inputs[i][0], inputs[i][1], inputs[i][2],
                                          inputs[i][3], &pose, &velocity));
        }
        assert(pose.forward_m == 12.0f && pose.height_m == 34.0f
               && pose.wheel_housing_angle_rad == 56.0f);
        assert(velocity.forward_mps == 123.0f && velocity.height_mps == 456.0f
               && velocity.wheel_housing_rate_rad_s == 789.0f);
    }
    body_pose_t pose;
    body_velocity_t velocity;
    const float limits[] = {0.0f, -(float)M_PI / 4.0f};
    for (unsigned f = 0; f < 2; ++f) {
        for (unsigned b = 0; b < 2; ++b) {
            assert(body_kinematics_state(limits[f], limits[b], 0.0f, 0.0f, &pose, &velocity));
        }
    }
}

static void test_state_performance(void)
{
    body_pose_t pose;
    body_velocity_t velocity;
    volatile float checksum = 0.0f;
    double elapsed[2];
    for (unsigned combined = 0; combined < 2; ++combined) {
        const clock_t start = clock();
        for (unsigned i = 0; i < 200000; ++i) {
            const float front = -0.1f - 0.001f * (i % 600);
            if (combined) {
                assert(body_kinematics_state(front, -0.4f, 0.3f, -0.2f, &pose, &velocity));
            } else {
                assert(body_kinematics_forward(front, -0.4f, &pose));
                assert(body_kinematics_velocity(front, -0.4f, 0.3f, -0.2f, &velocity));
            }
            checksum += pose.height_m + velocity.height_mps;
        }
        elapsed[combined] = (double)(clock() - start) / CLOCKS_PER_SEC;
    }
    assert(isfinite(checksum));
    // Report timing rather than making host scheduling noise a test failure.
    printf("200000 states: forward+velocity %.6f s, combined %.6f s\n",
           elapsed[0], elapsed[1]);
}

int main(void)
{
    test_jacobian();
    test_held_feedback();
    test_invalid_velocity();
    test_invalid_state();
    test_state_performance();
    puts("kinematics tests passed");
    return 0;
}
