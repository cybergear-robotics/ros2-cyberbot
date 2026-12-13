#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "body_position_reference.h"

static void near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 2e-6f);
}

static float quiet(body_position_reference_t *r, float position, float dt)
{
    return body_position_reference_update(r, position, 0, 0, 0, 0, dt);
}

static void start_settling(body_position_reference_t *r)
{
    body_position_reference_reset(r, 0);
    near(body_position_reference_update(r, 0, 0, 0, 0, 0.1f, 0.05f), 0);
    near(quiet(r, 0, 0.05f), 0);
    assert(r->mode == BODY_REFERENCE_SETTLING);
    near(r->quiet_time_s, 0);
}

static void test_geometry(void)
{
    float p, v;
    near(BODY_BASE_ATTACHMENT_HEIGHT_M, 0.108809f);
    body_position_estimate(1, 0.4f, 0.03f, 0.2f, 0.02f, 0.01f, 0, 0, &p, &v);
    near(p, 1.03f);
    near(v, 0.42f);

    /* Sign regressions: axle +model X means body +physical forward;
     * positive pitch with an axle below the origin means body -forward. */
    body_position_estimate(0, 0, 0.03f, 0.2f, 0, 0, 0, 0, &p, &v);
    near(p, 0.03f);
    body_position_estimate(0, 0, 0, 0.2f, 0, 0, 0.25f, 0, &p, &v);
    assert(p < -0.02f);
    body_position_estimate(0, 0, 0, 0.2f, 0.01f, 0, 0, 0, &p, &v);
    near(v, 0.01f);
    body_position_estimate(0, 0, 0, 0.2f, 0, 0.01f, 0.25f, 0, &p, &v);
    assert(v < 0);
    body_position_estimate(0, 0, 0, 0.2f, 0, 0, 0, 0.1f, &p, &v);
    assert(v < 0);

    /* Independent SDF oracle: axle=(offset, 0, 0.108809-height),
     * RotY=[[cos,0,sin],[0,1,0],[-sin,0,cos]]. Transform in model
     * coordinates first, then negate model X to obtain physical forward. */
    for (int i = -12; i <= 12; ++i) {
        const double angle = i * 0.05;
        const double offset = 0.025 + i * 0.001;
        const double height = 0.18 + i * 0.002;
        const double axle_x = offset;
        const double axle_z = 0.108809 - height;
        const double angular_rate = -0.3;
        const double rotated_axle_x = cos(angle) * axle_x + sin(angle) * axle_z;
        const double rotated_axle_z = -sin(angle) * axle_x + cos(angle) * axle_z;
        const double rotated_axle_vx = cos(angle) * 0.012 + sin(angle) * 0.007
            + rotated_axle_z * angular_rate;
        const double body_model_x = -0.7;
        const double wheel_model_x = body_model_x + rotated_axle_x;
        const double wheel_model_vx = rotated_axle_vx;
        body_position_estimate((float)-wheel_model_x, (float)-wheel_model_vx, (float)offset,
                               (float)height, 0.012f, -0.007f, (float)angle,
                               (float)angular_rate, &p, &v);
        near(p, 0.7f);
        near(v, 0);

        const float h = 0.001f;
        float before, after, unused;
        body_position_estimate(0.4f - 0.2f * h, 0.2f,
                               (float)offset - 0.012f * h, (float)height + 0.007f * h,
                               0.012f, -0.007f, (float)angle + 0.3f * h,
                               -0.3f, &before, &unused);
        body_position_estimate(0.4f + 0.2f * h, 0.2f,
                               (float)offset + 0.012f * h, (float)height - 0.007f * h,
                               0.012f, -0.007f, (float)angle - 0.3f * h,
                               -0.3f, &after, &unused);
        body_position_estimate(0.4f, 0.2f, (float)offset, (float)height,
                               0.012f, -0.007f, (float)angle, -0.3f, &p, &v);
        assert(fabsf(v - (after - before) / (2 * h)) < 4e-5f);
    }
}

static void test_commands_and_latch(void)
{
    body_position_reference_t r;
    body_position_reference_reset(&r, 1);
    assert(r.mode == BODY_REFERENCE_HOLDING);
    near(r.target_position_m, 1);
    near(r.quiet_time_s, 0);
    near(r.displaced_time_s, 0);
    near(quiet(&r, 1.01f, 0.05f), 0.01f);

    /* No internal command deadband, no integrated position target. */
    near(body_position_reference_update(&r, 2, 0, 0, 0, 0.001f, 0.05f), 0);
    assert(r.mode == BODY_REFERENCE_DRIVING);
    near(r.target_position_m, 2);
    near(body_position_reference_update(&r, 3, 0, 0, 0, -0.4f, 0.05f), 0);
    near(r.target_position_m, 3);
    /* A caller's command timeout is represented by command == 0. */
    near(body_position_reference_update(&r, 3.1f, 0.1f, 0, 0, 0, 0.05f), 0);
    assert(r.mode == BODY_REFERENCE_SETTLING);
    near(r.target_position_m, 3);
    for (int i = 0; i < 7; ++i) {
        near(quiet(&r, 3.2f, 0.05f), 0);
        assert(r.mode == BODY_REFERENCE_SETTLING);
    }
    near(quiet(&r, 3.2f, 0.05f), 0);
    assert(r.mode == BODY_REFERENCE_HOLDING);
    near(r.target_position_m, 3.2f);
    near(r.quiet_time_s, 0);

    start_settling(&r);
    quiet(&r, 0, 0.05f);
    body_position_reference_update(&r, 0.5f, 0, 0, 0, -0.001f, 0.05f);
    assert(r.mode == BODY_REFERENCE_DRIVING);
    near(r.target_position_m, 0.5f);
    near(r.quiet_time_s, 0);
    near(r.displaced_time_s, 0);
    body_position_reference_reset(&r, -2);
    assert(r.mode == BODY_REFERENCE_HOLDING);
    near(r.target_position_m, -2);
}

static void test_holding_escape(void)
{
    body_position_reference_t r;
    for (int sign = -1; sign <= 1; sign += 2) {
        body_position_reference_reset(&r, 0);
        near(quiet(&r, sign * 0.08f, 0), 0);
        assert(r.mode == BODY_REFERENCE_SETTLING);
        near(r.target_position_m, 0);
        body_position_reference_reset(&r, 0);
        near(body_position_reference_update(&r, 0, 0, sign * 0.20f, 0, 0, NAN), 0);
        assert(r.mode == BODY_REFERENCE_SETTLING);

        body_position_reference_reset(&r, 0);
        for (int i = 0; i < 2; ++i) {
            near(quiet(&r, sign * 0.03f, 0.05f), sign * 0.03f);
        }
        for (int i = 0; i < 20; ++i) {
            quiet(&r, sign * 0.02f, 0.05f);
        }
        near(r.displaced_time_s, 0.1f);
        near(quiet(&r, sign * 0.03f, 0.05f), 0);
        assert(r.mode == BODY_REFERENCE_SETTLING);

        body_position_reference_reset(&r, 0);
        quiet(&r, sign * 0.03f, 0.05f);
        quiet(&r, sign * 0.019f, 0.05f);
        near(r.displaced_time_s, 0);
        quiet(&r, sign * 0.03f, 0.05f);
        assert(r.mode == BODY_REFERENCE_HOLDING);
        for (int i = 0; i < 100; ++i) {
            near(quiet(&r, sign * 0.01f, 0.05f), sign * 0.01f);
        }
        near(r.target_position_m, 0);
    }
}

static void test_quiet_and_trim(void)
{
    body_position_reference_t r;
    const float unstable[][3] = {
        {0.02f, 0, 0}, {-0.02f, 0, 0},
        {0, 0.06f, 0}, {0, -0.06f, 0},
        {0, 0, 0.12f}, {0, 0, -0.12f}
    };
    for (unsigned j = 0; j < sizeof unstable / sizeof unstable[0]; ++j) {
        start_settling(&r);
        for (int i = 0; i < 7; ++i) quiet(&r, 0, 0.05f);
        for (int i = 0; i < 20; ++i) {
            near(body_position_reference_update(&r, 0.5f, unstable[j][0],
                 unstable[j][1], unstable[j][2], 0, 0.05f), 0);
            assert(r.mode == BODY_REFERENCE_SETTLING);
            near(r.quiet_time_s, 0);
        }
        quiet(&r, 0.5f, 0.05f);
        assert(r.mode == BODY_REFERENCE_SETTLING);
    }

    /* Absolute pitch affects geometry, but reference stability uses trim error. */
    start_settling(&r);
    const float trim = 0.25f;
    float p, v;
    body_position_estimate(0, 0, 0, 0.2f, 0, 0, trim, 0, &p, &v);
    assert(p < -0.02f);
    for (int i = 0; i < 8; ++i) {
        near(body_position_reference_update(&r, p, v, trim - trim, 0, 0, 0.05f), 0);
    }
    assert(r.mode == BODY_REFERENCE_HOLDING);
    near(r.target_position_m, p);
}

static void test_bad_dt(void)
{
    const float bad[] = {0, -0.01f, 0.050001f, 1, NAN, INFINITY, -INFINITY};
    body_position_reference_t r;
    for (unsigned j = 0; j < sizeof bad / sizeof bad[0]; ++j) {
        start_settling(&r);
        for (int i = 0; i < 7; ++i) quiet(&r, 0, 0.05f);
        quiet(&r, 0, bad[j]);
        assert(r.mode == BODY_REFERENCE_SETTLING);
        near(r.quiet_time_s, 0);
        quiet(&r, 0, 0.05f);
        assert(r.mode == BODY_REFERENCE_SETTLING);

        body_position_reference_reset(&r, 0);
        quiet(&r, 0.03f, 0.05f);
        quiet(&r, 0.03f, 0.05f);
        near(quiet(&r, 0.03f, bad[j]), 0.03f);
        near(r.displaced_time_s, 0);
        quiet(&r, 0.03f, 0.05f);
        assert(r.mode == BODY_REFERENCE_HOLDING);
    }
}

int main(void)
{
    test_geometry();
    test_commands_and_latch();
    test_holding_escape();
    test_quiet_and_trim();
    test_bad_dt();
    puts("body position reference: geometry, derivative, compensation, trim, commands,"
         " settling, escape, hysteresis and invalid-dt tests passed");
    return 0;
}
