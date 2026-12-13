#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "body_kinematics.h"

static const float pi = 3.14159265358979323846f;
typedef struct { float m[4][4]; } transform_t;

static transform_t multiply(transform_t a, transform_t b)
{
    transform_t result = {0};
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            for (int k = 0; k < 4; ++k)
                result.m[i][j] += a.m[i][k] * b.m[k][j];
    return result;
}

/* SDF pose convention: translation followed by Rz(yaw) Ry(pitch) Rx(roll). */
static transform_t pose(float x, float y, float z, float roll, float pitch, float yaw)
{
    const float cr = cosf(roll), sr = sinf(roll);
    const float cp = cosf(pitch), sp = sinf(pitch);
    const float cy = cosf(yaw), sy = sinf(yaw);
    const transform_t t = {.m = {
        {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x},
        {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y},
        {-sp, cp * sr, cp * cr, z}, {0, 0, 0, 1},
    }};
    return t;
}

static void near(float actual, float expected, float tolerance)
{
    if (!isfinite(actual) || !isfinite(expected) || fabsf(actual - expected) > tolerance)
        fprintf(stderr, "actual %.9g, expected %.9g, tolerance %.9g\n",
                actual, expected, tolerance);
    assert(isfinite(actual) && isfinite(expected));
    assert(fabsf(actual - expected) <= tolerance);
}

static void test_grid(void)
{
    /* Oracle constants intentionally copied from cyberbot_description/sdf/robot.sdf:
     * joint_{left,right}_{front,rear}, passive_{left,right}_{front,rear},
     * and wheel_{left,right}. Keep literal full RPY poses, not planar substitutes.
     * Child link frames coincide with their joint frames at zero rotation.
     * No production geometry constants or runtime SDF parsing are used here. */
    const transform_t active[2][2] = {
        {pose(-.05f, -.1095f, .108809f, -1.5708f, -.00691612f, 6.2886e-16f),
         pose(.05f, -.1095f, .108809f, 1.5708f, -.00130149f, 3.14159f)},
        {pose(-.05f, .1025f, .108809f, 1.5708f, -.00294486f, -6.82501e-16f),
         pose(.05f, .1025f, .108809f, -1.5708f, .00176296f, 3.14159f)},
    };
    const transform_t passive[2][2] = {
        {pose(-.12f, -2.77556e-17f, -.022f, 3.14159f, 8.83661e-16f, .33985f),
         pose(-.12f, 1.38778e-17f, -.045f, 3.14159f, -1.69482e-32f, 4.33681e-19f)},
        {pose(-.12f, 0, -.045f, -3.14159f, 3.08149e-33f, 0),
         pose(-.12f, -6.93889e-17f, -.022f, -3.14159f, -2.09227e-16f, .334797f)},
    };
    const transform_t wheel[2] = {
        pose(.169804f, .0597219f, .035f, 3.14159f, 3.20598e-16f, .338199f),
        pose(.169924f, .0593792f, .035f, -3.14159f, 6.58137e-16f, .336181f),
    };
    unsigned tested = 0;
    for (int side = 0; side < 2; ++side) {
        for (int i = 0; i <= 16; ++i) {
            for (int j = 0; j <= 16; ++j) {
                const float f = -pi * i / 64.0f, b = -pi * j / 64.0f;
                body_model_joints_t joints;
                body_pose_t legacy;
                assert(body_kinematics_model_joints(f, b, side != 0, &joints));
                assert(body_kinematics_forward(f, b, &legacy));
                near(joints.front_rad, side ? -f - .00294486f : f + .00691612f, 1e-6f);
                near(joints.back_rad, side ? b - .00176296f : -b - .00130149f, 1e-6f);
                const float alpha = legacy.wheel_housing_angle_rad;
                const float beta = atan2f(legacy.height_m + .12f * sinf(b),
                                         -legacy.forward_m + .05f + .12f * cosf(b));
                near(joints.passive_front_rad, side
                     ? pi - alpha - f - atan2f(.0593792f, .169924f)
                     : alpha + f + .33985f - pi, 1e-6f);
                near(joints.passive_back_rad, side ? b + .334797f - beta
                     : beta - b - atan2f(.0597219f, .169804f), 1e-6f);

                const transform_t front = multiply(active[side][0], pose(0, 0, 0, 0, 0, joints.front_rad));
                const transform_t back = multiply(active[side][1], pose(0, 0, 0, 0, 0, joints.back_rad));
                const transform_t fk = multiply(front, passive[side][0]);
                const transform_t bk = multiply(back, passive[side][1]);
                const transform_t fl = multiply(fk, pose(0, 0, 0, 0, 0, joints.passive_front_rad));
                const transform_t bl = multiply(bk, pose(0, 0, 0, 0, 0, joints.passive_back_rad));
                /* One branch is the straight lower link; the other carries the wheel.
                 * Their axial offsets differ, so closure is checked in the XZ plane. */
                const transform_t straight = multiply(side ? bl : fl, pose(.18f, 0, 0, 0, 0, 0));
                const transform_t axle = multiply(side ? fl : bl, wheel[side]);
                near(straight.m[0][3], axle.m[0][3], 1e-5f);
                near(straight.m[2][3], axle.m[2][3], 1e-5f);
                near(axle.m[1][3], side ? .1825f : -.1895f, 1e-5f);

                /* Independent circle intersection from SDF-transformed knees.
                 * Choose the lower assembly, not its reflected upper solution. */
                const float dx = bk.m[0][3] - fk.m[0][3];
                const float dz = bk.m[2][3] - fk.m[2][3];
                const float d = hypotf(dx, dz);
                const float h = sqrtf(.18f * .18f - .25f * d * d);
                const float x = .5f * (fk.m[0][3] + bk.m[0][3]) + h * dz / d;
                const float z = .5f * (fk.m[2][3] + bk.m[2][3]) - h * dx / d;
                near(axle.m[0][3], x, 1e-5f);
                near(axle.m[2][3], z, 1e-5f);
                near(legacy.forward_m, x, 1e-5f);
                near(legacy.height_m, .108809f - z, 1e-5f);
                near(alpha, atan2f(fk.m[2][3] - z, fk.m[0][3] - x), 1e-5f);
                ++tested;
            }
        }
    }
    printf("model joints: %u SDF closure/FK cases passed\n", tested);
}

static void test_invalid(void)
{
    const float invalid[] = {NAN, INFINITY, -INFINITY, .001f, -pi / 4.0f - .001f};
    const body_model_joints_t sentinel = {123.0f, -456.0f, 789.0f, -321.0f};
    for (int side = 0; side < 2; ++side) {
        for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
            for (int argument = 0; argument < 2; ++argument) {
                body_model_joints_t result;
                memcpy(&result, &sentinel, sizeof(result));
                assert(!body_kinematics_model_joints(argument ? -.3f : invalid[i],
                                                    argument ? invalid[i] : -.3f,
                                                    side != 0, &result));
                assert(memcmp(&result, &sentinel, sizeof(result)) == 0);
            }
        }
        assert(!body_kinematics_model_joints(-.3f, -.3f, side != 0, NULL));
    }
}

int main(void)
{
    test_grid();
    test_invalid();
    puts("model kinematics tests passed");
    return 0;
}
