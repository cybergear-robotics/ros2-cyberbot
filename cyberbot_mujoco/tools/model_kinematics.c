/* Build with body_kinematics.c and its include directory, linking libm.
 * No ROS or firmware dependencies. stdout is one JSON joint-name -> radians map.
 * Optional FRONT BACK arguments are logical radians (both sides); no arguments
 * selects the shared safe neutral. --offset-m uses the balance linkage targets
 * at neutral height. This executable does not access hardware. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "body_kinematics.h"

int main(int argc, char **argv)
{
    float front, back;
    if (argc == 1) {
        if (!body_kinematics_get_safe_neutral_angles(&front, &back)) return 1;
    } else if (argc == 3 && strcmp(argv[1], "--offset-m") == 0) {
        char *end;
        float offset = strtof(argv[2], &end);
        body_pose_t left, right;
        if (!*argv[2] || *end || !isfinite(offset)) return 2;
        if (!body_kinematics_balance_targets(offset, 0.0f, &left, &right)
            || !body_kinematics_inverse(&left, &front, &back)) return 1;
    } else if (argc == 3) {
        char *end_front, *end_back;
        front = strtof(argv[1], &end_front);
        back = strtof(argv[2], &end_back);
        if (!*argv[1] || !*argv[2] || *end_front || *end_back
            || !isfinite(front) || !isfinite(back)) return 2;
    } else {
        fprintf(stderr, "usage: %s [FRONT_LOGICAL_RAD BACK_LOGICAL_RAD | --offset-m OFFSET]\n", argv[0]);
        return 2;
    }
    body_model_joints_t left, right;
    if (!body_kinematics_model_joints(front, back, false, &left)
        || !body_kinematics_model_joints(front, back, true, &right)) return 1;
    printf("{\"joint_left_front\":%.9g,\"joint_left_rear\":%.9g,"
           "\"passive_left_front\":%.9g,\"passive_left_rear\":%.9g,"
           "\"joint_right_front\":%.9g,\"joint_right_rear\":%.9g,"
           "\"passive_right_front\":%.9g,\"passive_right_rear\":%.9g,"
           "\"wheel_left\":0,\"wheel_right\":0}\n",
           left.front_rad, left.back_rad, left.passive_front_rad, left.passive_back_rad,
           right.front_rad, right.back_rad, right.passive_front_rad, right.passive_back_rad);
    return 0;
}
