#include "body_position_reference.h"

#include <math.h>

void body_position_reference_reset(body_position_reference_t *reference, float position_m)
{
    reference->mode = BODY_REFERENCE_HOLDING;
    reference->target_position_m = position_m;
    reference->quiet_time_s = 0.0f;
    reference->displaced_time_s = 0.0f;
}

float body_position_reference_update(body_position_reference_t *reference,
                                    float position_m, float velocity_mps,
                                    float pitch_error_rad, float pitch_rate_rad_s,
                                    float command_velocity_mps, float dt_s)
{
    const int valid_dt = isfinite(dt_s) && dt_s > 0.0f && dt_s <= 0.05f;
    if (!valid_dt) {
        reference->quiet_time_s = 0.0f;
        reference->displaced_time_s = 0.0f;
    }

    if (command_velocity_mps != 0.0f) {
        reference->mode = BODY_REFERENCE_DRIVING;
        reference->target_position_m = position_m;
        reference->quiet_time_s = 0.0f;
        reference->displaced_time_s = 0.0f;
        return 0.0f;
    }

    if (reference->mode == BODY_REFERENCE_DRIVING) {
        reference->mode = BODY_REFERENCE_SETTLING;
        reference->quiet_time_s = 0.0f;
        reference->displaced_time_s = 0.0f;
        return 0.0f;
    }

    if (reference->mode == BODY_REFERENCE_HOLDING) {
        const float error = position_m - reference->target_position_m;
        const float displacement = fabsf(error);
        if (displacement < 0.02f) {
            reference->displaced_time_s = 0.0f;
        } else if (displacement >= 0.03f && valid_dt) {
            reference->displaced_time_s += dt_s;
        }

        if (displacement >= 0.08f || reference->displaced_time_s >= 0.15f ||
            fabsf(pitch_error_rad) >= 0.20f) {
            reference->mode = BODY_REFERENCE_SETTLING;
            reference->quiet_time_s = 0.0f;
            reference->displaced_time_s = 0.0f;
            return 0.0f;
        }
        return error;
    }

    if (fabsf(velocity_mps) < 0.02f && fabsf(pitch_error_rad) < 0.06f &&
        fabsf(pitch_rate_rad_s) < 0.12f) {
        if (valid_dt) {
            reference->quiet_time_s += dt_s;
        }
    } else {
        reference->quiet_time_s = 0.0f;
    }
    if (reference->quiet_time_s >= 0.4f) {
        body_position_reference_reset(reference, position_m);
    }
    return 0.0f;
}

void body_position_estimate(float wheel_position_m, float wheel_velocity_mps,
                            float mean_offset_m, float mean_height_m,
                            float offset_rate_mps, float height_rate_mps,
                            float pitch_rad, float pitch_rate_rad_s,
                            float *position_m, float *velocity_mps)
{
    const float cosine = cosf(pitch_rad);
    const float sine = sinf(pitch_rad);
    const float height = mean_height_m - BODY_BASE_ATTACHMENT_HEIGHT_M;
    *position_m = wheel_position_m + mean_offset_m * cosine - height * sine;
    *velocity_mps = wheel_velocity_mps + offset_rate_mps * cosine - height_rate_mps * sine
        - (mean_offset_m * sine + height * cosine) * pitch_rate_rad_s;
}
