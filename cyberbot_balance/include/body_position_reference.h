#ifndef BODY_POSITION_REFERENCE_H
#define BODY_POSITION_REFERENCE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Attachment height relative to the SDF body origin, not the center of mass. */
#define BODY_BASE_ATTACHMENT_HEIGHT_M 0.108809f

typedef enum body_reference_mode_t {
    BODY_REFERENCE_HOLDING = 0,
    BODY_REFERENCE_DRIVING = 1,
    BODY_REFERENCE_SETTLING = 2
} body_reference_mode_t;

typedef struct {
    body_reference_mode_t mode;
    float target_position_m;
    float quiet_time_s;
    float displaced_time_s;
} body_position_reference_t;

void body_position_reference_reset(body_position_reference_t *reference, float position_m);

/* Caller applies the command deadband (0.01 m/s) and validates sensor inputs.
 * Pitch error is relative to trim. Returns position - target only in HOLDING.
 * Thresholds are preliminary and have not been calibrated on hardware. */
float body_position_reference_update(body_position_reference_t *reference,
                                    float position_m, float velocity_mps,
                                    float pitch_error_rad, float pitch_rate_rad_s,
                                    float command_velocity_mps, float dt_s);

/* Exact sagittal-plane projection; no roll. Wheel and body coordinates are
 * physical forward (model -X). The SDF axle relative to the body origin is
 * (mean_offset_m, 0, BODY_BASE_ATTACHMENT_HEIGHT_M - mean_height_m).
 * RotY(pitch) gives axle model X, so body position = wheel position + axle X. */
void body_position_estimate(float wheel_position_m, float wheel_velocity_mps,
                            float mean_offset_m, float mean_height_m,
                            float offset_rate_mps, float height_rate_mps,
                            float pitch_rad, float pitch_rate_rad_s,
                            float *position_m, float *velocity_mps);

#ifdef __cplusplus
}
#endif
#endif
