#ifndef LONGITUDINAL_ACCEL_H_
#define LONGITUDINAL_ACCEL_H_

#include <stdint.h>

#define LONGITUDINAL_ACCEL_CALIBRATION_SAMPLES  (50U)
#define LONGITUDINAL_ACCEL_FILTER_ALPHA         (0.25f)
#define LONGITUDINAL_ACCEL_DEADBAND_G           (0.015f)
#define LONGITUDINAL_ACCEL_MAX_G                (0.35f)

typedef struct
{
    float bias_g;
    float filtered_g;
    float calibration_sum_g;
    uint16_t calibration_count;
    uint8_t ready;
} LongitudinalAccel;

void longitudinal_accel_init(LongitudinalAccel *accel);
void longitudinal_accel_update(LongitudinalAccel *accel, float raw_g);
float longitudinal_accel_get_g(const LongitudinalAccel *accel);
uint8_t longitudinal_accel_is_ready(const LongitudinalAccel *accel);
int32_t longitudinal_accel_to_stepper_offset(float accel_g,
                                              float direction,
                                              float gain,
                                              int32_t maximum_offset);

#endif /* LONGITUDINAL_ACCEL_H_ */
