#include "longitudinal_accel.h"

static float limit_float(float value, float minimum, float maximum)
{
    if (value > maximum)
    {
        return maximum;
    }
    if (value < minimum)
    {
        return minimum;
    }
    return value;
}

void longitudinal_accel_init(LongitudinalAccel *accel)
{
    accel->bias_g = 0.0f;
    accel->filtered_g = 0.0f;
    accel->calibration_sum_g = 0.0f;
    accel->calibration_count = 0U;
    accel->ready = 0U;
}

void longitudinal_accel_update(LongitudinalAccel *accel, float raw_g)
{
    float compensated_g;

    /* 校准期间只累计静置零偏，禁止输出补偿，避免上电时突动。 */
    if (!accel->ready)
    {
        accel->calibration_sum_g += raw_g;
        accel->calibration_count++;

        if (accel->calibration_count >= LONGITUDINAL_ACCEL_CALIBRATION_SAMPLES)
        {
            accel->bias_g = accel->calibration_sum_g /
                            (float)LONGITUDINAL_ACCEL_CALIBRATION_SAMPLES;
            accel->ready = 1U;
        }
        accel->filtered_g = 0.0f;
        return;
    }

    /* 校准完成后依次执行：去零偏 -> 死区 -> 限幅 -> 一阶低通。 */
    compensated_g = raw_g - accel->bias_g;
    if ((compensated_g > -LONGITUDINAL_ACCEL_DEADBAND_G) &&
        (compensated_g < LONGITUDINAL_ACCEL_DEADBAND_G))
    {
        compensated_g = 0.0f;
    }
    compensated_g = limit_float(compensated_g,
                                 -LONGITUDINAL_ACCEL_MAX_G,
                                  LONGITUDINAL_ACCEL_MAX_G);
    accel->filtered_g += LONGITUDINAL_ACCEL_FILTER_ALPHA *
                         (compensated_g - accel->filtered_g);
}

float longitudinal_accel_get_g(const LongitudinalAccel *accel)
{
    return accel->filtered_g;
}

uint8_t longitudinal_accel_is_ready(const LongitudinalAccel *accel)
{
    return accel->ready;
}

int32_t longitudinal_accel_to_stepper_offset(float accel_g,
                                              float direction,
                                              float gain,
                                              int32_t maximum_offset)
{
    /* gain 的单位为步/g，direction 只允许在实车方向相反时改为 1 或 -1。 */
    float offset = accel_g * direction * gain;

    if (offset > (float)maximum_offset)
    {
        offset = (float)maximum_offset;
    }
    else if (offset < -(float)maximum_offset)
    {
        offset = -(float)maximum_offset;
    }

    return (int32_t)offset;
}
