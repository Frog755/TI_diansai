#include "longitudinal_accel.h"

#include <stdio.h>

static int almost_equal(float actual, float expected, float tolerance)
{
    float difference = actual - expected;
    if (difference < 0.0f)
    {
        difference = -difference;
    }
    return difference <= tolerance;
}

static int test_calibration_removes_stationary_bias(void)
{
    LongitudinalAccel accel;
    uint16_t sample;

    longitudinal_accel_init(&accel);
    longitudinal_accel_update(&accel, 0.20f);
    if (longitudinal_accel_is_ready(&accel) ||
        !almost_equal(longitudinal_accel_get_g(&accel), 0.0f, 0.0001f))
    {
        return 1;
    }

    longitudinal_accel_init(&accel);
    for (sample = 0U; sample < LONGITUDINAL_ACCEL_CALIBRATION_SAMPLES; sample++)
    {
        longitudinal_accel_update(&accel, 0.08f);
    }

    if (!longitudinal_accel_is_ready(&accel))
    {
        return 1;
    }
    if (!almost_equal(longitudinal_accel_get_g(&accel), 0.0f, 0.0001f))
    {
        return 1;
    }

    longitudinal_accel_update(&accel, 0.08f);
    if (!almost_equal(longitudinal_accel_get_g(&accel), 0.0f, 0.0001f))
    {
        return 1;
    }

    longitudinal_accel_update(&accel, 0.18f);
    return almost_equal(longitudinal_accel_get_g(&accel), 0.025f, 0.0001f) ? 0 : 1;
}

static int test_limits_large_acceleration_before_feedforward(void)
{
    LongitudinalAccel accel;
    uint16_t sample;

    longitudinal_accel_init(&accel);
    for (sample = 0U; sample < LONGITUDINAL_ACCEL_CALIBRATION_SAMPLES; sample++)
    {
        longitudinal_accel_update(&accel, 0.0f);
    }

    longitudinal_accel_update(&accel, 2.0f);
    return almost_equal(longitudinal_accel_get_g(&accel),
                        LONGITUDINAL_ACCEL_MAX_G * LONGITUDINAL_ACCEL_FILTER_ALPHA,
                        0.0001f) ? 0 : 1;
}

static int test_converts_acceleration_with_stepper_tuning_contract(void)
{
    /* Default tuning: -1 direction, 240 steps/g, and +/-120 steps limit. */
    if (longitudinal_accel_to_stepper_offset(0.25f, -1.0f, 240.0f, 120) != -60)
    {
        return 1;
    }
    if (longitudinal_accel_to_stepper_offset(-0.25f, -1.0f, 240.0f, 120) != 60)
    {
        return 1;
    }
    return longitudinal_accel_to_stepper_offset(1.00f, -1.0f, 240.0f, 120) == -120 ? 0 : 1;
}

int main(void)
{
    if (test_calibration_removes_stationary_bias())
    {
        fprintf(stderr, "test_calibration_removes_stationary_bias failed\n");
        return 1;
    }
    if (test_limits_large_acceleration_before_feedforward())
    {
        fprintf(stderr, "test_limits_large_acceleration_before_feedforward failed\n");
        return 1;
    }
    if (test_converts_acceleration_with_stepper_tuning_contract())
    {
        fprintf(stderr, "stepper tuning conversion test failed\n");
        return 1;
    }

    puts("longitudinal acceleration tests passed");
    return 0;
}
