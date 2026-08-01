#include "motion_stop.h"

int16_t motion_stop_stationary_pulses_per_tick = 30;

static int16_t absolute_int16(int16_t value)
{
    return (value < 0) ? (int16_t)-value : value;
}

void motion_stop_init(MotionStop *stop)
{
    stop->braking = 0U;
    stop->stationary_samples = 0U;
}

void motion_stop_request(MotionStop *stop)
{
    stop->braking = 1U;
    stop->stationary_samples = 0U;
}

uint8_t motion_stop_is_braking(const MotionStop *stop)
{
    return stop->braking;
}

float motion_stop_target_speed(const MotionStop *stop, float normal_target_speed)
{
    return stop->braking ? 0.0f : normal_target_speed;
}

uint8_t motion_stop_update(MotionStop *stop,
                           float base_speed,
                           int16_t left_speed,
                           int16_t right_speed)
{
    if (!stop->braking || base_speed > 0.0f ||
        absolute_int16(left_speed) > motion_stop_stationary_pulses_per_tick ||
        absolute_int16(right_speed) > motion_stop_stationary_pulses_per_tick)
    {
        stop->stationary_samples = 0U;
        return 0U;
    }

    if (stop->stationary_samples < MOTION_STOP_SETTLE_SAMPLES)
    {
        stop->stationary_samples++;
    }

    return stop->stationary_samples >= MOTION_STOP_SETTLE_SAMPLES;
}

uint16_t motion_stop_estimate_ticks(float base_speed, float deceleration_per_tick)
{
    uint16_t deceleration_ticks = 0U;

    if (deceleration_per_tick <= 0.0f)
    {
        return 0U;
    }

    while (base_speed > 0.0f)
    {
        base_speed -= deceleration_per_tick;
        deceleration_ticks++;
    }

    /* During a linear ramp the mean speed is half of the cruise speed. */
    return (deceleration_ticks + 1U) / 2U;
}
