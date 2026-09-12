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

uint16_t motion_stop_estimate_ticks(float base_speed, float deceleration_per_5ms)
{
    uint32_t deceleration_ticks_5ms;
    uint32_t half_ramp_ticks_5ms;
    uint32_t lead_ticks_100ms;

    if ((base_speed <= 0.0f) || (deceleration_per_5ms <= 0.0f))
    {
        return 0U;
    }

    deceleration_ticks_5ms = (uint32_t)(base_speed / deceleration_per_5ms);
    if ((float)deceleration_ticks_5ms * deceleration_per_5ms < base_speed)
    {
        deceleration_ticks_5ms++;
    }

    /* 线性减速阶段平均速度约为巡航速度的一半。 */
    half_ramp_ticks_5ms = (deceleration_ticks_5ms + 1U) / 2U;
    lead_ticks_100ms = (half_ramp_ticks_5ms + 19U) / 20U;

    return (lead_ticks_100ms > 0xFFFFU) ?
           0xFFFFU : (uint16_t)lead_ticks_100ms;
}
