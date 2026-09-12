#include "motion_stop.h"

#include <stdio.h>

extern int16_t motion_stop_stationary_pulses_per_tick;

static int test_braking_completes_at_stationary_speed_threshold(void)
{
    MotionStop stop;

    motion_stop_init(&stop);
    motion_stop_request(&stop);

    if (!motion_stop_is_braking(&stop))
    {
        return 1;
    }
    if (motion_stop_target_speed(&stop, 45.0f) != 0.0f)
    {
        return 1;
    }
    if (motion_stop_update(&stop, 2.0f, 1, 1))
    {
        return 1;
    }
    if (motion_stop_update(&stop, 0.0f, 31, -31))
    {
        return 1;
    }
    return motion_stop_update(&stop, 0.0f, 30, -30) ? 0 : 1;
}

static int test_stationary_threshold_is_adjustable(void)
{
    MotionStop stop;

    motion_stop_stationary_pulses_per_tick = 8;
    motion_stop_init(&stop);
    motion_stop_request(&stop);
    if (motion_stop_update(&stop, 0.0f, 9, -9))
    {
        return 1;
    }
    if (!motion_stop_update(&stop, 0.0f, 8, -8))
    {
        return 1;
    }

    motion_stop_stationary_pulses_per_tick = 30;
    return 0;
}

static int test_brake_lead_matches_discrete_deceleration_distance(void)
{
    return motion_stop_estimate_ticks(45.0f, 0.15f) == 8U ? 0 : 1;
}

int main(void)
{
    if (test_braking_completes_at_stationary_speed_threshold())
    {
        fprintf(stderr, "braking state test failed\n");
        return 1;
    }
    if (test_brake_lead_matches_discrete_deceleration_distance())
    {
        fprintf(stderr, "brake duration test failed\n");
        return 1;
    }
    if (test_stationary_threshold_is_adjustable())
    {
        fprintf(stderr, "adjustable stationary threshold test failed\n");
        return 1;
    }

    puts("motion stop tests passed");
    return 0;
}
