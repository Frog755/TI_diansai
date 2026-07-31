#include "speed_profile.h"

#include <stdio.h>

static int almost_equal(float actual, float expected)
{
    float difference = actual - expected;
    if (difference < 0.0f)
    {
        difference = -difference;
    }
    return difference < 0.0001f;
}

int main(void)
{
    if (!almost_equal(speed_profile_step(0.0f, 10.0f, 2.0f, 3.0f), 2.0f))
    {
        fprintf(stderr, "acceleration step failed\n");
        return 1;
    }
    if (!almost_equal(speed_profile_step(9.0f, 10.0f, 2.0f, 3.0f), 10.0f))
    {
        fprintf(stderr, "acceleration target clamp failed\n");
        return 1;
    }
    if (!almost_equal(speed_profile_step(10.0f, 0.0f, 2.0f, 3.0f), 7.0f))
    {
        fprintf(stderr, "deceleration step failed\n");
        return 1;
    }
    if (!almost_equal(speed_profile_step(2.0f, 0.0f, 2.0f, 3.0f), 0.0f))
    {
        fprintf(stderr, "deceleration target clamp failed\n");
        return 1;
    }

    puts("speed profile tests passed");
    return 0;
}
