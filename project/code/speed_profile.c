#include "speed_profile.h"

float speed_profile_step(float current_speed,
                         float target_speed,
                         float acceleration_step,
                         float deceleration_step)
{
    if (current_speed < target_speed)
    {
        current_speed += acceleration_step;
        if (current_speed > target_speed)
        {
            current_speed = target_speed;
        }
    }
    else if (current_speed > target_speed)
    {
        current_speed -= deceleration_step;
        if (current_speed < target_speed)
        {
            current_speed = target_speed;
        }
    }

    return current_speed;
}
