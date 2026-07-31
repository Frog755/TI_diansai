#ifndef SPEED_PROFILE_H_
#define SPEED_PROFILE_H_

float speed_profile_step(float current_speed,
                         float target_speed,
                         float acceleration_step,
                         float deceleration_step);

#endif /* SPEED_PROFILE_H_ */
