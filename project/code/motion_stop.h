#ifndef MOTION_STOP_H_
#define MOTION_STOP_H_

#include <stdint.h>

#define MOTION_STOP_SETTLE_SAMPLES  (1U)
#define MOTION_STOP_STATIONARY_PULSES_PER_TICK  (30)     //Õý³£ÂýËÙ8

typedef struct
{
    uint8_t braking;
    uint8_t stationary_samples;
} MotionStop;

void motion_stop_init(MotionStop *stop);
void motion_stop_request(MotionStop *stop);
uint8_t motion_stop_is_braking(const MotionStop *stop);
float motion_stop_target_speed(const MotionStop *stop, float normal_target_speed);
uint8_t motion_stop_update(MotionStop *stop,
                           float base_speed,
                           int16_t left_speed,
                           int16_t right_speed);
uint16_t motion_stop_estimate_ticks(float base_speed, float deceleration_per_tick);

#endif /* MOTION_STOP_H_ */
