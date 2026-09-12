#ifndef _encoder_h_
#define _encoder_h_

#include "zf_common_headfile.h"
#include "zf_driver_encoder.h"


#define KEY1                    (A26)                                          // 脉冲1
#define KEY2                    (B27)                                          // 方向脚1
#define KEY3                    (B10)                                           // 脉冲2
#define KEY4                    (B11)                                           // 方向脚2

#define KEY_EXTI               (GPIOB_INT_IRQn)                     		   // 对应外部中断的中断编号 


extern volatile int16 encoder_r , encoder_l;

extern volatile int16 speed_r, speed_l;

extern volatile uint32 tick_100ms;

extern volatile uint32 encoder_odometer;



void key1_exti_handler (uint32 state, void *ptr);
void key3_exti_handler (uint32 state, void *ptr);
void pit_time (uint32 state, void *ptr);

void encoder_init(void);
void encoder_reset_odometer(void);
#endif
