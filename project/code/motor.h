#ifndef MOTOR_H_
#define MOTOR_H_


#include "zf_common_headfile.h"


#define PWM_MAX      (6666)

//�н����
#define MOTOR_l_DIR1               (A1)
#define MOTOR_l_DIR2               (A22)
#define MOTOR_l_PWM               (PWM_TIM_A0_CH0_A0)

#define MOTOR_r_DIR1               (A24)
#define MOTOR_r_DIR2               (B13)
#define MOTOR_r_PWM               (PWM_TIM_A0_CH1_B12)



extern float speed;
extern uint8 angle;
extern volatile uint8 run_flag;
extern volatile float ctrl_err;
extern int16 pwm_l, pwm_r;
extern float speed_diff;
extern float left_target_speed;
extern float right_target_speed;
/* 速度斜坡每 5 ms 执行一次，因此步长单位也是每 5 ms。 */
extern float motor_speed_accel_step_5ms;
extern float motor_speed_decel_step_5ms;

void motor_init(void);
void set_motor_pwm(int16 left_pwm , int16 right_pwm );
void control(void);
void motor_start(void);
void motor_request_stop(void);
uint8 motor_is_braking(void);
uint8 motor_stop_completed(void);
uint16 motor_get_brake_lead_ticks(void);


#endif
