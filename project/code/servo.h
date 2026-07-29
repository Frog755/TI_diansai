#include "zf_common_headfile.h"

#define SERVO_MOTOR_DUTY(x)         ((float)PWM_DUTY_MAX/(1000.0/(float)SERVO_MOTOR_FREQ)*(0.5+(float)(x)/90.0))

#define SERVO_MOTOR_PWM             (PWM_TIM_A0_CH2_B4)                        
#define SERVO_MOTOR_FREQ             (50)                                     //50-300

#define SERVO_MOTOR_L_MAX           (75 )                                          
#define SERVO_MOTOR_R_MAX           (105)                                          

#define SERVO_PWM_MID    ((int16)SERVO_MOTOR_DUTY(90))
#define SERVO_PWM_MIN    ((int16)SERVO_MOTOR_DUTY(SERVO_MOTOR_L_MAX))
#define SERVO_PWM_MAX    ((int16)SERVO_MOTOR_DUTY(SERVO_MOTOR_R_MAX))



void servo_init();
void set_servo_pwm(float servo_motor_duty);


