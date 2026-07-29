#include "servo.h"
#include "jy61p.h"


int8 target_angle = 0;
int16  servo_pwm = 0;

void servo_init()
{
	pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, 0);
}


void set_servo_pwm(float servo_motor_duty)
{
	if(servo_motor_duty <= SERVO_MOTOR_L_MAX)
		servo_motor_duty = SERVO_MOTOR_L_MAX;
	if(servo_motor_duty >= SERVO_MOTOR_R_MAX)
		servo_motor_duty = SERVO_MOTOR_R_MAX;
	
	pwm_set_duty(SERVO_MOTOR_PWM, (uint32)SERVO_MOTOR_DUTY(servo_motor_duty));
}

void servo_proc()
{
	servo_pwm = Position_PID(&angle_pid , Angle_data.pitch , 80);
}

