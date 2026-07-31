//#include "servo.h"
//#include "jy61p.h"


//int8 target_angle = 0;
//int16  servo_pwm = 0;
//int16 out_pwm = 0;

//void servo_init()
//{
//	pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, 0);
//}


//void set_servo_pwm(float servo_motor_duty)
//{
//	if(servo_motor_duty <= SERVO_MOTOR_L_MAX)
//		servo_motor_duty = SERVO_MOTOR_L_MAX;
//	if(servo_motor_duty >= SERVO_MOTOR_R_MAX)
//		servo_motor_duty = SERVO_MOTOR_R_MAX;
//	
//	pwm_set_duty(SERVO_MOTOR_PWM, (uint32)SERVO_MOTOR_DUTY(servo_motor_duty));
//}

////void servo_proc()
////{
////	float servo_offset = angle_PID(&angle_pid, Angle_data.pitch, SERVO_MOTOR_CENTER);

////	if (servo_offset > SERVO_MOTOR_CONTROL_LIMIT)
////	{
////		servo_offset = SERVO_MOTOR_CONTROL_LIMIT;
////	}
////	else if (servo_offset < -SERVO_MOTOR_CONTROL_LIMIT)
////	{
////		servo_offset = -SERVO_MOTOR_CONTROL_LIMIT;
////	}

////	servo_pwm = (int16)servo_offset;
////	out_pwm = (int16)(SERVO_MOTOR_CENTER - servo_offset);
////	set_servo_pwm(out_pwm);
////}

