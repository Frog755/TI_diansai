#include "motor.h"
#include "pid.h"
#include "ins.h"

#if (SERVO_MOTOR_FREQ<50 || SERVO_MOTOR_FREQ>300)
    #error "SERVO_MOTOR_FREQ ERROE!"
#endif


float speed = 30.0f;
float speed_diff=0.0f;
float left_target_speed = 0.0f;
float right_target_speed = 0.0f;
uint8 angle = 0;
uint8 run_flag = 0;
float ctrl_err = 0;
int16 pwm_l = 0, pwm_r = 0;


//�н����
void motor_init()
{
		gpio_init(MOTOR_l_DIR1, GPO, GPIO_LOW, GPO_PUSH_PULL);     
		gpio_init(MOTOR_l_DIR2, GPO, GPIO_HIGH, GPO_PUSH_PULL); 	
    pwm_init(MOTOR_l_PWM, 10000, 0);                                                	
		
    gpio_init(MOTOR_r_DIR1, GPO, GPIO_LOW, GPO_PUSH_PULL);    
		gpio_init(MOTOR_r_DIR2, GPO, GPIO_HIGH, GPO_PUSH_PULL); 	
    pwm_init(MOTOR_r_PWM, 10000, 0);          

		
}

void set_motor_pwm(int16 left_pwm, int16 right_pwm)
{
//    if(left_pwm > PWM_MAX)
//    {
//        left_pwm = PWM_MAX;
//    }
//    else if(left_pwm < -PWM_MAX)
//    {
//        left_pwm = -PWM_MAX;
//    }

    if(left_pwm >= 0)
    {
        gpio_set_level(MOTOR_l_DIR1, 0);
				gpio_set_level(MOTOR_l_DIR2, 1);
        pwm_set_duty(MOTOR_l_PWM, left_pwm);
    }
    else
    {
        gpio_set_level(MOTOR_l_DIR1, 1);
				gpio_set_level(MOTOR_l_DIR2, 0);
        pwm_set_duty(MOTOR_l_PWM, -left_pwm);
    }

//    if(right_pwm > PWM_MAX)
//    {
//        right_pwm = PWM_MAX;
//    }
//    else if(right_pwm < -PWM_MAX)
//    {
//        right_pwm = -PWM_MAX;
//    }

    if(right_pwm >= 0)
    {
        gpio_set_level(MOTOR_r_DIR1, 0);
				gpio_set_level(MOTOR_r_DIR2, 1);
        pwm_set_duty(MOTOR_r_PWM, right_pwm);
    }
    else
    {
        gpio_set_level(MOTOR_r_DIR1, 1);
				gpio_set_level(MOTOR_r_DIR2, 0);
        pwm_set_duty(MOTOR_r_PWM, -right_pwm);
    }
}



void control(){
	
		if(run_flag == 1)
		{
	      speed_diff = Position_PID(&turn_pid, ctrl_err, 0);

				
        left_target_speed = speed - speed_diff;
        right_target_speed = speed + speed_diff;
			
			if (ctrl_err <= -5)
			{
				left_target_speed = 15;
				right_target_speed = -10;
			}
			else if (ctrl_err >= 5)
			{
				left_target_speed = -10;
				right_target_speed = 15;
			}
	
	      pwm_l = IncrementalPID_L(&pid_L, left_target_speed, speed_l);
        pwm_r = IncrementalPID_R(&pid_R, right_target_speed, speed_r);
			
			  set_motor_pwm(pwm_l, pwm_r);
	
		}
		else{
			set_motor_pwm(0, 0);
		}
	
}



