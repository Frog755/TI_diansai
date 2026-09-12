#include "motor.h"
#include "pid.h"
#include "encoder.h"
#include "motion_stop.h"
#include "speed_profile.h"



float speed = 45.0f;  //A->A:45    //A->B:70
float speed_diff=0.0f;
float left_target_speed = 0.0f;
float right_target_speed = 0.0f;
uint8 angle = 0;
volatile uint8 run_flag = 0;
volatile float ctrl_err = 0;
int16 pwm_l = 0, pwm_r = 0;

static volatile float current_base_speed = 0.0f;

#define MOTOR_SPEED_ACCEL_STEP_PER_5MS    (0.05f)
#define MOTOR_SPEED_DECEL_STEP_PER_5MS    (0.15f)
#define MOTOR_BRAKE_MAX_DIFF_RATIO        (0.50f)

float motor_speed_accel_step_5ms = MOTOR_SPEED_ACCEL_STEP_PER_5MS;
float motor_speed_decel_step_5ms = MOTOR_SPEED_DECEL_STEP_PER_5MS;

static MotionStop motor_stop;
static volatile uint8 motor_stop_complete = 0U;
static volatile uint8 motor_stop_request_pending = 0U;


//锟叫斤拷锟斤拷锟?
void motor_init()
{
		motion_stop_init(&motor_stop);
		motor_stop_complete = 0U;
		motor_stop_request_pending = 0U;
	
		gpio_init(MOTOR_l_DIR1, GPO, GPIO_LOW, GPO_PUSH_PULL);     
		gpio_init(MOTOR_l_DIR2, GPO, GPIO_HIGH, GPO_PUSH_PULL); 	
    pwm_init(MOTOR_l_PWM, 10000, 0);                                                	
		
    gpio_init(MOTOR_r_DIR1, GPO, GPIO_LOW, GPO_PUSH_PULL);    
		gpio_init(MOTOR_r_DIR2, GPO, GPIO_HIGH, GPO_PUSH_PULL); 	
    pwm_init(MOTOR_r_PWM, 10000, 0);          

		
}

void motor_start(void)
{
		motion_stop_init(&motor_stop);
		motor_stop_complete = 0U;
		motor_stop_request_pending = 0U;
		current_base_speed = 0.0f;
		PID_reset_runtime(&pid_L);
		PID_reset_runtime(&pid_R);
		PID_reset_runtime(&turn_pid);
}

void motor_request_stop(void)
{
		motor_stop_request_pending = 1U;
		motor_stop_complete = 0U;
}

uint8 motor_is_braking(void)
{
		return motor_stop_request_pending || motion_stop_is_braking(&motor_stop);
}

uint8 motor_stop_completed(void)
{
		return motor_stop_complete;
}

uint16 motor_get_brake_lead_ticks(void)
{
		return motion_stop_estimate_ticks(current_base_speed,
		                                  motor_speed_decel_step_5ms);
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



void control(void)
{
		static uint32 last_encoder_sample_tick = 0U;
		static uint32 last_stop_sample_tick = 0U;
		float target_base_speed;
		float max_brake_speed_diff;

		if (run_flag == 1U)
		{
			if (motor_stop_request_pending)
			{
				motion_stop_request(&motor_stop);
				motor_stop_request_pending = 0U;
			}

			if (motor_stop_complete)
			{
				set_motor_pwm(0, 0);
				return;
			}

			speed_diff = Position_PID(&turn_pid, ctrl_err, (int16)Gyro_data.z);
			target_base_speed = motion_stop_target_speed(&motor_stop, speed);
			current_base_speed = speed_profile_step(current_base_speed,
			                                        target_base_speed,
			                                        motor_speed_accel_step_5ms,
			                                        motor_speed_decel_step_5ms);

			if (motor_is_braking())
			{
				max_brake_speed_diff = current_base_speed * MOTOR_BRAKE_MAX_DIFF_RATIO;
				if (speed_diff > max_brake_speed_diff)
				{
					speed_diff = max_brake_speed_diff;
				}
				else if (speed_diff < -max_brake_speed_diff)
				{
					speed_diff = -max_brake_speed_diff;
				}
			}

			left_target_speed = current_base_speed + speed_diff;
            right_target_speed = current_base_speed - speed_diff;

			/* 编码器速度每 100 ms 更新，不能对同一测量值重复积分。 */
			if (last_encoder_sample_tick != tick_100ms)
			{
				last_encoder_sample_tick = tick_100ms;
				pwm_l = IncrementalPID_L(&pid_L, left_target_speed, speed_l);
				pwm_r = IncrementalPID_R(&pid_R, right_target_speed, speed_r);
			}

			set_motor_pwm(pwm_l, pwm_r);

			/* 静止判断只使用新编码器样本，避免旧速度导致提前停车。 */
			if (last_stop_sample_tick != tick_100ms)
			{
				last_stop_sample_tick = tick_100ms;
				if (motion_stop_update(&motor_stop, current_base_speed, speed_l, speed_r))
				{
					motor_stop_complete = 1U;
					PID_reset_runtime(&pid_L);
					PID_reset_runtime(&pid_R);
					PID_reset_runtime(&turn_pid);
					pwm_l = 0;
					pwm_r = 0;
					set_motor_pwm(0, 0);
				}
			}
		}
		else
		{
			last_encoder_sample_tick = tick_100ms;
			last_stop_sample_tick = tick_100ms;
			motor_stop_complete = 0U;
			motor_stop_request_pending = 0U;
			motion_stop_init(&motor_stop);
			current_base_speed = 0.0f;
			PID_reset_runtime(&pid_L);
			PID_reset_runtime(&pid_R);
			PID_reset_runtime(&turn_pid);
			speed_diff = 0.0f;
			left_target_speed = 0.0f;
			right_target_speed = 0.0f;
			pwm_l = 0;
			pwm_r = 0;
			set_motor_pwm(0, 0);
		}
}



