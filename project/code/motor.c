#include "motor.h"
#include "pid.h"
#include "ins.h"
#include "jy61p.h"

#if (SERVO_MOTOR_FREQ<50 || SERVO_MOTOR_FREQ>300)
    #error "SERVO_MOTOR_FREQ ERROE!"
#endif


uint16 speed = 60;

uint8 angle = 0;
uint8 run_flag = 0;
float ctrl_err = 0;
int16 pwm_l = 0, pwm_r = 0;

//�н����
void motor_init()
{
		gpio_init(MOTOR1_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);                          	// GPIO ��ʼ��Ϊ��� Ĭ�����������
    pwm_init(MOTOR1_PWM, 17000, 0);                                                	// PWM ͨ����ʼ��Ƶ�� 17KHz ռ�ձȳ�ʼΪ 0
		
    gpio_init(MOTOR2_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);                          	// GPIO ��ʼ��Ϊ��� Ĭ�����������
    pwm_init(MOTOR2_PWM, 17000, 0);                                                	// PWM ͨ����ʼ��Ƶ�� 17KHz ռ�ձȳ�ʼΪ 0
}

void set_motor_pwm(int16 left_pwm, int16 right_pwm)
{
    if(left_pwm > PWM_MAX)
    {
        left_pwm = PWM_MAX;
    }
    else if(left_pwm < -PWM_MAX)
    {
        left_pwm = -PWM_MAX;
    }

    if(left_pwm >= 0)
    {
        gpio_set_level(MOTOR1_DIR, 1);
        pwm_set_duty(MOTOR1_PWM, left_pwm);
    }
    else
    {
        gpio_set_level(MOTOR1_DIR, 0);
        pwm_set_duty(MOTOR1_PWM, -left_pwm);
    }

    if(right_pwm > PWM_MAX)
    {
        right_pwm = PWM_MAX;
    }
    else if(right_pwm < -PWM_MAX)
    {
        right_pwm = -PWM_MAX;
    }

    if(right_pwm >= 0)
    {
        gpio_set_level(MOTOR2_DIR, 1);
        pwm_set_duty(MOTOR2_PWM, right_pwm);
    }
    else
    {
        gpio_set_level(MOTOR2_DIR, 0);
        pwm_set_duty(MOTOR2_PWM, -right_pwm);
    }
}

//���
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


void control(void)
{
	int8 left_target = speed;
	int8 right_target = speed;

	if(run_flag == 1)
		{
			// 转向环：光电管误差做P，陀螺仪做D
			float pid_out = Position_PID(&turn_pid, (int16)ctrl_err, (int16)Gyro_data.z);
			// pid_out 限幅到 ±15（角度偏移范围）
			if (pid_out > 15) pid_out = 15;
			if (pid_out < -15) pid_out = -15;
			angle = (uint8)(90 + (int)pid_out);
			set_servo_pwm(angle);

			if(ctrl_err == -8)
			{
				left_target = 100;
				right_target = 0;
			}
			else if(ctrl_err == 8)
			{
				left_target = 0;
				right_target =100;
			}
			else
			{
				left_target = 50;
				right_target = 50;
			}

			pwm_l = IncrementalPID_L(&pid_L, left_target, encoder_l);
			pwm_r = IncrementalPID_R(&pid_R, right_target, encoder_r);
			set_motor_pwm(pwm_l, pwm_r);
		}
		else
		{
			set_motor_pwm(0, 0);
		}
}

// 回放模式：航向角跟踪控制
// turn_pid.Kp  控制响应强度
// turn_pid.Kd  利用陀螺仪抑制超调
void control_replay(void)
{
    if (!ins.replay_mode) {
        set_motor_pwm(0, 0);
        return;
    }

    float error = ins.target_yaw - Angle_data.yaw;

    // 角度误差归一化到 -180~180
    if (error > 180.0f)  error -= 360.0f;
    if (error < -180.0f) error += 360.0f;

    float pid_out = Position_PID(&yaw_pid, (int16)error, (int16)Gyro_data.z);

    // pid_out 限幅到 ±15（角度偏移范围）
    if (pid_out > 15) pid_out = 15;
    if (pid_out < -15) pid_out = -15;
    angle = (uint8)(90 + (int)pid_out);
    set_servo_pwm(angle);

    // 电机恒速直行
    pwm_l = IncrementalPID_L(&pid_L, speed, encoder_l);
    pwm_r = IncrementalPID_R(&pid_R, speed, encoder_r);
    set_motor_pwm(pwm_l, pwm_r);
}
