#include "zf_common_headfile.h"


#define PWM_MAX      (6666)

//�н����
#define MOTOR1_DIR               (B11)
#define MOTOR1_PWM               (PWM_TIM_G8_CH1_A27)

#define MOTOR2_DIR               (B10)
#define MOTOR2_PWM               (PWM_TIM_G8_CH0_A26)

//���
#define SERVO_MOTOR_DUTY(x)         ((float)PWM_DUTY_MAX/(1000.0/(float)SERVO_MOTOR_FREQ)*(0.5+(float)(x)/90.0))

#define SERVO_MOTOR_PWM             (PWM_TIM_A0_CH0_B8)                          // ���������϶����Ӧ����
#define SERVO_MOTOR_FREQ             (50 )                                       // ���������϶��Ƶ��  �����ע�ⷶΧ 50-300

#define SERVO_MOTOR_L_MAX           (75 )                                           // ���������϶�����Χ �Ƕ�
#define SERVO_MOTOR_R_MAX           (105)                                           // ���������϶�����Χ �Ƕ�

#define SERVO_PWM_MID    ((int16)SERVO_MOTOR_DUTY(90))
#define SERVO_PWM_MIN    ((int16)SERVO_MOTOR_DUTY(SERVO_MOTOR_L_MAX))
#define SERVO_PWM_MAX    ((int16)SERVO_MOTOR_DUTY(SERVO_MOTOR_R_MAX))


extern uint16 speed;
extern uint8 angle;
extern uint8 run_flag;
extern float ctrl_err;
extern int16 pwm_l, pwm_r;

void motor_init(void);
void set_motor_pwm(int16 left_pwm , int16 right_pwm );
void servo_init();
void set_servo_pwm(float servo_motor_duty);
void control(void);
void control_replay(void);
