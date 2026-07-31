#ifndef CODE_STEPPER_H_
#define CODE_STEPPER_H_

#include "zf_common_headfile.h"

#define STEP_DIR    A25
#define STEP_PUL    A28
#define STEP_EN     A29
#define STEP_PIT    PIT_TIM_G12

#define STEPPER_CTRL_KP          1.5f
#define STEPPER_CTRL_KD          0.65f  //0.65
// 图像控制周期约 30 ms；STEP 完整脉冲频率设为 200 Hz。
// 高、低电平各 2500 us，完整脉冲周期为 5 ms。
#define STEPPER_CTRL_PULSE_US    750U
#define STEPPER_ERROR_DIRECTION  (1)
#define STEPPER_ERROR_MIN         (-180)
#define STEPPER_ERROR_MAX         (180)
#define STEPPER_DEADBAND          (1)
#define STEPPER_FILTER_ALPHA      (0.55f)
#define STEPPER_PREDICTION_OUTWARD_GAIN  (0.0f)
#define STEPPER_PREDICTION_INWARD_GAIN   (0.0f)
#define STEPPER_VELOCITY_FILTER_ALPHA     (0.5f)
#define STEPPER_UPWARD_VELOCITY_FEEDBACK_GAIN   (24.0f)
#define STEPPER_DOWNWARD_VELOCITY_FEEDBACK_GAIN (9.0f)
#define STEPPER_VELOCITY_DEADBAND         (0.75f)
#define STEPPER_STARTUP_SETTLE_SAMPLES     (3U)
#define STEPPER_POSITIVE_ERROR_OUTPUT_SCALE (0.85f)
#define STEPPER_NEGATIVE_ERROR_OUTPUT_SCALE (1.20f)
#define STEPPER_MIN_DRIVE_ERROR            (10)
#define STEPPER_MIN_DRIVE_POSITION         (36)
#define STEPPER_UPWARD_BALANCE_MAX_POSITION   (240)
#define STEPPER_DOWNWARD_BALANCE_MAX_POSITION (300)
#define STEPPER_EDGE_ERROR_THRESHOLD       (110)
#define STEPPER_EDGE_STILL_VELOCITY        (1.0f)
#define STEPPER_EDGE_TARGET_POSITION       (400)

#define STEPPER_STATIC_ERROR_NUDGE         (2)
#define STEPPER_STATIC_BIAS_MAX            (100)
#define STEPPER_STATIC_NUDGE_VELOCITY      (0.45f)

#define STEPPER_LONGITUDINAL_ACCEL_SIGN          (-1.0f)
#define STEPPER_LONGITUDINAL_ACCEL_FEEDFORWARD   (180.0f)
#define STEPPER_LONGITUDINAL_ACCEL_MAX_POSITION  (90)

// 以机械中点为 0，限制电机总活动范围
#define STEPPER_MIN_POSITION     (-380)
#define STEPPER_MAX_POSITION     (450)

typedef enum
{
    STEP_FORWARD = 0,
    STEP_BACKWARD
} STEP_DIR_E;

void step_init(void);
void step_enable(void);
void step_disable(void);
void step_set_dir(STEP_DIR_E dir);

// 发送指定步数，us 为高、低电平各自的保持时间
void step_move(int32 pulse, uint16 us);

// 停止输出脉冲
void step_stop(void);
uint8 step_is_running(void);
void stepper_set_longitudinal_accel(float accel_g);

// 平滑相邻控制周期的脉冲命令
int32 step_get_position(void);
void step_set_position(int32 position);

// 图像误差经 PD 和插补后输出脉冲
void stepper_position_control(void);

#endif /* CODE_STEPPER_H_ */
