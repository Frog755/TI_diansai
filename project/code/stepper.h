#ifndef CODE_STEPPER_H_
#define CODE_STEPPER_H_

#include "zf_common_headfile.h"

/* 步进电机硬件资源：方向、脉冲、使能引脚，以及脉冲定时器。 */
#define STEP_DIR    A25
#define STEP_PUL    A28
#define STEP_EN     A29
#define STEP_PIT    PIT_TIM_G12

/* 位置 PD：Kp/Kd 直接作用于图像误差，改动会改变整套平衡响应。 */
#define STEPPER_CTRL_KP          1.8f   //1.5
#define STEPPER_CTRL_KD          0.3f   //0.65
/* 单个高或低电平保持时间（us）；完整步进脉冲周期为该值的两倍。 */
#define STEPPER_CTRL_PULSE_US    450U
/* 图像误差到步进目标的位置方向；反向时仅修改此宏。 */
#define STEPPER_ERROR_DIRECTION  (1)
/* 输入图像误差限幅，单位为视觉误差单位。 */
#define STEPPER_ERROR_MIN         (-180)
#define STEPPER_ERROR_MAX         (180)
/* 小于该误差时视作中心附近，单位为视觉误差单位。 */
#define STEPPER_DEADBAND          (1)

/* 视觉误差滤波与预测：滤波系数越大越灵敏，预测增益为 0 时关闭预测。 */
#define STEPPER_FILTER_ALPHA      (0.55f)
#define STEPPER_PREDICTION_OUTWARD_GAIN  (0.0f)
#define STEPPER_PREDICTION_INWARD_GAIN   (0.0f)
/* 误差变化速度滤波；用于速度反馈和静摩擦判断。 */
#define STEPPER_VELOCITY_FILTER_ALPHA     (0.5f)
#define STEPPER_UPWARD_VELOCITY_FEEDBACK_GAIN   (24.0f)
#define STEPPER_DOWNWARD_VELOCITY_FEEDBACK_GAIN (5.0f)
#define STEPPER_VELOCITY_DEADBAND         (0.75f)
/* 目标切换后的稳定帧数，期间不计算误差速度。 */
#define STEPPER_STARTUP_SETTLE_SAMPLES     (3U)

/* 正负误差输出缩放：用于补偿摆杆两侧机械差异。 */
#define STEPPER_POSITIVE_ERROR_OUTPUT_SCALE (0.85f)
#define STEPPER_NEGATIVE_ERROR_OUTPUT_SCALE (1.20f)
/* 最小驱动：误差足够大但 PD 输出过小时，强制跨越静摩擦。 */
#define STEPPER_MIN_DRIVE_ERROR            (20) //10
#define STEPPER_MIN_DRIVE_POSITION         (36)
/* 平衡控制目标限幅，单位为步数。 */
#define STEPPER_UPWARD_BALANCE_MAX_POSITION   (240)
#define STEPPER_DOWNWARD_BALANCE_MAX_POSITION (300)
/* 大误差边界保护：接近边界且误差速度很小时直接给定边界目标。 */
#define STEPPER_EDGE_ERROR_THRESHOLD       (110)
#define STEPPER_EDGE_STILL_VELOCITY        (1.0f)
#define STEPPER_EDGE_TARGET_POSITION       (400)

/* 静摩擦补偿：稳态仍有误差时逐帧叠加小目标偏置，单位为步数。 */
#define STEPPER_STATIC_ERROR_NUDGE         (2)
#define STEPPER_STATIC_BIAS_MAX            (100)
#define STEPPER_STATIC_NUDGE_VELOCITY      (0.45f)

/* 纵向加速度补偿：按方向 -> 增益 -> 最大偏移的顺序调参。 */
/* 方向只取 1.0f 或 -1.0f；实车加速时摆杆补偿方向相反才修改此值。 */
#define STEPPER_LONGITUDINAL_ACCEL_DIRECTION    (-1.0f)
/* 增益（步/g）；增大后补偿更明显，先确认方向正确再逐步增加。 */
#define STEPPER_LONGITUDINAL_ACCEL_GAIN         (290.0f)//290
/* 单次补偿最大目标偏移（步）；总机械范围仍由下方限位约束。 */
#define STEPPER_LONGITUDINAL_ACCEL_MAX_POSITION (120)
/* 横向加速度补偿：Y 轴右正左负，仅在车辆转弯时参与补偿。 */
/* 右转补偿方向初值；若右转时小球滚动更明显，仅将此值改为 1.0f。 */
#define STEPPER_LATERAL_ACCEL_DIRECTION         (-1.0f)
/* 横向增益（步/g）；先确认方向，再逐步增加以减小进出弯滚动。 */
#define STEPPER_LATERAL_ACCEL_GAIN              (280.0f)//250
/* 横向补偿最大目标偏移（步），避免弯道扰动挤占全部机械行程。 */
#define STEPPER_LATERAL_ACCEL_MAX_POSITION      (150) //100
/* 角速度门限（度/s）：低于起效值视为直线，高于全量值使用完整横向补偿。 */
#define STEPPER_TURN_GYRO_START_DPS             (15.0f)
#define STEPPER_TURN_GYRO_FULL_DPS              (80.0f)
/* 前馈目标每个视觉帧最大变化步数，抑制入弯和出弯时的突跳。 */
#define STEPPER_ACCEL_FEEDFORWARD_STEP_PER_FRAME (18)

/* 总机械行程：以机械中点为 0，任何控制目标都不得越过此范围。 */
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

// 平滑相邻控制周期的脉冲命令
int32 step_get_position(void);
void step_set_position(int32 position);

// 图像误差经 PD 和插补后输出脉冲
void stepper_position_control(void);

// 设置已滤波的 X/Y 加速度（g）与 Z 轴角速度（度/s）；主循环仅在新 IMU 帧到达时调用。
void stepper_set_inertial_feedback(float longitudinal_g, float lateral_g, float gyro_z_dps);

#endif /* CODE_STEPPER_H_ */
