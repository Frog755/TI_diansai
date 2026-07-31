#ifndef LONGITUDINAL_ACCEL_H_
#define LONGITUDINAL_ACCEL_H_

#include <stdint.h>

/* 上电静置校准帧数：车辆必须静止，采样均值作为 IMU 零偏。 */
#define LONGITUDINAL_ACCEL_CALIBRATION_SAMPLES  (50U)
/* 一阶低通系数：越大响应越快，越小越平稳，取值范围 0.0~1.0。 */
#define LONGITUDINAL_ACCEL_FILTER_ALPHA         (0.25f)
/* 死区（g）：低于此值的微小振动不参与步进补偿。 */
#define LONGITUDINAL_ACCEL_DEADBAND_G           (0.015f)
/* 算法输入限幅（g）：先限制异常冲击，再进入低通滤波。 */
#define LONGITUDINAL_ACCEL_MAX_G                (0.35f)

typedef struct
{
    /* 以下状态由主循环在每个新 JY61P 加速度帧中更新。 */
    float bias_g;
    float filtered_g;
    float calibration_sum_g;
    uint16_t calibration_count;
    uint8_t ready;
} LongitudinalAccel;

/* 初始化滤波器；初始化后需完成校准帧数，输出才会生效。 */
void longitudinal_accel_init(LongitudinalAccel *accel);
/* 输入原始纵向加速度（g），完成零偏校准、死区、限幅和低通滤波。 */
void longitudinal_accel_update(LongitudinalAccel *accel, float raw_g);
/* 取得当前滤波后的纵向加速度（g），校准未完成时恒为 0。 */
float longitudinal_accel_get_g(const LongitudinalAccel *accel);
/* 返回 1 表示已完成静置零偏校准。 */
uint8_t longitudinal_accel_is_ready(const LongitudinalAccel *accel);
/* 将加速度换算为步进目标偏移；direction、gain 和 maximum_offset 由 stepper.h 配置。 */
int32_t longitudinal_accel_to_stepper_offset(float accel_g,
                                              float direction,
                                              float gain,
                                              int32_t maximum_offset);

#endif /* LONGITUDINAL_ACCEL_H_ */
