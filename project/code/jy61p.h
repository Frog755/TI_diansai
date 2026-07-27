/*
 * jy61p.h - JY61P IMU I2C 驱动
 *
 * 基于 servo_xiaoche 项目的 UART 版本改写为 I2C 通讯
 */

#ifndef CODE_JY61P_H_
#define CODE_JY61P_H_

#include "zf_common_headfile.h"

/* -------- JY61P I2C 配置 -------- */
#define JY61P_I2C_ADDR      (0x50)              // 7位器件地址
#define JY61P_SCL_PIN       (A24)               // SCL 引脚
#define JY61P_SDA_PIN       (B24)               // SDA 引脚
#define JY61P_I2C_DELAY     (100)               // 软IIC延时(影响速率)
#define JY61P_UPDATE_MS     (10)                // 更新间隔(ms)，防读取过快

/* -------- 寄存器地址 -------- */
#define JY61P_REG_TIME      (0x50)
#define JY61P_REG_ACCEL     (0x51)
#define JY61P_REG_GYRO      (0x52)
#define JY61P_REG_ANGLE     (0x53)
#define JY61P_REG_UNLOCK    (0x69)              // 解锁寄存器
#define JY61P_REG_SAVE      (0x00)              // 保存寄存器

/* -------- 解锁/保存命令 -------- */
#define JY61P_UNLOCK_KEY    (0x88)
#define JY61P_SAVE_KEY      (0x00)

/* -------- 数据结构 -------- */
typedef struct {
    short dat[3];
    short T;
} JY61P_Analysis_Struct;

typedef struct {
    float x;
    float y;
    float z;
} JY61P_Struct;

typedef struct {
    float pitch;
    float roll;
    float yaw;
} JY61P_Angle_Struct;

/* -------- 全局变量 -------- */
extern JY61P_Angle_Struct Angle_data;
extern JY61P_Struct Gyro_data;
extern uint8 jy61p_valid;                          // 1=数据有效 0=读取失败

/* -------- 函数清单 -------- */
void                jy61p_scan          (void);         // I2C总线扫描，调试用
void                jy61p_init          (void);
void                jy61p_update        (void);         // 主循环中调用，从I2C读取最新数据
void                jy61p_reset_yaw     (void);         // 重置yaw零点
JY61P_Struct        JY61P_GetAccelData  (void);
JY61P_Struct        JY61P_GetGyroData   (void);
JY61P_Angle_Struct  JY61P_GetAngleData  (void);

#endif /* CODE_JY61P_H_ */
