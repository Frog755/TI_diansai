/*
 * jy.h
 *
 *  Created on: 2024年7月29日
 *      Author: lihon
 */

#ifndef CODE_JY_H_
#define CODE_JY_H_

#include "zf_common_headfile.h"

typedef enum {
    JY61P_FRAME_HEAD         = 0x55,    /* 串口数据包帧头 */
    JY61P_TIME_DATA_TYPE     = 0x50,    /* 时间 数据输出 */
    JY61P_ACCEL_DATA_TYPE    = 0x51,    /* 加速度 数据输出 */
    JY61P_GYRO_DATA_TYPE     = 0x52,    /* 角速度 数据输出 */
    JY61P_ANGLE_DATA_TYPE    = 0x53,    /* 角度 数据输出 */
    JY61P_PORT_STA_DATA_TYPE = 0x55,    /* 端口状态 数据输出 */
    JY61P_PH_DATA_TYPE       = 0x56,    /* 气压、高度 数据输出 */
    JY61P_LONLAT_DATA_TYPE   = 0x57,    /* 经纬度 数据输出 */
    JY61P_GPSV_DATA_TYPE     = 0x58,    /* 地速 数据输出 */
    JY61P_Q0_4_DATA_TYPE     = 0x59,    /* 四元数 数据输出 */
    JY61P_SNOP_DATA_TYPE     = 0x5A,    /* 卫星定位精度 数据输出 */
} JY61P_DATA_TYPE;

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

}JY61P_Angle_Struct;

extern JY61P_Angle_Struct Angle_data;
extern JY61P_Struct Gyro_data;
extern JY61P_Struct Acc_data;
extern volatile uint16 accel_data_sequence;
/* ------------------------- 函数清单 --------------------------- */
void                JY61P_AnalysisData      (unsigned char ucData);
void jy61p_init();
JY61P_Struct        JY61P_GetAccelData      (void);
uint8               JY61P_GetNewAccelX      (uint16 *last_sequence, float *accel_x);
JY61P_Struct        JY61P_GetGyroData       (void);
JY61P_Angle_Struct  JY61P_GetAngleData      (void);

void uart_rx_interrupt_handler (uint32 state, void *ptr);

extern uint8 r_data;
                                               

#endif /* CODE_JY_H_ */
