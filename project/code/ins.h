#ifndef __INS_H_
#define __INS_H_

#include "zf_common_headfile.h"

#define INS_POINT_MAX   1000

typedef struct {
    float yaw_buf[INS_POINT_MAX];  // yaw 角记录缓冲区
    int   point_cnt;                // 已记录点数
    int   record_mode;              // 1=正在记录
    int   replay_mode;              // 1=正在回放
    int   record_stop;              // 1=停止记录
    int16 record_encoder;           // 记录用编码器累计
    int16 replay_encoder;           // 回放用编码器累计
    int   replay_index;             // 当前回放索引
    float target_yaw;               // 回放输出的目标 yaw
} INS_TypeDef;

extern INS_TypeDef ins;

void ins_init(void);
void ins_track(void);
void ins_reset_yaw(void);

#endif
