#ifndef TIMER_H_
#define TIMER_H_

#include "zf_common_headfile.h"

// 定时器状态
typedef enum {
    TIMER_IDLE = 0,     // 空闲状态
    TIMER_RUNNING = 1   // 计时中
} TimerState;

// 定时器数据结构
typedef struct {
    uint32 start_tick;      // 开始计时时的tick值
    uint16 elapsed;         // 已用时间（单位：100ms）
    uint16 final_elapsed;   // 停止时锁存的时间
    TimerState state;       // 当前状态
} Timer;

// 外部变量声明
extern Timer timer;

// 函数声明
void lap_timer_init(void);
void lap_timer_start(void);
void lap_timer_stop(void);
void lap_timer_reset(void);
void lap_timer_update(void);
uint16 lap_timer_get_elapsed(void);
uint8 lap_timer_is_running(void);
void lap_timer_show(uint16 x, uint16 y);

#endif
