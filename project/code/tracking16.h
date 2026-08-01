#ifndef _tracking16_h_
#define _tracking16_h_

#include "zf_common_headfile.h"

#define TRACK_CHANNEL_NUM       (8)

//4-7: 左
//0-3: 中左
//12-15:中右
//8-11:右

// 通道选择引脚 (接 CD74HC4067 的 S0-S3)
//#define TRACK_S0_PIN            (A28)
//#define TRACK_S1_PIN            (A29)
//#define TRACK_S2_PIN            (B25)
//#define TRACK_S3_PIN            (A24)

#define TRACK_S0_PIN            (A16)
#define TRACK_S1_PIN            (A17)
#define TRACK_S2_PIN            (B17)


// ADC 输入引脚 (接 CD74HC4067 的 COM 输出)
#define TRACK_ADC_PIN           (ADC0_CH4_B25)

extern uint16 tracking_value[TRACK_CHANNEL_NUM];
extern float err;
extern float last_err;
extern int8 tracking_ok[8];
extern uint8 TRACK_BLACK_THRESHOLD;

void    tracking16_init     (void);
uint16  tracking_read_once  (uint8 ch);
void    tracking_read_all   (void);
float linear_map(float x, float in_span, float out_span, float base_offset);
void calculate_error();

#endif
