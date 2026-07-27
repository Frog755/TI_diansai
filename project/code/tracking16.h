#ifndef _tracking16_h_
#define _tracking16_h_

#include "zf_common_headfile.h"

#define TRACK_CHANNEL_NUM       (16)

//4-7: 左
//0-3: 中左
//12-15:中右
//8-11:右

// 通道选择引脚 (接 CD74HC4067 的 S0-S3)
//#define TRACK_S0_PIN            (A28)
//#define TRACK_S1_PIN            (A29)
//#define TRACK_S2_PIN            (B25)
//#define TRACK_S3_PIN            (A24)

#define TRACK_S0_PIN            (A24)
#define TRACK_S1_PIN            (B25)
#define TRACK_S2_PIN            (B2)
#define TRACK_S3_PIN            (B3)

// ADC 输入引脚 (接 CD74HC4067 的 COM 输出)
#define TRACK_ADC_PIN           (ADC0_CH5_B24)

extern uint16 tracking_value[TRACK_CHANNEL_NUM];
extern float err;
extern float last_err;

void    tracking16_init     (void);
uint16  tracking_read_once  (uint8 ch);
void    tracking_read_all   (void);
float linear_map(float x, float in_span, float out_span, float base_offset);
void calculate_error();

#endif
