#include "zf_common_headfile.h"


#define ENCODER1_TIMER  TIM_A1
#define ENCODER1_LSB    TIMA1_ENCODER1_CH1_B17
#define ENCODER1_DIR    B18

#define ENCODER2_TIMER  TIM_G6
#define ENCODER2_LSB    TIMG6_ENCODER1_CH1_B26
#define ENCODER2_DIR    B27

#define PIT_TIMER       ( PIT_TIM_G0 )


extern int16 encoder_l;
extern int16 encoder_r;

void encoder_init(void);

