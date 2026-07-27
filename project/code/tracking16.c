#include "tracking16.h"

uint16 tracking_value[TRACK_CHANNEL_NUM] = {0};

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     16路光电管模块初始化
// 参数说明     void
// 返回参数     void
// 使用示例     tracking16_init();
//-------------------------------------------------------------------------------------------------------------------
void tracking16_init(void)
{
    gpio_init(TRACK_S0_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(TRACK_S1_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(TRACK_S2_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(TRACK_S3_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    adc_init(TRACK_ADC_PIN, ADC_12BIT);
}

int8 lvbo=80;
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取单通道光电管数据
// 参数说明     ch              通道号 0-15
// 返回参数     uint16          ADC值 0-100
// 使用示例     uint16 val = tracking_read_once(0);
//-------------------------------------------------------------------------------------------------------------------
uint16 tracking_read_once(uint8 ch)
{
    uint16 adc_raw;
    uint16 value;

    gpio_set_level(TRACK_S0_PIN, (ch >> 0) & 0x01);
    gpio_set_level(TRACK_S1_PIN, (ch >> 1) & 0x01);
    gpio_set_level(TRACK_S2_PIN, (ch >> 2) & 0x01);
    gpio_set_level(TRACK_S3_PIN, (ch >> 3) & 0x01);

    // 丢弃前几次采样避免串扰
    adc_mean_filter_convert(TRACK_ADC_PIN, 20);

    // 取 50 次均值
    adc_raw = adc_mean_filter_convert(TRACK_ADC_PIN, lvbo);

    // 0-4095 映射到 0-100
    value = (uint16)(adc_raw * 0.02442f);
    if(value > 100) value = 100;

    return value;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取全部16路光电管数据，结果存入 tracking_value[]
// 参数说明     void
// 返回参数     void
// 使用示例     tracking_read_all();
//-------------------------------------------------------------------------------------------------------------------
void tracking_read_all(void)
{
    uint8 i;
    for(i = 0; i < TRACK_CHANNEL_NUM; i++)
    {
        tracking_value[i] = tracking_read_once(i);
    }
}

float linear_map(float x, float in_span, float out_span, float base_offset)
{
		if (in_span == 0)
        return base_offset;
	
    float val = (out_span / in_span) * (x - base_offset) + base_offset;

    // 上下限钳位
    float out_max = base_offset + out_span;
    if (val < base_offset) val = base_offset;
    if (val > out_max) val = out_max;

    return val;
}

float err = 0;
float last_err = 0;
int8 tracking_ok[16];

uint8 TRACK_BLACK_THRESHOLD = 75;

void calculate_error()
{
	int8 sum_weight = 0;
  uint8 hit_cnt = 0;
	
	int8 weight_table[16] =              {8,7,6,5, 4,3,2,1, -1,-2,-3,-4, -5,-6,-7,-8};	//权重表
	const uint8_t calc_index_order[16] = {4,5,6,7, 0,1,2,3, 12,13,14,15, 8,9,10,11};		//显示遍历顺序
	
	for(uint8_t i = 0; i < 16; i++)
    {
        uint8_t real_idx = calc_index_order[i];
			
//				if(i == 2 || i == 10 || i == 14)
//						TRACK_BLACK_THRESHOLD = 95;
//				else if (i == 1 || i == 3 || i == 0 || i == 13)
//						TRACK_BLACK_THRESHOLD = 20;
//				else
//						TRACK_BLACK_THRESHOLD = 70;
				
				//屏幕显示
        if(tracking_value[real_idx] >= TRACK_BLACK_THRESHOLD)
						ips200_show_uint((i % 8) * 30, (i / 8) * 16, 1, 3);
				else
					ips200_show_uint((i % 8) * 30, (i / 8) * 16, 0, 3);
				

				//显示ADC值
//				ips200_show_uint((i % 8) * 30, (i / 8) * 16, tracking_value[real_idx], 3);
				
				// ADC值 > 阈值 = 检测到黑线，参与权重计算
				if(tracking_value[i] >= TRACK_BLACK_THRESHOLD)
				{
						tracking_ok[i] = 1;
            hit_cnt++;
				}
				else
					tracking_ok[i] = 0;
				
				sum_weight += tracking_ok[i] * weight_table[real_idx];
    }

		// 所有管子无黑线，继承误差
    if(hit_cnt == 0)
    {
        err = Abs(err) / err * weight_table[0];
    }
    else
    {
        err = (float)sum_weight / hit_cnt;
    }
		
		last_err = err;
}

