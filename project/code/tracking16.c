#include "tracking16.h"
#include "menu.h"

uint16 tracking_value[TRACK_CHANNEL_NUM] = {0};

void tracking16_init(void)
{
    gpio_init(TRACK_S0_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(TRACK_S1_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(TRACK_S2_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    adc_init(TRACK_ADC_PIN, ADC_12BIT);
}

int8 lvbo = 80;

uint16 tracking_read_once(uint8 ch)
{
    uint16 adc_raw;
    uint16 value;

    gpio_set_level(TRACK_S0_PIN, (ch >> 0) & 0x01);
    gpio_set_level(TRACK_S1_PIN, (ch >> 1) & 0x01);
    gpio_set_level(TRACK_S2_PIN, (ch >> 2) & 0x01);

    adc_mean_filter_convert(TRACK_ADC_PIN, 20);
    adc_raw = adc_mean_filter_convert(TRACK_ADC_PIN, lvbo);

    value = (uint16)(adc_raw * 0.02442f);
    if (value > 100U)
    {
        value = 100U;
    }

    return value;
}

void tracking_read_all(void)
{
    uint8 i;

    for (i = 0U; i < TRACK_CHANNEL_NUM; i++)
    {
        tracking_value[i] = tracking_read_once(i);
    }
}

float linear_map(float x, float in_span, float out_span, float base_offset)
{
    float val;
    float out_max;

    if (in_span == 0.0f)
    {
        return base_offset;
    }

    val = (out_span / in_span) * (x - base_offset) + base_offset;
    out_max = base_offset + out_span;
    if (val < base_offset)
    {
        val = base_offset;
    }
    if (val > out_max)
    {
        val = out_max;
    }

    return val;
}

float err = 0.0f;
float last_err = 0.0f;
int8 tracking_ok[8];
uint8 TRACK_BLACK_THRESHOLD = 65U;

void calculate_error(void)
{
    int8 sum_weight = 0;
    uint8 hit_cnt = 0U;
    uint8 i;
    uint8 real_idx;
    const int8 weight_table[8] = {-8, -4, -2, -1, 1, 2, 4, 8};
    const uint8 calc_index_order[8] = {0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U};

    for (i = 0U; i < 8U; i++)
    {
        real_idx = calc_index_order[i];

        if (menu_display_is_allowed() && !menu_is_active())
        {
            ips200_show_uint((i % 8U) * 30U, 16U,
                             (tracking_value[real_idx] >= TRACK_BLACK_THRESHOLD) ? 1U : 0U,
                             3U);
            ips200_show_uint((i % 8U) * 30U, 32U, tracking_value[real_idx], 3U);
        }

        if (tracking_value[i] >= TRACK_BLACK_THRESHOLD)
        {
            tracking_ok[i] = 1;
            hit_cnt++;
        }
        else
        {
            tracking_ok[i] = 0;
        }

        sum_weight += tracking_ok[i] * weight_table[real_idx];
    }

    if (hit_cnt == 0U)
    {
        err = Abs(err) / err * weight_table[7];
    }
    else
    {
        err = (float)sum_weight / hit_cnt;
    }

    last_err = err;
}
