#include "menu.h"
#include "motor.h"
#include "encoder.h"


#define PATH_0_MIN_TICKS           (160U)     //正常测试慢速290    
#define PATH_1_ODOMETER_STOP       (5500U)
#define STOP_CONFIRM_TICKS         (3U)

uint8 menu_path_index = 0U;

static uint8 stop_match_ticks = 0U;
static uint8 last_path_index = 0U;
static uint8 last_run_flag = 0U;
static uint32 last_stop_sample_tick = 0U;
static uint8 path_b_distance_reached = 0U;

static void menu_show_path(void)
{
    ips200_show_string(0, 16*4, "PATH:");
    ips200_show_uint(40, 16*4, menu_path_index, 1);
}

void menu_init(void)
{
    menu_path_index = 0U;
    menu_show_path();
}

void Menu_Run(void)
{
    if (KEY_SHORT_PRESS == key_get_state(KEY_3))
    {
        if (0U == menu_path_index)
        {
            menu_path_index = MENU_PATH_COUNT - 1U;
        }
        else
        {
            menu_path_index--;
        }
        key_clear_state(KEY_3);
        menu_show_path();
    }
    else if (KEY_SHORT_PRESS == key_get_state(KEY_4))
    {
        menu_path_index++;
        if (MENU_PATH_COUNT <= menu_path_index)
        {
            menu_path_index = 0U;
        }
        key_clear_state(KEY_4);
        menu_show_path();
    }
}

void road_select(void)
{
    uint8 stop_condition = 0U;
    uint16 elapsed;
    uint16 brake_lead_ticks;

    if (!run_flag)
    {
        stop_match_ticks = 0U;
        last_run_flag = 0U;
        return;
    }

    if (motor_is_braking())
    {
        return;
    }

    if (!last_run_flag || last_path_index != menu_path_index)
    {
        stop_match_ticks = 0U;
        last_stop_sample_tick = tick_100ms;
        last_path_index = menu_path_index;
        path_b_distance_reached = 0U;
    }
    last_run_flag = 1U;

    elapsed = lap_timer_get_elapsed();
	brake_lead_ticks = motor_get_brake_lead_ticks();

    switch(menu_path_index)
    {
        case 0U://A
            stop_condition = (elapsed + brake_lead_ticks >= PATH_0_MIN_TICKS) &&
                             (ctrl_err <= 5U);
            break;
        case 1U://B
            if (encoder_odometer >= PATH_1_ODOMETER_STOP)
            {
                path_b_distance_reached = 1U;
                if (lap_timer_is_running())
                {
                    lap_timer_stop();
                }
            }
            stop_condition = path_b_distance_reached && (ctrl_err <= 5U);
            break;
        default:
            menu_path_index = 0U;
            last_path_index = 0U;
            stop_match_ticks = 0U;
            break;
    }

    /* 连续 STOP_CONFIRM_TICKS 个 100 ms 采样满足条件后开始刹车。 */
    if (last_stop_sample_tick != tick_100ms)
    {
        last_stop_sample_tick = tick_100ms;
        if (stop_condition)
        {
            if (stop_match_ticks < STOP_CONFIRM_TICKS)
            {
                stop_match_ticks++;
            }
        }
        else
        {
            stop_match_ticks = 0U;
        }
    }

    if (stop_match_ticks >= STOP_CONFIRM_TICKS)
    {
        motor_request_stop();
        stop_match_ticks = 0U;
    }
}
