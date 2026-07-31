#include "menu.h"
#include "encoder.h"
#include "motor.h"
#include "timer.h"
#include "tracking16.h"

#define PATH_0_MIN_TICKS           (150U)
#define PATH_1_MIN_TICKS           (50U)
#define STOP_CONFIRM_TICKS         (3U)

uint8 menu_path_index = 0U;

static uint8 stop_match_ticks = 0U;
static uint8 last_path_index = 0U;
static uint8 last_run_flag = 0U;
static uint32 last_stop_sample_tick = 0U;

static void road_stop(void)
{
    run_flag = 0U;
    lap_timer_stop();
    stop_match_ticks = 0U;
}

static uint8 road_stop_confirmed(uint8 condition)
{
    if (last_stop_sample_tick == tick_100ms)
    {
        return stop_match_ticks >= STOP_CONFIRM_TICKS;
    }

    last_stop_sample_tick = tick_100ms;
    if (condition)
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

    return stop_match_ticks >= STOP_CONFIRM_TICKS;
}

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
    uint8 ok = 0U;
    uint8 stop_condition = 0U;
    uint16 elapsed;

    if (!run_flag || !lap_timer_is_running())
    {
        stop_match_ticks = 0U;
        last_run_flag = 0U;
        return;
    }

    if (!last_run_flag || last_path_index != menu_path_index)
    {
        stop_match_ticks = 0U;
        last_stop_sample_tick = tick_100ms;
        last_path_index = menu_path_index;
    }
    last_run_flag = 1U;

    for (uint8 i = 0U; i < 8U; i++)
    {
        if (tracking_ok[i] == 1)
        {
            ok++;
        }
    }

    elapsed = lap_timer_get_elapsed();
	switch(menu_path_index)
    {
        case 0U://A
            stop_condition = (elapsed >= PATH_0_MIN_TICKS) && (ok >= 4U);
            break;
        case 1U://B
            stop_condition = (elapsed >= PATH_1_MIN_TICKS) && (ctrl_err > 3.0f);
            break;
        default:
            menu_path_index = 0U;
            last_path_index = 0U;
            stop_match_ticks = 0U;
            break;
    }

    if (road_stop_confirmed(stop_condition))
    {
        road_stop();
    }
}
