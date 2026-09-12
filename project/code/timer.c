#include "timer.h"
#include "encoder.h"
#include "menu.h"

#define TIMER_ENCODER_START_THRESHOLD  (5)
#define TIMER_ENCODER_STOP_THRESHOLD   (5)

Timer timer;

void lap_timer_init(void)
{
    timer.start_tick = 0;
    timer.elapsed = 0;
    timer.final_elapsed = 0;
    timer.state = TIMER_IDLE;
}

void lap_timer_start(void)
{
    timer.start_tick = tick_100ms;
    timer.elapsed = 0;
    timer.final_elapsed = 0;
    timer.state = TIMER_RUNNING;
}

void lap_timer_stop(void)
{
    if (timer.state == TIMER_RUNNING) {
        timer.final_elapsed = tick_100ms - timer.start_tick;
        timer.state = TIMER_IDLE;
    }
}

void lap_timer_update(void)
{
    uint16 left = (speed_l >= 0) ? (uint16)speed_l : (uint16)(-speed_l);
    uint16 right = (speed_r >= 0) ? (uint16)speed_r : (uint16)(-speed_r);

    if (timer.state == TIMER_RUNNING)
    {
        timer.elapsed = tick_100ms - timer.start_tick;
        if (left < TIMER_ENCODER_STOP_THRESHOLD &&
            right < TIMER_ENCODER_STOP_THRESHOLD)
        {
            lap_timer_stop();
        }
    }
    else if (left > TIMER_ENCODER_START_THRESHOLD ||
             right > TIMER_ENCODER_START_THRESHOLD)
    {
        lap_timer_start();
    }
}

uint16 lap_timer_get_elapsed(void)
{
    if (timer.state == TIMER_RUNNING)
    {
        return (uint16)(tick_100ms - timer.start_tick);
    }

    return timer.final_elapsed;
}

uint8 lap_timer_is_running(void)
{
    return timer.state == TIMER_RUNNING;
}

void lap_timer_show(uint16 x, uint16 y)
{
    uint16 elapsed = lap_timer_get_elapsed();
    uint16 sec = elapsed / 10;
    uint16 frac = elapsed % 10;
    char tbuf[16];

    if (!menu_display_is_allowed())
    {
        return;
    }

    sprintf(tbuf, "%u.%01u s", sec, frac);
    ips200_show_string(x, y, "time:");
    ips200_show_string(x + 48, y, tbuf);
}
