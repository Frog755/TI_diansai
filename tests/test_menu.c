#include "menu.h"
#include "motor.h"
#include "pid.h"

#include <stdint.h>
#include <stdio.h>

extern uint8 menu_is_active(void);
extern void menu_key_scan(void);

#define PANEL_KEY_UP       KEY_2
#define PANEL_KEY_DOWN     KEY_3
#define PANEL_KEY_ENTER    KEY_4

float speed = 70.0f;
float speed_diff;
float left_target_speed;
float right_target_speed;
float motor_speed_accel_step_5ms = 0.25f;
float motor_speed_decel_step_5ms = 0.15f;
uint8 angle;
volatile uint8 run_flag;
volatile float ctrl_err;
int16 pwm_l;
int16 pwm_r;
volatile int16 speed_l;
volatile int16 speed_r;
int16 motion_stop_stationary_pulses_per_tick = 30;
volatile uint32 encoder_odometer;
volatile uint32 tick_100ms;
uint8 TRACK_BLACK_THRESHOLD = 70U;
RS_Incremental_PID turn_pid;

static key_state_enum key_state[KEY_NUMBER];
static uint16 fake_elapsed_ticks;
static uint8 fake_timer_running;
static uint8 stop_request_count;

key_state_enum key_get_state(key_index_enum key_n)
{
    return key_state[key_n];
}

void key_scanner(void) {}

void key_clear_state(key_index_enum key_n)
{
    key_state[key_n] = KEY_RELEASE;
}

void key_clear_all_state(void)
{
    uint8 index;

    for (index = 0U; index < KEY_NUMBER; index++)
    {
        key_state[index] = KEY_RELEASE;
    }
}

void ips200_clear(void) {}
void ips200_show_string(uint16 x, uint16 y, const char dat[])
{
    (void)x;
    (void)y;
    (void)dat;
}
void ips200_show_int(uint16 x, uint16 y, int32 dat, uint8 num)
{
    (void)x;
    (void)y;
    (void)dat;
    (void)num;
}
void ips200_show_uint(uint16 x, uint16 y, uint32 dat, uint8 num)
{
    (void)x;
    (void)y;
    (void)dat;
    (void)num;
}
void ips200_show_float(uint16 x, uint16 y, double dat, uint8 num, uint8 pointnum)
{
    (void)x;
    (void)y;
    (void)dat;
    (void)num;
    (void)pointnum;
}

void motor_request_stop(void) { stop_request_count++; }
uint8 motor_is_braking(void) { return 0U; }
uint16 motor_get_brake_lead_ticks(void) { return 0U; }
uint16 lap_timer_get_elapsed(void) { return fake_elapsed_ticks; }
uint8 lap_timer_is_running(void) { return fake_timer_running; }
void lap_timer_stop(void) { fake_timer_running = 0U; }
void PID_reset_runtime(RS_Incremental_PID *pid)
{
    pid->Last_Err = 0.0f;
}

static void press(key_index_enum key, key_state_enum state)
{
    key_index_enum driver_key = key;

    if (key == PANEL_KEY_DOWN)
    {
        driver_key = KEY_4;
    }
    else if (key == PANEL_KEY_ENTER)
    {
        driver_key = KEY_3;
    }

    key_state[driver_key] = state;
    menu_key_scan();
    Menu_Run();
    key_state[driver_key] = KEY_RELEASE;
    menu_key_scan();
    Menu_Run();
}

static int float_changed(float before, float after)
{
    float difference = after - before;
    if (difference < 0.0f)
    {
        difference = -difference;
    }
    return difference > 0.0001f;
}

static int test_long_press_enters_and_exits_menu(void)
{
    menu_init();
    if (menu_is_active())
    {
        return 1;
    }

    press(KEY_4, KEY_LONG_PRESS);
    if (!menu_is_active())
    {
        return 1;
    }

    press(KEY_4, KEY_LONG_PRESS);
    return menu_is_active() ? 1 : 0;
}

static int test_topic_range_and_parking_values_are_editable(void)
{
    menu_init();
    press(KEY_4, KEY_LONG_PRESS);
    press(KEY_4, KEY_SHORT_PRESS);
    press(KEY_2, KEY_SHORT_PRESS);
    if ((topic != 2U) || (speed != 70.0f) ||
        (turn_pid.Kp2 != 0.50f) || (turn_pid.Kd != 0.24f) ||
        (motion_stop_stationary_pulses_per_tick != 30) ||
        (path_a_stop_ticks != 160U))
    {
        return 1;
    }
    press(KEY_3, KEY_SHORT_PRESS);
    if (topic != 1U)
    {
        return 1;
    }
    press(KEY_3, KEY_SHORT_PRESS);
    return topic == 1U ? 0 : 1;
}

static int test_topic_presets_apply_immediately(void)
{
    float unchanged_decel;

    menu_init();
    turn_pid.Kp = 0.15f;
    turn_pid.Kd2 = 0.0f;
    unchanged_decel = motor_speed_decel_step_5ms;

    topic_apply_parameters(2U);
    if ((speed != 70.0f) || (motor_speed_accel_step_5ms != 0.25f) ||
        (turn_pid.Kp2 != 0.50f) || (turn_pid.Kd != 0.24f) ||
        (turn_pid.Kp != 0.15f) || (turn_pid.Kd2 != 0.0f) ||
        (motor_speed_decel_step_5ms != unchanged_decel) ||
        (motion_stop_stationary_pulses_per_tick != 30) ||
        (path_a_stop_ticks != 160U) ||
        (topic_get_stop_mode() != TOPIC_STOP_PATH_A_TIME))
    {
        return 1;
    }

    topic_apply_parameters(4U);
    if ((speed != 70.0f) || (motor_speed_accel_step_5ms != 0.05f) ||
        (turn_pid.Kp2 != 0.30f) || (turn_pid.Kd != 0.18f) ||
        (turn_pid.Kp != 0.15f) || (turn_pid.Kd2 != 0.0f) ||
        (motor_speed_decel_step_5ms != unchanged_decel) ||
        (motion_stop_stationary_pulses_per_tick != 8) ||
        (path_b_stop_distance != 5500U) ||
        (topic_get_stop_mode() != TOPIC_STOP_PATH_B_DISTANCE))
    {
        return 1;
    }

    topic_apply_parameters(5U);
    if ((speed != 45.0f) || (motor_speed_accel_step_5ms != 0.05f) ||
        (turn_pid.Kp2 != 0.30f) || (turn_pid.Kd != 0.18f) ||
        (motion_stop_stationary_pulses_per_tick != 8) ||
        (path_a_stop_ticks != 290U) ||
        (topic_get_stop_mode() != TOPIC_STOP_PATH_A_TIME))
    {
        return 1;
    }

    topic_apply_parameters(6U);
    return (speed == 45.0f) &&
           (motor_speed_accel_step_5ms == 0.05f) &&
           (turn_pid.Kp2 == 0.30f) &&
           (turn_pid.Kd == 0.18f) &&
           (motion_stop_stationary_pulses_per_tick == 8) &&
           (path_a_stop_ticks == 290U) &&
           (topic_get_stop_mode() == TOPIC_STOP_PATH_A_TIME) ? 0 : 1;
}

static int test_topics_one_and_three_block_start(void)
{
    topic_apply_parameters(1U);
    if (topic_start_is_allowed())
    {
        return 1;
    }

    topic_apply_parameters(2U);
    if (!topic_start_is_allowed())
    {
        return 1;
    }

    topic_apply_parameters(3U);
    if (topic_start_is_allowed())
    {
        return 1;
    }

    topic_apply_parameters(4U);
    return topic_start_is_allowed() ? 0 : 1;
}

static int test_running_vehicle_rejects_topic_changes(void)
{
    float speed_before;

    menu_init();
    topic_apply_parameters(2U);
    speed_before = speed;
    run_flag = 1U;
    topic_apply_parameters(3U);
    run_flag = 0U;

    return (topic == 2U) && (speed == speed_before) &&
           topic_start_is_allowed() ? 0 : 1;
}

static int test_invalid_topic_cannot_enable_start(void)
{
    menu_init();
    topic = 0U;
    if (topic_start_is_allowed())
    {
        return 1;
    }

    topic = 7U;
    if (topic_start_is_allowed())
    {
        return 1;
    }

    topic_apply_parameters(1U);
    return 0;
}

static int test_topic_stop_mode_drives_the_real_stop_condition(void)
{
    uint8 requests_after_path_b;
    uint8 index;

    menu_init();
    ctrl_err = 0.0f;
    stop_request_count = 0U;
    tick_100ms = 0U;

    topic_apply_parameters(4U);
    run_flag = 1U;
    encoder_odometer = path_b_stop_distance;
    fake_elapsed_ticks = 0U;
    fake_timer_running = 1U;
    road_select();
    for (index = 0U; index < 3U; index++)
    {
        tick_100ms++;
        road_select();
    }
    if (stop_request_count != 1U)
    {
        run_flag = 0U;
        return 1;
    }

    requests_after_path_b = stop_request_count;
    run_flag = 0U;
    road_select();
    topic_apply_parameters(2U);
    encoder_odometer = 0xFFFFFFFFU;
    fake_elapsed_ticks = 159U;
    run_flag = 1U;
    tick_100ms++;
    road_select();
    for (index = 0U; index < 3U; index++)
    {
        tick_100ms++;
        road_select();
    }
    if (stop_request_count != requests_after_path_b)
    {
        run_flag = 0U;
        return 1;
    }

    fake_elapsed_ticks = 160U;
    for (index = 0U; index < 3U; index++)
    {
        tick_100ms++;
        road_select();
    }
    run_flag = 0U;
    road_select();
    return stop_request_count == (uint8)(requests_after_path_b + 1U) ? 0 : 1;
}

static int test_reapplying_topic_clears_path_b_reached_latch(void)
{
    uint8 index;

    menu_init();
    topic_apply_parameters(4U);
    run_flag = 1U;
    ctrl_err = 0.0f;
    stop_request_count = 0U;
    tick_100ms = 0U;
    encoder_odometer = path_b_stop_distance;
    road_select();

    run_flag = 0U;
    topic_apply_parameters(4U);
    encoder_odometer = 0U;
    run_flag = 1U;
    for (index = 0U; index < 3U; index++)
    {
        tick_100ms++;
        road_select();
    }
    run_flag = 0U;
    road_select();

    return stop_request_count == 0U ? 0 : 1;
}

static int test_parking_values_are_editable(void)
{
    uint16 initial_a_time;
    uint32 initial_b_distance;

    menu_init();
    press(KEY_4, KEY_LONG_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_4, KEY_SHORT_PRESS);

    press(KEY_4, KEY_SHORT_PRESS);
    initial_a_time = path_a_stop_ticks;
    press(KEY_2, KEY_SHORT_PRESS);
    if (path_a_stop_ticks <= initial_a_time)
    {
        return 1;
    }
    press(KEY_4, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    initial_b_distance = path_b_stop_distance;
    press(KEY_4, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    return path_b_stop_distance < initial_b_distance ? 0 : 1;
}

static int test_speed_items_include_accel_decel_and_stop_threshold(void)
{
    float initial_accel;
    float initial_decel;
    int16 initial_stop_threshold;

    menu_init();
    press(KEY_4, KEY_LONG_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_4, KEY_SHORT_PRESS);

    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    initial_accel = motor_speed_accel_step_5ms;
    press(KEY_4, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    if (!float_changed(initial_accel, motor_speed_accel_step_5ms))
    {
        return 1;
    }
    press(KEY_4, KEY_SHORT_PRESS);

    press(KEY_3, KEY_SHORT_PRESS);
    initial_decel = motor_speed_decel_step_5ms;
    press(KEY_4, KEY_SHORT_PRESS);
    press(KEY_2, KEY_SHORT_PRESS);
    if (!float_changed(initial_decel, motor_speed_decel_step_5ms))
    {
        return 1;
    }
    press(KEY_4, KEY_SHORT_PRESS);

    press(KEY_3, KEY_SHORT_PRESS);
    initial_stop_threshold = motion_stop_stationary_pulses_per_tick;
    press(KEY_4, KEY_SHORT_PRESS);
    press(KEY_2, KEY_SHORT_PRESS);
    return motion_stop_stationary_pulses_per_tick > initial_stop_threshold ? 0 : 1;
}

static int test_long_press_from_editing_returns_to_parent_menu(void)
{
    menu_init();
    press(KEY_4, KEY_LONG_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_4, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_4, KEY_SHORT_PRESS);

    press(KEY_4, KEY_LONG_PRESS);
    press(KEY_4, KEY_LONG_PRESS);
    return menu_is_active() ? 1 : 0;
}

static int test_path_b_distance_saturates_at_uint32_maximum(void)
{
    menu_init();
    press(KEY_4, KEY_LONG_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    press(KEY_4, KEY_SHORT_PRESS);
    press(KEY_3, KEY_SHORT_PRESS);
    path_b_stop_distance = UINT32_MAX - 50U;
    press(KEY_4, KEY_SHORT_PRESS);

    press(KEY_2, KEY_SHORT_PRESS);
    if (path_b_stop_distance != UINT32_MAX)
    {
        return 1;
    }

    press(KEY_3, KEY_SHORT_PRESS);
    return path_b_stop_distance == (UINT32_MAX - 100U) ? 0 : 1;
}

static int test_key_event_survives_until_main_loop_consumes_it(void)
{
    menu_init();
    press(PANEL_KEY_ENTER, KEY_LONG_PRESS);
    return menu_is_active() ? 0 : 1;
}

static int test_panel_key_three_moves_down_and_key_four_enters(void)
{
    uint8 initial_threshold = TRACK_BLACK_THRESHOLD;

    menu_init();
    press(PANEL_KEY_ENTER, KEY_LONG_PRESS);
    press(PANEL_KEY_DOWN, KEY_SHORT_PRESS);
    press(PANEL_KEY_ENTER, KEY_SHORT_PRESS);
    press(PANEL_KEY_DOWN, KEY_SHORT_PRESS);

    return TRACK_BLACK_THRESHOLD == (uint8)(initial_threshold - 1U) ? 0 : 1;
}

static int test_non_menu_long_press_does_not_block_later_short_press(void)
{
    menu_init();
    key_state[KEY_1] = KEY_LONG_PRESS;
    menu_key_scan();
    if (menu_key_get_state(KEY_1) != KEY_RELEASE)
    {
        return 1;
    }

    key_state[KEY_1] = KEY_SHORT_PRESS;
    menu_key_scan();
    return menu_key_get_state(KEY_1) == KEY_SHORT_PRESS ? 0 : 1;
}

static int test_display_is_disabled_while_running(void)
{
    run_flag = 0U;
    if (!menu_display_is_allowed())
    {
        return 1;
    }

    run_flag = 1U;
    if (menu_display_is_allowed())
    {
        run_flag = 0U;
        return 1;
    }

    run_flag = 0U;
    return 0;
}

int main(void)
{
    if (test_long_press_enters_and_exits_menu())
    {
        fprintf(stderr, "menu entry/exit test failed\n");
        return 1;
    }
    if (test_topic_range_and_parking_values_are_editable())
    {
        fprintf(stderr, "topic range menu test failed\n");
        return 1;
    }
    if (test_topic_presets_apply_immediately())
    {
        fprintf(stderr, "topic preset test failed\n");
        return 1;
    }
    if (test_topics_one_and_three_block_start())
    {
        fprintf(stderr, "topic start permission test failed\n");
        return 1;
    }
    if (test_running_vehicle_rejects_topic_changes())
    {
        fprintf(stderr, "running topic change guard test failed\n");
        return 1;
    }
    if (test_invalid_topic_cannot_enable_start())
    {
        fprintf(stderr, "invalid topic guard test failed\n");
        return 1;
    }
    if (test_topic_stop_mode_drives_the_real_stop_condition())
    {
        fprintf(stderr, "topic stop mode test failed\n");
        return 1;
    }
    if (test_reapplying_topic_clears_path_b_reached_latch())
    {
        fprintf(stderr, "topic stop state reset test failed\n");
        return 1;
    }
    if (test_parking_values_are_editable())
    {
        fprintf(stderr, "parking menu test failed\n");
        return 1;
    }
    if (test_speed_items_include_accel_decel_and_stop_threshold())
    {
        fprintf(stderr, "speed menu test failed\n");
        return 1;
    }
    if (test_long_press_from_editing_returns_to_parent_menu())
    {
        fprintf(stderr, "editing long-press return test failed\n");
        return 1;
    }
    if (test_path_b_distance_saturates_at_uint32_maximum())
    {
        fprintf(stderr, "path B distance saturation test failed\n");
        return 1;
    }
    if (test_key_event_survives_until_main_loop_consumes_it())
    {
        fprintf(stderr, "latched key event test failed\n");
        return 1;
    }
    if (test_panel_key_three_moves_down_and_key_four_enters())
    {
        fprintf(stderr, "panel key mapping test failed\n");
        return 1;
    }
    if (test_non_menu_long_press_does_not_block_later_short_press())
    {
        fprintf(stderr, "non-menu key event test failed\n");
        return 1;
    }
    if (test_display_is_disabled_while_running())
    {
        fprintf(stderr, "display guard test failed\n");
        return 1;
    }

    puts("menu tests passed");
    return 0;
}
