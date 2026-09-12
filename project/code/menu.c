#include "menu.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "timer.h"
#include "tracking16.h"
#include "motion_stop.h"

#define STOP_CONFIRM_TICKS          (3U)
#define MENU_PAGE_NONE              (255U)
#define MENU_KEY_UP                 KEY_2
#define MENU_KEY_DOWN               KEY_4
#define MENU_KEY_ENTER              KEY_3

typedef enum
{
    MENU_PAGE_ROOT = 0U,
    MENU_PAGE_PARKING,
    MENU_PAGE_SPEED,
    MENU_PAGE_TURN_PID,
    MENU_PAGE_COUNT,
} MenuPage;

typedef enum
{
    MENU_ITEM_GROUP = 0U,
    MENU_ITEM_UINT8,
    MENU_ITEM_UINT16,
    MENU_ITEM_UINT32,
    MENU_ITEM_INT16,
    MENU_ITEM_FLOAT,
} MenuItemType;

typedef struct
{
    const char *label;
    MenuItemType type;
    void *value;
    float step;
    float minimum;
    float maximum;
    uint8 decimals;
    MenuPage child;
} MenuItem;

typedef struct
{
    uint8 start_allowed;
    uint8 apply_run_parameters;
    TopicStopMode stop_mode;
    float target_speed;
    float accel_step_5ms;
    float turn_kp2;
    float turn_kd;
    int16 stationary_pulses;
    uint16 path_a_ticks;
    uint32 path_b_distance;
} TopicParameters;

uint8 topic = TOPIC_MIN;
uint8 menu_path_index = 0U;
uint16 path_a_stop_ticks = 280U; //     280     //    160
uint32 path_b_stop_distance = 5500U;

/*
 *     Ŀ  Ԥ     ֻ  Ҫ ڴ˱  ޸ġ 
 *   Ŀ 1  3   ֹ           ֵ ǰ    ֵ   䡣
 * Kp  Kd2  ͼ  ٲ           ĿԤ           ʱ   ޸ġ 
 */
static const TopicParameters topic_parameters[TOPIC_MAX] =
{
    /*   Ŀ 1  ռλ    ֹ       */
    {0U, 0U, TOPIC_STOP_NONE,             0.0f,  0.0f,  0.0f,  0.0f,   0,    0U,     0U},
    /*   Ŀ 2      ·   A    ʱ  ͣ     */
    {1U, 1U, TOPIC_STOP_PATH_A_TIME,     70.0f, 0.25f, 0.50f, 0.24f,  30,  160U,     0U},
    /*   Ŀ 3  ռλ    ֹ       */
    {0U, 0U, TOPIC_STOP_NONE,             0.0f,  0.0f,  0.0f,  0.0f,   0,    0U,     0U},
    /*   Ŀ 4      ·   B              ͣ     */
    {1U, 1U, TOPIC_STOP_PATH_B_DISTANCE, 70.0f, 0.05f, 0.30f, 0.18f,   8,    0U,  5500U},
    /*   Ŀ 5  6      ·   A    ʱ  ͣ     */
    {1U, 1U, TOPIC_STOP_PATH_A_TIME,     45.0f, 0.05f, 0.30f, 0.18f,   8,  290U,     0U},
    {1U, 1U, TOPIC_STOP_PATH_A_TIME,     45.0f, 0.05f, 0.30f, 0.18f,   8,  290U,     0U},
};

static TopicStopMode active_stop_mode = TOPIC_STOP_NONE;
static uint8 applied_topic = TOPIC_MIN;

static uint8 stop_match_ticks = 0U;
static TopicStopMode last_stop_mode = TOPIC_STOP_NONE;
static uint8 last_run_flag = 0U;
static uint32 last_stop_sample_tick = 0U;
static uint8 path_b_distance_reached = 0U;

static uint8 menu_active = 0U;
static uint8 menu_editing = 0U;
static uint8 menu_dirty = 0U;
static uint8 menu_long_press_handled = 0U;
static MenuPage menu_page = MENU_PAGE_ROOT;
static uint8 menu_cursor = 0U;
static uint8 menu_parent_cursor[MENU_PAGE_COUNT];
static volatile key_state_enum menu_key_state[KEY_NUMBER];
static volatile uint8 menu_enter_long_seen = 0U;

static const MenuItem root_items[] =
{
    {"Topic", MENU_ITEM_UINT8, &topic, 1.0f, (float)TOPIC_MIN, (float)TOPIC_MAX, 0U, MENU_PAGE_NONE},
    {"Threshold", MENU_ITEM_UINT8, &TRACK_BLACK_THRESHOLD, 1.0f, 0.0f, 100.0f, 0U, MENU_PAGE_NONE},
    {"Parking", MENU_ITEM_GROUP, 0, 0.0f, 0.0f, 0.0f, 0U, MENU_PAGE_PARKING},
    {"Speed", MENU_ITEM_GROUP, 0, 0.0f, 0.0f, 0.0f, 0U, MENU_PAGE_SPEED},
};

static const MenuItem parking_items[] =
{
    {"A Time", MENU_ITEM_UINT16, &path_a_stop_ticks, 10.0f, 0.0f, 65535.0f, 0U, MENU_PAGE_NONE},
    {"B Distance", MENU_ITEM_UINT32, &path_b_stop_distance, 100.0f, 0.0f, 4294967295.0f, 0U, MENU_PAGE_NONE},
};

static const MenuItem speed_items[] =
{
    {"Turn PID", MENU_ITEM_GROUP, 0, 0.0f, 0.0f, 0.0f, 0U, MENU_PAGE_TURN_PID},
    {"Speed", MENU_ITEM_FLOAT, &speed, 1.0f, 0.0f, 1000.0f, 1U, MENU_PAGE_NONE},
    {"Accel/5ms", MENU_ITEM_FLOAT, &motor_speed_accel_step_5ms, 0.01f, 0.01f, 20.0f, 2U, MENU_PAGE_NONE},
    {"Decel/5ms", MENU_ITEM_FLOAT, &motor_speed_decel_step_5ms, 0.01f, 0.01f, 20.0f, 2U, MENU_PAGE_NONE},
    {"Stop Enc", MENU_ITEM_INT16, &motion_stop_stationary_pulses_per_tick, 1.0f, 0.0f, 32767.0f, 0U, MENU_PAGE_NONE},
};

static const MenuItem turn_pid_items[] =
{
    {"Kp", MENU_ITEM_FLOAT, &turn_pid.Kp, 0.01f, -100.0f, 100.0f, 2U, MENU_PAGE_NONE},
    {"Kp2", MENU_ITEM_FLOAT, &turn_pid.Kp2, 0.01f, -100.0f, 100.0f, 2U, MENU_PAGE_NONE},
    {"Kd", MENU_ITEM_FLOAT, &turn_pid.Kd, 0.01f, -100.0f, 100.0f, 2U, MENU_PAGE_NONE},
    {"Kd2", MENU_ITEM_FLOAT, &turn_pid.Kd2, 0.01f, -100.0f, 100.0f, 2U, MENU_PAGE_NONE},
};

static const MenuItem *menu_get_items(MenuPage page, uint8 *count)
{
    switch (page)
    {
        case MENU_PAGE_ROOT:
            *count = (uint8)(sizeof(root_items) / sizeof(root_items[0]));
            return root_items;
        case MENU_PAGE_PARKING:
            *count = (uint8)(sizeof(parking_items) / sizeof(parking_items[0]));
            return parking_items;
        case MENU_PAGE_SPEED:
            *count = (uint8)(sizeof(speed_items) / sizeof(speed_items[0]));
            return speed_items;
        case MENU_PAGE_TURN_PID:
            *count = (uint8)(sizeof(turn_pid_items) / sizeof(turn_pid_items[0]));
            return turn_pid_items;
        default:
            *count = 0U;
            return 0;
    }
}

static MenuPage menu_get_parent(MenuPage page)
{
    switch (page)
    {
        case MENU_PAGE_PARKING:
        case MENU_PAGE_SPEED:
            return MENU_PAGE_ROOT;
        case MENU_PAGE_TURN_PID:
            return MENU_PAGE_SPEED;
        default:
            return MENU_PAGE_ROOT;
    }
}

static const char *menu_get_title(MenuPage page)
{
    switch (page)
    {
        case MENU_PAGE_PARKING:
            return "MENU: PARKING";
        case MENU_PAGE_SPEED:
            return "MENU: SPEED";
        case MENU_PAGE_TURN_PID:
            return "MENU: TURN PID";
        default:
            return "MENU: ROOT";
    }
}

static void menu_show_value(const MenuItem *item, uint16 y)
{
    switch (item->type)
    {
        case MENU_ITEM_UINT8:
            ips200_show_uint(144U, y, *(uint8 *)item->value, 3U);
            break;
        case MENU_ITEM_UINT16:
            ips200_show_uint(144U, y, *(uint16 *)item->value, 5U);
            break;
        case MENU_ITEM_UINT32:
            ips200_show_uint(144U, y, *(uint32 *)item->value, 8U);
            break;
        case MENU_ITEM_INT16:
            ips200_show_int(144U, y, *(int16 *)item->value, 5U);
            break;
        case MENU_ITEM_FLOAT:
            ips200_show_float(144U, y, *(float *)item->value, 4U, item->decimals);
            break;
        case MENU_ITEM_GROUP:
            ips200_show_string(216U, y, ">");
            break;
        default:
            break;
    }
}

static void menu_render(void)
{
    const MenuItem *items;
    uint8 count;
    uint8 index;
    uint16 y;

    if (!menu_active || !menu_dirty || !menu_display_is_allowed())
    {
        return;
    }

    items = menu_get_items(menu_page, &count);
    ips200_clear();
    ips200_show_string(0U, 0U, menu_get_title(menu_page));

    for (index = 0U; index < count; index++)
    {
        y = (uint16)(16U * (index + 1U));
        ips200_show_string(0U, y, (index == menu_cursor) ? ">" : " ");
        ips200_show_string(16U, y, items[index].label);
        menu_show_value(&items[index], y);
    }

    if (menu_editing)
    {
        ips200_show_string(0U, 16U * 18U, "EDIT: K2+ K3- K4 OK");
    }
    else
    {
        ips200_show_string(0U, 16U * 18U, "K4: ENTER  HOLD: BACK");
    }

    menu_dirty = 0U;
}

static float menu_limit_float(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static void menu_adjust_uint32(uint32 *value, uint32 step, int8 direction)
{
    if (direction > 0)
    {
        *value = (*value > (0xFFFFFFFFU - step)) ? 0xFFFFFFFFU : (*value + step);
    }
    else
    {
        *value = (*value < step) ? 0U : (*value - step);
    }
}

static void menu_adjust_value(const MenuItem *item, int8 direction)
{
    float value;

    if ((item->type == MENU_ITEM_GROUP) || (item->value == 0))
    {
        return;
    }

    switch (item->type)
    {
        case MENU_ITEM_UINT8:
            value = (float)(*(uint8 *)item->value) + (float)direction * item->step;
            *(uint8 *)item->value = (uint8)menu_limit_float(value, item->minimum, item->maximum);
            break;
        case MENU_ITEM_UINT16:
            value = (float)(*(uint16 *)item->value) + (float)direction * item->step;
            *(uint16 *)item->value = (uint16)menu_limit_float(value, item->minimum, item->maximum);
            break;
        case MENU_ITEM_UINT32:
            menu_adjust_uint32((uint32 *)item->value, (uint32)item->step, direction);
            break;
        case MENU_ITEM_INT16:
            value = (float)(*(int16 *)item->value) + (float)direction * item->step;
            *(int16 *)item->value = (int16)menu_limit_float(value, item->minimum, item->maximum);
            break;
        case MENU_ITEM_FLOAT:
            value = *(float *)item->value + (float)direction * item->step;
            *(float *)item->value = menu_limit_float(value, item->minimum, item->maximum);
            break;
        default:
            break;
    }

    if (item->value == &topic)
    {
        topic_apply_parameters(topic);
    }
}

void topic_apply_parameters(uint8 selected_topic)
{
    const TopicParameters *parameters;

    if ((selected_topic < TOPIC_MIN) || (selected_topic > TOPIC_MAX))
    {
        return;
    }

    /*   ʻ н ֹ   ⣬  ֹ е       Ŀ  ʧ Զ ͣ         */
    if (run_flag && (selected_topic != applied_topic))
    {
        topic = applied_topic;
        return;
    }

    topic = selected_topic;
    applied_topic = selected_topic;
    parameters = &topic_parameters[topic - TOPIC_MIN];
    active_stop_mode = parameters->stop_mode;

    /* ÿ γɹ    ⶼ   㿪ʼ ж ͣ               þ   Ŀ  ״̬   */
    stop_match_ticks = 0U;
    path_b_distance_reached = 0U;
    last_stop_mode = active_stop_mode;
    last_stop_sample_tick = tick_100ms;

    /*      ·        ͬ     £        е     ʾ          λ á  */
    menu_path_index = (active_stop_mode == TOPIC_STOP_PATH_B_DISTANCE) ? 1U : 0U;

    if (!parameters->apply_run_parameters)
    {
        return;
    }

    speed = parameters->target_speed;
    motor_speed_accel_step_5ms = parameters->accel_step_5ms;
    turn_pid.Kp2 = parameters->turn_kp2;
    turn_pid.Kd = parameters->turn_kd;
    motion_stop_stationary_pulses_per_tick = parameters->stationary_pulses;

    if (active_stop_mode == TOPIC_STOP_PATH_A_TIME)
    {
        path_a_stop_ticks = parameters->path_a_ticks;
    }
    else if (active_stop_mode == TOPIC_STOP_PATH_B_DISTANCE)
    {
        path_b_stop_distance = parameters->path_b_distance;
    }

    /*         ת   PID   ʷ         Ŀ    Ӱ      Ŀ   */
    PID_reset_runtime(&turn_pid);
}

uint8 topic_start_is_allowed(void)
{
    if ((topic < TOPIC_MIN) || (topic > TOPIC_MAX))
    {
        return 0U;
    }

    return topic_parameters[topic - TOPIC_MIN].start_allowed;
}

TopicStopMode topic_get_stop_mode(void)
{
    return active_stop_mode;
}

void menu_init(void)
{
    uint8 index;

    topic_apply_parameters(TOPIC_MIN);
    menu_active = 0U;
    menu_editing = 0U;
    menu_dirty = 0U;
    menu_long_press_handled = 0U;
    menu_page = MENU_PAGE_ROOT;
    menu_cursor = 0U;
    for (index = 0U; index < MENU_PAGE_COUNT; index++)
    {
        menu_parent_cursor[index] = 0U;
    }
    for (index = 0U; index < KEY_NUMBER; index++)
    {
        menu_key_state[index] = KEY_RELEASE;
    }
    menu_enter_long_seen = 0U;
}

void menu_key_scan(void)
{
    uint8 index;
    key_state_enum state;

    key_scanner();
    for (index = 0U; index < KEY_NUMBER; index++)
    {
        state = key_get_state((key_index_enum)index);
        if (((state == KEY_SHORT_PRESS) ||
             ((index == MENU_KEY_ENTER) && (state == KEY_LONG_PRESS) &&
              !menu_enter_long_seen)) &&
            (menu_key_state[index] == KEY_RELEASE))
        {
            menu_key_state[index] = state;
        }

        if (index == MENU_KEY_ENTER)
        {
            if (state == KEY_LONG_PRESS)
            {
                menu_enter_long_seen = 1U;
            }
            else if (state == KEY_RELEASE)
            {
                menu_enter_long_seen = 0U;
                menu_long_press_handled = 0U;
            }
        }
    }
}

key_state_enum menu_key_get_state(key_index_enum key_n)
{
    return menu_key_state[key_n];
}

void menu_key_clear_state(key_index_enum key_n)
{
    menu_key_state[key_n] = KEY_RELEASE;
    key_clear_state(key_n);
}

void menu_key_clear_all_state(void)
{
    uint8 index;

    for (index = 0U; index < KEY_NUMBER; index++)
    {
        menu_key_state[index] = KEY_RELEASE;
    }
    key_clear_all_state();
}

uint8 menu_is_active(void)
{
    return menu_active;
}

uint8 menu_display_is_allowed(void)
{
    return run_flag == 0U;
}

void menu_exit(void)
{
    menu_active = 0U;
    menu_editing = 0U;
    menu_page = MENU_PAGE_ROOT;
    menu_cursor = 0U;
    menu_dirty = 0U;
    if (menu_display_is_allowed())
    {
        ips200_clear();
    }
}

void Menu_Run(void)
{
    const MenuItem *items;
    const MenuItem *item;
    uint8 count;

    if (!menu_display_is_allowed())
    {
        menu_exit();
        menu_key_clear_all_state();
        return;
    }

    if (!menu_active)
    {
        if ((KEY_LONG_PRESS == menu_key_get_state(MENU_KEY_ENTER)) && !menu_long_press_handled)
        {
            menu_active = 1U;
            menu_editing = 0U;
            menu_page = MENU_PAGE_ROOT;
            menu_cursor = 0U;
            menu_dirty = 1U;
            menu_long_press_handled = 1U;
            menu_key_clear_state(MENU_KEY_ENTER);
        }
        menu_render();
        return;
    }

    items = menu_get_items(menu_page, &count);
    if ((items == 0) || (count == 0U))
    {
        menu_exit();
        return;
    }

    if ((KEY_LONG_PRESS == menu_key_get_state(MENU_KEY_ENTER)) && !menu_long_press_handled)
    {
        menu_long_press_handled = 1U;
        menu_key_clear_state(MENU_KEY_ENTER);
        if (menu_page == MENU_PAGE_ROOT)
        {
            menu_exit();
        }
        else
        {
            menu_editing = 0U;
            menu_cursor = menu_parent_cursor[menu_page];
            menu_page = menu_get_parent(menu_page);
            menu_dirty = 1U;
        }
        menu_render();
        return;
    }

    item = &items[menu_cursor];
    if (menu_editing)
    {
        if (KEY_SHORT_PRESS == menu_key_get_state(MENU_KEY_UP))
        {
            menu_adjust_value(item, 1);
            menu_key_clear_state(MENU_KEY_UP);
            menu_dirty = 1U;
        }
        else if (KEY_SHORT_PRESS == menu_key_get_state(MENU_KEY_DOWN))
        {
            menu_adjust_value(item, -1);
            menu_key_clear_state(MENU_KEY_DOWN);
            menu_dirty = 1U;
        }
        else if (KEY_SHORT_PRESS == menu_key_get_state(MENU_KEY_ENTER))
        {
            menu_editing = 0U;
            menu_key_clear_state(MENU_KEY_ENTER);
            menu_dirty = 1U;
        }
        menu_render();
        return;
    }

    if (KEY_SHORT_PRESS == menu_key_get_state(MENU_KEY_UP))
    {
        menu_cursor = (menu_cursor == 0U) ? (uint8)(count - 1U) : (uint8)(menu_cursor - 1U);
        menu_key_clear_state(MENU_KEY_UP);
        menu_dirty = 1U;
    }
    else if (KEY_SHORT_PRESS == menu_key_get_state(MENU_KEY_DOWN))
    {
        menu_cursor++;
        if (menu_cursor >= count)
        {
            menu_cursor = 0U;
        }
        menu_key_clear_state(MENU_KEY_DOWN);
        menu_dirty = 1U;
    }
    else if (KEY_SHORT_PRESS == menu_key_get_state(MENU_KEY_ENTER))
    {
        menu_key_clear_state(MENU_KEY_ENTER);
        if (item->type == MENU_ITEM_GROUP)
        {
            menu_parent_cursor[item->child] = menu_cursor;
            menu_page = item->child;
            menu_cursor = 0U;
        }
        else
        {
            menu_editing = 1U;
        }
        menu_dirty = 1U;
    }

    menu_render();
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

    if (!last_run_flag || last_stop_mode != active_stop_mode)
    {
        stop_match_ticks = 0U;
        last_stop_sample_tick = tick_100ms;
        last_stop_mode = active_stop_mode;
        path_b_distance_reached = 0U;
    }
    last_run_flag = 1U;

    elapsed = lap_timer_get_elapsed();
    brake_lead_ticks = motor_get_brake_lead_ticks();

    switch (active_stop_mode)
    {
        case TOPIC_STOP_PATH_A_TIME:
            stop_condition = (elapsed + brake_lead_ticks >= path_a_stop_ticks) &&
                             (ctrl_err <= 5U);
            break;
        case TOPIC_STOP_PATH_B_DISTANCE:
            if (encoder_odometer >= path_b_stop_distance)
            {
                path_b_distance_reached = 1U;
                if (lap_timer_is_running())
                {
                    lap_timer_stop();
                }
            }
            stop_condition = path_b_distance_reached && (ctrl_err <= 5U);
            break;
        case TOPIC_STOP_NONE:
            stop_condition = 0U;
            break;
        default:
            active_stop_mode = TOPIC_STOP_NONE;
            last_stop_mode = TOPIC_STOP_NONE;
            stop_match_ticks = 0U;
            break;
    }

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
