#include "zf_common_headfile.h"

static void motor_control_timer_callback(uint32 state, void *ptr)
{
    (void)state;
    (void)ptr;
    menu_key_scan();
    control();
}

static void debug_display_render(void)
{
    ips200_show_string(0U, 16U * 4U, "topic:");
    ips200_show_uint(48U, 16U * 4U, topic, 1U);
    ips200_show_string(0U, 16U * 5U, "encoder:");
    ips200_show_int(60U, 16U * 5U, speed_l, 3U);
    ips200_show_int(120U, 16U * 5U, speed_r, 3U);

    ips200_show_string(0U, 16U * 6U, "odo:");
    ips200_show_uint(40U, 16U * 6U, encoder_odometer, 6U);
    ips200_show_string(0U, 16U * 3U, "err:");
    ips200_show_int(60U, 16U * 3U, ctrl_err, 2U);

    lap_timer_show(0U, 16U * 13U);
}

int main(void)
{
    LongitudinalAccel longitudinal_accel;
    LongitudinalAccel lateral_accel;
    uint16 last_accel_sequence = 0U;
    float accel_x;
    uint8 display_was_suppressed = 0U;

    clock_init(SYSTEM_CLOCK_80M);
    debug_init();
    system_delay_ms(300);

    ips200_set_dir(IPS200_PORTAIT);
    ips200_set_color(RGB565_BLACK, RGB565_WHITE);
    ips200_init(IPS200_TYPE_SPI);
    key_init(5);
    PID_init();
    motor_init();
    encoder_init();
    tracking16_init();
    jy61p_init();
    lap_timer_init();
    menu_init();
    step_init();
    vision_uart_init();
    longitudinal_accel_init(&longitudinal_accel);
    longitudinal_accel_init(&lateral_accel);
    pit_ms_init(PIT_TIM_G6, 5U, motor_control_timer_callback, NULL);

    while (1)
    {
        Gyro_data = JY61P_GetGyroData();
        Angle_data = JY61P_GetAngleData();
        if (JY61P_GetNewAccelX(&last_accel_sequence, &accel_x))
        {
            Acc_data = JY61P_GetAccelData();
            longitudinal_accel_update(&longitudinal_accel, accel_x);
            longitudinal_accel_update(&lateral_accel, Acc_data.y);
        }

        stepper_set_inertial_feedback(longitudinal_accel_get_g(&longitudinal_accel),
                                      longitudinal_accel_get_g(&lateral_accel),
                                      Gyro_data.z);
        stepper_position_control();
        lap_timer_update();

        if (KEY_SHORT_PRESS == menu_key_get_state(KEY_1))
        {
            if (topic_start_is_allowed())
            {
                if (!run_flag)
                {
                    motor_start();
                    encoder_reset_odometer();
                    lap_timer_init();
                    menu_exit();
                    debug_display_render();
                    run_flag = 1U;
                }
                menu_key_clear_all_state();
            }
            else
            {
                /* 题目 1、3 按下按键一只清除按键事件，不发车也不退出菜单。 */
                menu_key_clear_state(KEY_1);
            }
        }
        else
        {
            Menu_Run();
        }

        if (menu_display_is_allowed())
        {
            if (display_was_suppressed)
            {
                ips200_clear();
                display_was_suppressed = 0U;
            }
        }
        else
        {
            display_was_suppressed = 1U;
        }

        tracking_read_all();
        calculate_error();
        ctrl_err = err;
        road_select();
        if (motor_stop_completed())
        {
            run_flag = 0U;
            if (display_was_suppressed)
            {
                ips200_clear();
                display_was_suppressed = 0U;
            }
        }

        if (menu_display_is_allowed() && !menu_is_active())
        {
            debug_display_render();
        }
    }
}
