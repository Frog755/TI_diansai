#include "zf_common_headfile.h"




// **************************** 代码区域 ****************************



int main(void)
{
  LongitudinalAccel longitudinal_accel;
  LongitudinalAccel lateral_accel;
  uint16 last_accel_sequence = 0U;
  float accel_x;
  clock_init(SYSTEM_CLOCK_80M);  	// 不可删除
  debug_init();                   // 调试端口初始化

  system_delay_ms(300);           //等待主板其他外设上电完成

	//初始化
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
	vision_uart_init(); //与x5通信
	longitudinal_accel_init(&longitudinal_accel);
	longitudinal_accel_init(&lateral_accel);
//	uart_init(UART_0, 115200, UART0_TX_A0, UART0_RX_A1); //调试
	
  while(1)
  {
		Gyro_data = JY61P_GetGyroData();
		Angle_data = JY61P_GetAngleData();
		/* 仅处理新加速度帧，避免主循环重复滤波同一份 IMU 数据。 */
		if(JY61P_GetNewAccelX(&last_accel_sequence, &accel_x))
		{
			Acc_data = JY61P_GetAccelData();
			longitudinal_accel_update(&longitudinal_accel, accel_x);
			longitudinal_accel_update(&lateral_accel, Acc_data.y);
		}
		/* 角速度每轮刷新，保证进出弯门控不等待下一帧加速度。 */
		stepper_set_inertial_feedback(longitudinal_accel_get_g(&longitudinal_accel),
		                              longitudinal_accel_get_g(&lateral_accel),
		                              Gyro_data.z);
		stepper_position_control();
		lap_timer_update();
		
		
		//按键
		key_scanner();
		Menu_Run();
		// KEY_1: 启停循迹
		if(KEY_SHORT_PRESS == key_get_state(KEY_1))
		{
			system_delay_ms(500);
			if(run_flag)
			{
				motor_request_stop();
			}
			else
			{
				motor_start();
				run_flag = 1U;
				encoder_reset_odometer();
			}
			key_clear_all_state();
		}
		//光电管获取误差
		tracking_read_all(); 
		calculate_error();
		ctrl_err = err;
		
		
		//控制停车
		road_select();
		
		
		//控制
		control();
		if(motor_stop_completed())
		{
			run_flag = 0U;
		}
		// 屏幕诊断信息。
			ips200_show_string(0, 16*5, "encoder:");
			ips200_show_int(60, 16*5, speed_l, 3);
			ips200_show_int(120, 16*5, speed_r, 3);

			ips200_show_string(0, 16*6, "odo:");
			ips200_show_uint(40, 16*6, encoder_odometer, 6);

			ips200_show_string(0, 16*3, "err:");
			ips200_show_int(60, 16*3, ctrl_err, 2);

			ips200_show_string(0, 16*7, "yaw:");
			ips200_show_float(60, 16*7, Angle_data.yaw, 3, 2);
			ips200_show_string(0, 16*8, "accX:");
			ips200_show_float(60, 16*8, Acc_data.x, 3, 2);
			ips200_show_string(0, 16*9, "accY:");
			ips200_show_float(60, 16*9, Acc_data.y, 3, 2);
			ips200_show_string(0, 16*10, "accZ:");
			ips200_show_float(60, 16*10, Acc_data.z, 3, 2);

			lap_timer_show(0, 16*11);



  }
}




// **************************** 代码区域 ****************************
