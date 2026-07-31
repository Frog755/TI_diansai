#include "zf_common_headfile.h"
#include "longitudinal_accel.h"



// **************************** 代码区域 ****************************



int main(void)
{
  LongitudinalAccel longitudinal_accel;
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
//	uart_init(UART_0, 115200, UART0_TX_A0, UART0_RX_A1); //调试
	
//	step_move(-300,50);
//	system_delay_ms(2000);
	
  while(1)
  {
//		step_move(-500,50);
		//陀螺仪
		Gyro_data = JY61P_GetGyroData();
		Angle_data = JY61P_GetAngleData();
		if(JY61P_GetNewAccelX(&last_accel_sequence, &accel_x))
		{
			Acc_data = JY61P_GetAccelData();
			longitudinal_accel_update(&longitudinal_accel, accel_x);
		}
		stepper_set_longitudinal_accel(longitudinal_accel_get_g(&longitudinal_accel));
		stepper_position_control();
		
		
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
				lap_timer_start();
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
			lap_timer_stop();
		}
//		if(angle_flag == 1) servo_proc();

		//屏幕显示	
		ips200_show_string(0, 16*5, "encoder:");
		ips200_show_int(60, 16*5, speed_l, 3);
		ips200_show_int(120, 16*5, speed_r, 3);
		
		ips200_show_string(0, 16*3, "err:");
		ips200_show_int(60, 16*3, ctrl_err, 2);
		
		ips200_show_string(0, 16*7, "yaw:");
		ips200_show_float(60, 16*7, Angle_data.yaw, 3, 2);
		ips200_show_float(60, 16*8, Gyro_data.z, 3, 2);
		
		ips200_show_float(120, 16*8,Acc_data.x, 3, 2);
		ips200_show_float(120, 16*9,Acc_data.y, 3, 2);
		ips200_show_float(120, 16*10,Acc_data.z, 3, 2);

		// 计时显示pdate();
		lap_timer_update();
		lap_timer_show(0, 16*10);



  }
}




// **************************** 代码区域 ****************************
