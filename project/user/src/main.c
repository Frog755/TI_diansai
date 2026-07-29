/*********************************************************************************************************************
* MSPM0G3507 Opensource Library 即（MSPM0G3507 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
* 
* 本文件是 MSPM0G3507 开源库的一部分
* 
* MSPM0G3507 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
* 
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
* 
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
* 
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
* 
* 文件名称          mian
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          MDK 5.37
* 适用平台          MSPM0G3507
* 店铺链接          https://seekfree.taobao.com/
* 
* 修改记录
* 日期              作者                备注
* 2025-06-1        SeekFree            first version
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "ins.h"
#include "bluetooth.h"

// 打开新的工程或者工程移动了位置务必执行以下操作
// 第一步 关闭上面所有打开的文件
// 第二步 project->clean  等待下方进度条走完

// *************************** 例程硬件连接说明 ***************************
// 使用 MSPM0G3507 核心板直接接线进行测试
//      模块管脚            单片机管脚
//      MOTOR1_DIR          B13
//      MOTOR1_PWM          B12
//      GND                 GND   
//      MOTOR2_DIR          B9
//      MOTOR2_PWM          B8
//      GND                 GND   
//      接线端子 +          电池正极
//      接线端子 -          电池负极
// 
// 使用 MSPM0G3507 学习主板进行测试
//      将模块的电源接线端子与主板的驱动供电端子连接
//      将模块的信号接口使用配套灰排线与主板电机信号接口连接 请注意接线方向 不确定方向就是用万用表确认一下 引脚参考上方核心板连接
//      将主板与供电电池正确连接


// *************************** 例程测试说明 ***************************
// 1.核心板烧录完成本例程 主板电池供电
// 
// 2.如果接了电机 可以看到电机周期正反转
// 
// 3.如果没有接电机 使用万用表可以在驱动电机输出端子上测量到输出电压变化
// 
// 如果发现现象与说明严重不符 请参照本文件最下方 例程常见问题说明 进行排查



// **************************** 代码区域 ****************************

// ========== 蓝牙收到从机消息的回调 ==========
// 在这里根据 msg->cmd 和 msg->data 处理从机发来的消息
static int16 slave_yaw_x10 = 0;        // 从机航向角 (单位0.1°)
static uint8 slave_yaw_alert = 0;      // 从机航向角报警标志

static void bt_rx_handler(const bt_msg_t *msg)
{
    switch(msg->cmd)
    {
        case 0x02:  // 从机航向角报警: data[0]=yaw高字节, data[1]=yaw低字节 (int16, 单位0.1°)
            if(msg->len >= 2)
            {
                slave_yaw_x10 = (int16)((msg->data[0] << 8) | msg->data[1]);
                slave_yaw_alert = 1;

                // 示例: 收到报警后减速 (你可自由修改响应动作)
                // set_motor_pwm(1000, 1000);

                ips200_show_string(0, 16*9, "SLAVE YAW ALERT!");
            }
            break;

        default:
            break;
    }
}

int main(void)
{
  clock_init(SYSTEM_CLOCK_80M);  	// 不可删除
  debug_init();                   // 调试端口初始化

  system_delay_ms(300);           //等待主板其他外设上电完成

  // 计时器
  uint16 start_tick = 0U;
  uint8  timing = 0U;           // 0=未计时, 1=计时中
  uint16 final_elapsed = 0U;    // 停止时锁存最终时间
	
	
	//初始化
	ips200_set_dir(IPS200_PORTAIT);
	ips200_set_color(RGB565_BLACK, RGB565_WHITE);
	ips200_init(IPS200_TYPE_SPI);	
//	//电磁铁
////	gpio_init(B8, GPO, 1, GPO_PUSH_PULL);
	
	key_init(5);
	PID_init();
	motor_init();
	encoder_init();
	tracking16_init();
	jy61p_init();

//	// 蓝牙初始化
//	bt_init();
//	bt_register_handler(bt_rx_handler);

//  interrupt_global_enable(0);

//  set_motor_pwm(5000,5000);
	
  while(1)
  {
		
		
		Gyro_data = JY61P_GetGyroData();
		Angle_data = JY61P_GetAngleData();
		
		key_scanner();
		// KEY_1: 启停循迹
		if(KEY_SHORT_PRESS == key_get_state(KEY_1))
		{
			system_delay_ms(500);
			run_flag = !run_flag;
			if(run_flag)
			{
				start_tick = tick_100ms;
				timing = 1U;
			}
			else if(timing)
			{
				final_elapsed = tick_100ms - start_tick;
				timing = 0U;
			}
			key_clear_all_state();
		}

		tracking_read_all(); 
		calculate_error();
		ctrl_err = err;
		
		control();

//		// ========== 蓝牙: 误差超过阈值时发送指令给从机 ==========
//		// 示例: |err| > 5 时发送 cmd=0x01, data[0]=误差绝对值
//		{
//			static uint16 bt_tx_count = 0;              // 发送计数 (调试用)
//			int16 abs_err = ctrl_err > 0 ? ctrl_err : -ctrl_err;
//			if(abs_err > 5)
//			{
//				uint8 err_val = (uint8)abs_err;
//				bt_send_data(0x01, &err_val, 1);
//				bt_tx_count++;
//				printf("[TX] cmd=0x01 err=%d\r\n", err_val);
//			}
//			ips200_show_string(0, 16*8, "bt_tx:");
//			ips200_show_uint(48, 16*8, bt_tx_count, 5);
//		} 

//		// 蓝牙接收轮询 (必须在主循环中调用)
//		bt_update();

		//电机
		ips200_show_string(0, 16*5, "encoder:");
		ips200_show_int(60, 16*5, speed_l, 3);
		ips200_show_int(120, 16*5, speed_r, 3);
		
		ips200_show_string(0, 16*3, "err:");
		ips200_show_int(60, 16*3, ctrl_err, 2);
		
		ips200_show_string(0, 16*7, "yaw:");
		ips200_show_float(60, 16*7, Angle_data.yaw, 3, 2);
		ips200_show_float(60, 16*8, Gyro_data.z, 3, 2);

		// 计时显示 (1位小数, 单位秒)
		{
			uint16 elapsed = timing ? (tick_100ms - start_tick) : final_elapsed;
			uint16 sec = elapsed / 10;
			uint16 frac = elapsed % 10;
			char tbuf[16];
			sprintf(tbuf, "%u.%01u s", sec, frac);
			ips200_show_string(0, 16*10, "time:");
			ips200_show_string(48, 16*10, tbuf);
		}


//		// 从机航向角显示
//		if(slave_yaw_alert)
//		{
//			ips200_show_string(0, 16*8, "s_yaw:");
//			ips200_show_float(48, 16*8, (float)slave_yaw_x10 / 10.0f, 3, 1);
//		}

  }
}




// **************************** 代码区域 ****************************

// *************************** 例程常见问题说明 ***************************
// 遇到问题时请按照以下问题检查列表检查
// 
// 问题1：电机不转或者模块输出电压无变化
//      如果使用主板测试，主板必须要用电池供电
//      检查模块是否正确连接供电 必须使用电源线供电 不能使用杜邦线
//      查看程序是否正常烧录，是否下载报错，确认正常按下复位按键
//      万用表测量对应 PWM 引脚电压是否变化，如果不变化证明程序未运行，或者引脚损坏，或者接触不良 联系技术客服


