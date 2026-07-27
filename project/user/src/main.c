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

// ========== 蓝牙通信调试 ==========
static volatile uint16 bt_rx_count = 0;         // 收到帧计数, 用于判断蓝牙是否通了

// ========== 蓝牙控制标志 ==========
// bt_motor_on=1 时, control() 不覆盖电机; bt_motor_on=0 时恢复正常循迹
static volatile uint8 bt_motor_on = 0;
static volatile uint8 bt_motor_pwm = 0;         // 蓝牙指定的 PWM

// ========== 蓝牙收到主机消息的回调 ==========
static void bt_rx_handler(const bt_msg_t *msg)
{
    bt_rx_count++;                              // 只要收到帧就+1, 用于调试
    printf("[RX] cmd=0x%02X len=%d\r\n", msg->cmd, msg->len);

    switch(msg->cmd)
    {
        case 0x01:  // 主机误差过大, 驱动电机响应
            bt_motor_on = 1;
            bt_motor_pwm = (msg->len >= 1) ? msg->data[0] : 100;
            // 映射: 收到的误差值 -> PWM (简单线性, 最大5000)
            {
                uint16 pwm = (uint16)bt_motor_pwm * 40;
                if(pwm > 5000) pwm = 5000;
                if(pwm < 1500) pwm = 1500;      // 最低启动 PWM
                set_motor_pwm(pwm, pwm);
            }
            break;

        case 0x02:  // 停止
            bt_motor_on = 0;
            set_motor_pwm(0, 0);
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
	
	
	//初始化
	ips200_set_dir(IPS200_PORTAIT);
	ips200_set_color(RGB565_BLACK, RGB565_WHITE);
	ips200_init(IPS200_TYPE_SPI);	
	key_init(5);
	motor_init();
	servo_init();
	PID_init(); 
	jy61p_init();
	ins_init();
	tracking16_init();

	//方向编码器初始化
	encoder_init();

	// 蓝牙初始化
	bt_init();
	bt_register_handler(bt_rx_handler);

  interrupt_global_enable(0);
	
	
    
  while(1)
  {
		//电机，舵机测试
//		set_motor_pwm(2000, 2000);
//		
//		set_servo_pwm(75);
//		system_delay_ms(500);
//		set_servo_pwm(105);
//		system_delay_ms(500);
		
		//按键
		key_scanner();
		// KEY_1: 启停循迹
		if(KEY_SHORT_PRESS == key_get_state(KEY_1))
		{
			system_delay_ms(500);
			run_flag = !run_flag;
			key_clear_all_state();
		}
		// KEY_2: 开始/停止记录
		if(KEY_SHORT_PRESS == key_get_state(KEY_2))
		{
			if (!ins.record_mode && !ins.record_stop) {
				ins_init();           // 清空旧数据
				ins.record_mode = 1;  // 开始记录
			} else {
				ins.record_stop = 1;  // 停止记录
			}
			key_clear_all_state();
		}
		// KEY_3: 启动回放
		if(KEY_SHORT_PRESS == key_get_state(KEY_3))
		{
			if (ins.point_cnt > 0) {
				ins.replay_mode = 1;
				ins.replay_index = 0;
				ins.replay_encoder = 0;
			}
			key_clear_all_state();
		}

		//传感器数据
		Gyro_data = JY61P_GetGyroData();
		Angle_data = JY61P_GetAngleData();
		ins_track();

		// 蓝牙接收轮询 (放在控制之前, 保证收到的指令立即生效)
		bt_update();

		//控制 (蓝牙接管时跳过循迹控制, 避免覆盖蓝牙设的电机值)
		if(bt_motor_on)
		{
			// 蓝牙控制中, 不调用 control(), 保持回调里设的电机值
		}
		else if (ins.replay_mode) {
			control_replay();       // 回放：航向角跟踪
		} else {
			//读取光电管ADC值
			tracking_read_all();

			//自定义灵敏度
      tracking_value[0] = linear_map(tracking_value[0], 17, 87, 13);
      tracking_value[3] = linear_map(tracking_value[3], 36, 86, 14);
      tracking_value[12] = linear_map(tracking_value[12], 22, 87, 13);
      tracking_value[13] = linear_map(tracking_value[13], 17, 87, 13);

			calculate_error();
			ctrl_err = err;
			control();              // 正常循迹
		}

		// ========== 蓝牙: 从机主动发消息给主机 ==========
		// 示例: 航向角偏移超过 ±45° 时, 发 cmd=0x02 + 当前 yaw (int16, 单位0.1°)
		// 你可以自由修改触发条件和发送内容
		{
			static uint8 yaw_alert_sent = 0;        // 防止重复发送
			float yaw = Angle_data.yaw;
			if(yaw > 45.0f || yaw < -45.0f)
			{
				if(!yaw_alert_sent)
				{
					int16 yaw_x10 = (int16)(yaw * 10);
					uint8 buf[2];
					buf[0] = (uint8)(yaw_x10 >> 8);    // 高字节
					buf[1] = (uint8)(yaw_x10 & 0xFF);  // 低字节
					bt_send_data(0x02, buf, 2);
					yaw_alert_sent = 1;
				}
			}
			else
			{
				yaw_alert_sent = 0;                     // 回到正常范围后允许再次发送
			}
		}

		//显示
		ips200_show_string(0, 16*3, "mode:");
		ips200_show_string(40, 16*3, ins.record_mode ? "REC " : (ins.replay_mode ? "PLAY" : "IDLE"));

		ips200_show_string(0, 16*4, "pts:");
		ips200_show_int(40, 16*4, ins.point_cnt, 5);

		ips200_show_string(0, 16*5, "err:");
		ips200_show_float(40, 16*5, ctrl_err, 1, 1);
		
		ips200_show_string(100, 16*5, "encoder:");
		ips200_show_int(100, 16*6, encoder_l, 3);
		ips200_show_int(150, 16*6, encoder_r, 3);

		ips200_show_string(0, 16*6, "yaw:");
		ips200_show_float(40, 16*6, Angle_data.yaw, 3, 2);

		ips200_show_string(0, 16*7, "tgt:");
		ips200_show_float(40, 16*7, ins.target_yaw, 3, 2);

		// 蓝牙状态调试
		ips200_show_string(0, 16*8, "bt:");
		ips200_show_uint(24, 16*8, bt_rx_count, 5);
		ips200_show_string(80, 16*8, bt_motor_on ? "M-ON " : "M-OFF");
//    ips200_show_float(60, 16*8,   Angle_data.pitch,  3, 2);
//    ips200_show_float(120, 16*8,   Angle_data.roll,   3, 2);
//		ips200_show_float(0, 16*10,    Gyro_data.x,   3, 2);
//    ips200_show_float(60, 16*10,   Gyro_data.y,  3, 2);
//    ips200_show_float(120, 16*10,   Gyro_data.z,   3, 2);

//		for(uint8 i = 0; i < TRACK_CHANNEL_NUM; i++)
//		{
//      ips200_show_uint((i % 8) * 30, (i / 8) * 16, tracking_value[i], 3);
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


