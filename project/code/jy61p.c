#include "jy61p.h"
//#include "allusart.h"
#include "string.h"

/* 定义变量用于接收数据 */
static JY61P_Analysis_Struct stcAcc;
static JY61P_Analysis_Struct stcGyro;
static JY61P_Analysis_Struct stcAngle;
static int16 pitch_zero_raw;
static uint8 pitch_zero_ready;
static int16 pitch_cal_reference_raw;
static int16 pitch_cal_min_delta;
static int16 pitch_cal_max_delta;
static int32 pitch_cal_sum_delta;
static uint8 pitch_cal_count;

#define JY61P_PITCH_CALIBRATION_SAMPLES    50
#define JY61P_PITCH_CALIBRATION_RANGE_RAW  182

uint8 r_data=0;

/* 用于解析JY61P的数据 放到串口中断中调用 串口每收到一个数据 调用一次该函数 */
void JY61P_AnalysisData(unsigned char ucData)
{
    static unsigned char ucRxBuffer[256];
    static unsigned char ucRxCnt = 0;

    ucRxBuffer[ucRxCnt ++] = ucData;        /* 将收到的数据存入缓冲区中 */
	
    if (ucRxBuffer[0] != JY61P_FRAME_HEAD) {/* 数据帧头错误直接退出 */
        ucRxCnt = 0;
        return;
    }

    if (ucRxCnt < 11) return; /* 数据不满11个 则返回 */
    else {
        /* 判断数据类型，然后将其拷贝到对应的结构体中 */
        switch(ucRxBuffer[1]) {
            /* memcpy 内存拷贝函数 将接收缓冲区的字符拷贝到数据结构体 实现数据解析 */
            case JY61P_ACCEL_DATA_TYPE:
                memcpy(&stcAcc, &ucRxBuffer[2], 8);
                accel_data_sequence++;
                break;
            case JY61P_GYRO_DATA_TYPE:  memcpy(&stcGyro,  &ucRxBuffer[2], 8); break;
            case JY61P_ANGLE_DATA_TYPE:
                memcpy(&stcAngle, &ucRxBuffer[2], 8);
                if (!pitch_zero_ready)
                {
                    int32 pitch_delta_raw;

                    if (0 == pitch_cal_count)
                    {
                        pitch_cal_reference_raw = stcAngle.dat[0];
                        pitch_cal_min_delta = 0;
                        pitch_cal_max_delta = 0;
                        pitch_cal_sum_delta = 0;
                        pitch_cal_count = 1;
                    }
                    else
                    {
                        pitch_delta_raw = (int32)stcAngle.dat[0] - pitch_cal_reference_raw;
                        if (pitch_delta_raw > 32767)
                        {
                            pitch_delta_raw -= 65536;
                        }
                        else if (pitch_delta_raw < -32768)
                        {
                            pitch_delta_raw += 65536;
                        }

                        pitch_cal_sum_delta += pitch_delta_raw;
                        if (pitch_delta_raw < pitch_cal_min_delta)
                        {
                            pitch_cal_min_delta = pitch_delta_raw;
                        }
                        if (pitch_delta_raw > pitch_cal_max_delta)
                        {
                            pitch_cal_max_delta = pitch_delta_raw;
                        }
                        pitch_cal_count++;

                        if (pitch_cal_count >= JY61P_PITCH_CALIBRATION_SAMPLES)
                        {
                            if ((pitch_cal_max_delta - pitch_cal_min_delta) <= JY61P_PITCH_CALIBRATION_RANGE_RAW)
                            {
                                pitch_delta_raw = pitch_cal_reference_raw + pitch_cal_sum_delta / pitch_cal_count;
                                if (pitch_delta_raw > 32767)
                                {
                                    pitch_delta_raw -= 65536;
                                }
                                else if (pitch_delta_raw < -32768)
                                {
                                    pitch_delta_raw += 65536;
                                }
                                pitch_zero_raw = (int16)pitch_delta_raw;
                                pitch_zero_ready = 1;
                            }
                            else
                            {
                                pitch_cal_count = 0;
                            }
                        }
                    }
                }
                break;

        }
        ucRxCnt = 0;/* 清空缓存区 */
    }
}

/*  获取JY61P返回的加速度数据(上位机整定量程为±16g)
    加速度计量程为:±2g  转换为重力加速度 加速度计数据需要除以16384 转化为g(m/s^2)
    加速度计量程为:±4g  转换为重力加速度 加速度计数据需要除以8192  转化为g(m/s^2)
    加速度计量程为:±8g  转换为重力加速度 加速度计数据需要除以4096  转化为g(m/s^2)
    加速度计量程为:±16g 转换为重力加速度 加速度计数据需要除以2048  转化为g(m/s^2)
*/
JY61P_Struct JY61P_GetAccelData(void)
{
    JY61P_Struct acc;
    acc.x = (float)stcAcc.dat[0] / 32768 * 16;
    acc.y = (float)stcAcc.dat[1] / 32768 * 16;
    acc.z = (float)stcAcc.dat[2] / 32768 * 16;
    return acc;
}

uint8 JY61P_GetNewAccelX(uint16 *last_sequence, float *accel_x)
{
    uint16 sequence;
    uint32 primask;

    primask = interrupt_global_disable();
    sequence = accel_data_sequence;
    if(sequence == *last_sequence)
    {
        interrupt_global_enable(primask);
        return 0U;
    }

    *accel_x = (float)stcAcc.dat[0] / 32768 * 16;
    *last_sequence = sequence;
    interrupt_global_enable(primask);
    return 1U;
}

/*  获取JY61P返回的角速度数据(上位机整定量程为±2000dps)
    陀螺仪量程为:±250 dps 转换为弧度值 陀螺仪数据需要除以131.072 转化为°/s
    陀螺仪量程为:±500 dps 转换为弧度值 陀螺仪数据需要除以65.536  转化为°/s
    陀螺仪量程为:±1000dps 转换为弧度值 陀螺仪数据需要除以32.768  转化为°/s
    陀螺仪量程为:±2000dps 转换为弧度值 陀螺仪数据需要除以16.384  转化为°/s
*/
JY61P_Struct JY61P_GetGyroData(void)
{
    static JY61P_Struct gyro = {0};
    gyro.x = (float)stcGyro.dat[0] / 32768 * 2000;
    gyro.y = (float)stcGyro.dat[1] / 32768 * 2000;
    gyro.z = (float)stcGyro.dat[2] / 32768 * 2000;
    return gyro;
}

/*  获取JY61P返回的角度数据
    注意： 按照正面朝上放置JY61P 左转为角度自加 右转为角度自减
*/
JY61P_Angle_Struct JY61P_GetAngleData(void)
{
    JY61P_Angle_Struct angle;
    float pitch_delta;

    if (pitch_zero_ready)
    {
        pitch_delta = ((float)stcAngle.dat[0] - (float)pitch_zero_raw) / 32768 * 180;
        if (pitch_delta > 180.0f)
        {
            pitch_delta -= 360.0f;
        }
        else if (pitch_delta < -180.0f)
        {
            pitch_delta += 360.0f;
        }
        angle.pitch = -pitch_delta;
    }
    else
    {
        angle.pitch = 0.0f;
    }
		
		angle.pitch += 90;

    angle.roll  = (float)stcAngle.dat[1] / 32768 * 180;
    angle.yaw   = (float)stcAngle.dat[2] / 32768 * 180;

    /* 将yaw角度值转换为360°范围 */
//    if(angle.yaw < 0)   angle.yaw += 360;
//    if(angle.yaw > 360) angle.yaw -= 360;

    return angle;
}

JY61P_Angle_Struct Angle_data;
JY61P_Struct Gyro_data;
JY61P_Struct Acc_data;
volatile uint16 accel_data_sequence = 0U;


void jy61p_uart_callback(uint32 event, void *ptr)
  {
		
      uint8 dat;
      while(uart_query_byte(UART_2, &dat) == ZF_TRUE) 
      {
          JY61P_AnalysisData(dat);
      }
			 
  }


 void jy61p_init(void)
 {
      pitch_zero_raw = 0;
      pitch_zero_ready = 0;
      pitch_cal_reference_raw = 0;
      pitch_cal_min_delta = 0;
      pitch_cal_max_delta = 0;
      pitch_cal_sum_delta = 0;
      pitch_cal_count = 0;
      accel_data_sequence = 0U;
      uart_init(UART_2, 9600, UART2_TX_B15, UART2_RX_B16);
      uart_set_callback(UART_2, jy61p_uart_callback, NULL);
      uart_set_interrupt_config(UART_2, UART_INTERRUPT_CONFIG_RX_ENABLE);
 }
 
