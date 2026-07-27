/*
 * jy61p.c - JY61P IMU I2C 驱动
 *
 * 基于 servo_xiaoche 项目的 UART 版本改写为软件 I2C 通讯
 * 使用逐飞 soft_iic 驱动，主循环轮询读取
 */

#include "jy61p.h"
#include "string.h"

/* -------- 内部变量 -------- */
static soft_iic_info_struct jy61p_iic;

static JY61P_Analysis_Struct stcAcc;
static JY61P_Analysis_Struct stcGyro;
static JY61P_Analysis_Struct stcAngle;

JY61P_Angle_Struct Angle_data;
JY61P_Struct Gyro_data;
uint8 jy61p_valid = 0;                             // 1=数据有效 0=读取失败

/* -------- 内部函数 -------- */

// 从JY61P读取8字节原始数据(对应一个数据类型)
// 返回 1=读取成功 0=数据异常(全0或全FF)
static uint8 jy61p_read_raw(uint8 reg, JY61P_Analysis_Struct *dst)
{
    uint8 buf[8];
    soft_iic_read_8bit_registers(&jy61p_iic, reg, buf, 8);

    // 检查数据是否全0或全FF（通信失败的典型特征）
    uint8 all_zero = 1, all_ff = 1;
    for (int i = 0; i < 8; i++) {
        if (buf[i] != 0x00) all_zero = 0;
        if (buf[i] != 0xFF) all_ff  = 0;
    }
    if (all_zero || all_ff) return 0;

    memcpy(dst, buf, 8);
    return 1;
}

/* -------- 公共函数 -------- */

// I2C 总线扫描 - 在屏幕上显示所有应答的器件地址
// 调试用：找到实际地址后修改 jy61p.h 中的 JY61P_I2C_ADDR
void jy61p_scan(void)
{
    uint8 found = 0;
    for (uint8 addr = 0x08; addr < 0x78; addr++) {
        soft_iic_info_struct probe;
        soft_iic_init(&probe, addr, 100, JY61P_SCL_PIN, JY61P_SDA_PIN);
        soft_iic_start(&probe);
        uint8 ack = soft_iic_send_data(&probe, addr << 1);  // 1=ACK 0=NACK
        soft_iic_stop(&probe);
        if (ack) {
            ips200_show_string(0, 16 * (3 + found), "found addr:");
            ips200_show_uint(100, 16 * (3 + found), addr, 3);
            found++;
        }
    }
    if (found == 0) {
        ips200_show_string(0, 16 * 3, "NO I2C device!");
    }
}

void jy61p_init(void)
{
    soft_iic_init(&jy61p_iic, JY61P_I2C_ADDR, JY61P_I2C_DELAY, JY61P_SCL_PIN, JY61P_SDA_PIN);
}

// 主循环中调用，更新全部数据
// JY61P 内部刷新率 100Hz(10ms)，读取间隔需 > 10ms
void jy61p_update(void)
{
    static uint8 skip = 0;
    if (++skip < 3) return;     // 主循环含IPS200显示(~5ms)，跳3次≈15-20ms
    skip = 0;

    // 读取失败则丢弃本次数据，保留上次有效值，不阻塞PID循环
    if (!jy61p_read_raw(JY61P_REG_ANGLE, &stcAngle)) { jy61p_valid = 0; return; }
    if (!jy61p_read_raw(JY61P_REG_GYRO,  &stcGyro))  { jy61p_valid = 0; return; }
    if (!jy61p_read_raw(JY61P_REG_ACCEL, &stcAcc))    { jy61p_valid = 0; return; }
    jy61p_valid = 1;
}

// 重置yaw零点 (I2C写解锁+角度寄存器)
void jy61p_reset_yaw(void)
{
    // 解锁
    soft_iic_write_8bit_register(&jy61p_iic, JY61P_REG_UNLOCK, JY61P_UNLOCK_KEY);
    // 写角度寄存器触发归零
    soft_iic_write_8bit_register(&jy61p_iic, JY61P_REG_SAVE, JY61P_SAVE_KEY);
}

/*  获取加速度数据 (整定量程±16g) */
JY61P_Struct JY61P_GetAccelData(void)
{
    JY61P_Struct acc;
    acc.x = (float)stcAcc.dat[0] / 32768 * 16;
    acc.y = (float)stcAcc.dat[1] / 32768 * 16;
    acc.z = (float)stcAcc.dat[2] / 32768 * 16;
    return acc;
}

/*  获取角速度数据 (整定量程±2000dps) */
JY61P_Struct JY61P_GetGyroData(void)
{
    JY61P_Struct gyro;
    gyro.x = (float)stcGyro.dat[0] / 32768 * 2000;
    gyro.y = (float)stcGyro.dat[1] / 32768 * 2000;
    gyro.z = (float)stcGyro.dat[2] / 32768 * 2000;
    return gyro;
}

/*  获取角度数据 (±180°) */
JY61P_Angle_Struct JY61P_GetAngleData(void)
{
    JY61P_Angle_Struct angle;
    angle.pitch = (float)stcAngle.dat[0] / 32768 * 180;
    angle.roll  = (float)stcAngle.dat[1] / 32768 * 180;
    angle.yaw   = (float)stcAngle.dat[2] / 32768 * 180;
    return angle;
}
