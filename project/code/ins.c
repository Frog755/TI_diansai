#include "ins.h"
#include "jy61p.h"
#include "encoder.h"

INS_TypeDef ins;

void ins_init(void)
{
    memset(&ins, 0, sizeof(ins));
}

// JY61P 重置 yaw 零点（发送串口命令 0xFF 0xAA 0x52）
void ins_reset_yaw(void)
{
    uint8 cmd[3] = {0xFF, 0xAA, 0x52};
    uart_write_buffer(UART_2, cmd, 3);
}

void ins_track(void)
{
    float current_yaw = Angle_data.yaw;
    int16 enc_avg = (int16)((encoder_l + encoder_r) / 2);

    // 记录模式
    if (ins.record_mode) {
        ins.record_encoder += abs(enc_avg);
        if (ins.record_encoder >= 50) {  // 降低阈值，记录更密集
            if (ins.point_cnt < INS_POINT_MAX) {
                ins.yaw_buf[ins.point_cnt] = current_yaw;
                ins.point_cnt++;
            }
            ins.record_encoder = 0;
        }
    }

    // 停止记录
    if (ins.record_stop) {
        ins.record_stop = 0;
        ins.record_mode = 0;
        ins_reset_yaw();
    }

    // 回放模式
    if (ins.replay_mode) {
        ins.replay_encoder += abs(enc_avg);
        if (ins.replay_encoder >= 200) {
            ins.replay_encoder = 0;
            if (ins.replay_index < ins.point_cnt) {
                ins.target_yaw = ins.yaw_buf[ins.replay_index];
                ins.replay_index++;
            }
        }
        if (ins.replay_index >= ins.point_cnt) {
            ins.replay_index = 0;
            ins.replay_mode = 0;
        }
    }
}
