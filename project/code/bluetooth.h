#ifndef _bluetooth_h_
#define _bluetooth_h_

#include "zf_common_typedef.h"

// ========== 协议定义 ==========
// 帧格式: 0xAA 0x55 | len | cmd | data[0..n-1] | checksum
// len = 1 + data_len (含cmd, 不含帧头和len本身)
// checksum = sum(len, cmd, data[0..n-1]) & 0xFF
#define BT_HEAD1      0xAA
#define BT_HEAD2      0x55
#define BT_MAX_DATA   8                // data 段最大字节数(不含cmd)

// ========== 消息结构 ==========
typedef struct {
    uint8 cmd;                          // 命令/特征码
    uint8 data[BT_MAX_DATA];            // 附带数据
    uint8 len;                          // data 有效长度 (不含cmd)
} bt_msg_t;

// ========== 回调类型 ==========
typedef void (*bt_handler_t)(const bt_msg_t *msg);

// ========== API ==========

// 初始化蓝牙 UART_1, 38400 baud, TX=B6, RX=B7
void bt_init(void);

// 注册收到完整帧时的回调
void bt_register_handler(bt_handler_t handler);

// 发送单字节命令 (无附带数据), 帧长度=3(len+cmd+sum)
void bt_send_cmd(uint8 cmd);

// 发送命令 + 附带数据, 帧长度=3+data_len
void bt_send_data(uint8 cmd, const uint8 *data, uint8 len);

// 主循环调用: 轮询 UART 接收并解析帧, 解析到完整帧时自动调用回调
void bt_update(void);

#endif
