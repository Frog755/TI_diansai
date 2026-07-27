#include "zf_common_headfile.h"
#include "bluetooth.h"

// ========== 接收环形缓冲区 ==========
#define BT_BUF_SIZE 64
static uint8 bt_rx_buf[BT_BUF_SIZE];
static volatile uint8 bt_rx_head = 0;  // ISR 写入位置
static volatile uint8 bt_rx_tail = 0;  // 主循环读取位置

// ========== 接收状态机 ==========
static uint8 rx_state = 0;
static uint8 rx_len   = 0;
static uint8 rx_idx   = 0;
static uint8 rx_data[BT_MAX_DATA + 1];

static bt_msg_t     rx_msg;
static bt_handler_t user_handler = NULL;

// ========== UART1 RX 中断回调 (仿照 wireless_uart_callback) ==========
static void bt_uart_callback(uint32 event, void *ptr)
{
    (void)ptr;
    if(event & UART_INTERRUPT_STATE_RX)
    {
        uint8 dat;
        if(uart_query_byte(UART_1, &dat))
        {
            uint8 next = (bt_rx_head + 1) % BT_BUF_SIZE;
            if(next != bt_rx_tail)              // 缓冲区未满
            {
                bt_rx_buf[bt_rx_head] = dat;
                bt_rx_head = next;
            }
        }
    }
}

// ========== 状态机解析 ==========
static uint8 bt_parse_byte(uint8 dat)
{
    switch(rx_state)
    {
        case 0:
            if(dat == BT_HEAD1) rx_state = 1;
            break;
        case 1:
            rx_state = (dat == BT_HEAD2) ? 2 : 0;
            break;
        case 2:
            if(dat == 0 || dat > BT_MAX_DATA + 1) { rx_state = 0; }
            else { rx_len = dat; rx_idx = 0; rx_state = 3; }
            break;
        case 3:
            rx_data[rx_idx++] = dat;
            if(rx_idx >= rx_len) rx_state = 4;
            break;
        case 4:
        {
            uint8 sum = rx_len;
            for(uint8 i = 0; i < rx_len; i++) sum += rx_data[i];
            if(sum == dat)
            {
                rx_msg.cmd = rx_data[0];
                rx_msg.len = rx_len - 1;
                for(uint8 i = 0; i < rx_msg.len; i++)
                    rx_msg.data[i] = rx_data[i + 1];
                rx_state = 0;
                return 1;
            }
            rx_state = 0;
            break;
        }
        default: rx_state = 0; break;
    }
    return 0;
}

// ========== API ==========

void bt_init(void)
{
    uart_init(UART_1, 38400, UART1_TX_B6, UART1_RX_B7);

    // 注册中断回调 + 开启 RX 中断 (和 wireless_uart_init 同样方式)
    uart_set_callback(UART_1, bt_uart_callback, NULL);
    uart_set_interrupt_config(UART_1, UART_INTERRUPT_CONFIG_RX_ENABLE);

    bt_rx_head = 0;
    bt_rx_tail = 0;
    rx_state   = 0;
}

void bt_register_handler(bt_handler_t handler)
{
    user_handler = handler;
}

void bt_send_cmd(uint8 cmd)
{
    uint8 buf[4];
    buf[0] = BT_HEAD1;
    buf[1] = BT_HEAD2;
    buf[2] = 1;
    buf[3] = cmd;
    uart_write_buffer(UART_1, buf, 4);
    uart_write_byte(UART_1, (uint8)(1 + cmd));
}

void bt_send_data(uint8 cmd, const uint8 *data, uint8 len)
{
    if(len > BT_MAX_DATA) len = BT_MAX_DATA;
    uint8 buf[3 + BT_MAX_DATA];
    buf[0] = BT_HEAD1;
    buf[1] = BT_HEAD2;
    buf[2] = 1 + len;
    buf[3] = cmd;
    uint8 sum = buf[2] + cmd;
    for(uint8 i = 0; i < len; i++)
    {
        buf[4 + i] = data[i];
        sum += data[i];
    }
    uart_write_buffer(UART_1, buf, 4 + len);
    uart_write_byte(UART_1, sum);
}

void bt_update(void)
{
    // 从环形缓冲区取出字节, 送入状态机
    while(bt_rx_tail != bt_rx_head)
    {
        uint8 dat = bt_rx_buf[bt_rx_tail];
        bt_rx_tail = (bt_rx_tail + 1) % BT_BUF_SIZE;

        if(bt_parse_byte(dat))
        {
            if(user_handler) user_handler(&rx_msg);
        }
    }
}
