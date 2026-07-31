#include "vision_uart.h"

// 中断解析完成后写入，主循环读取
volatile int16 vision_error = 0;
volatile uint8 vision_error_updated = 0U;
volatile uint8 vision_target_changed = 0U;

static uint32 receive_value = 0U;
static int8 receive_sign = 1;
static uint8 receive_has_digit = 0U;
static uint8 receive_target_id = 0U;
static uint8 receive_has_target = 0U;
static uint8 vision_target_id = 0U;

static void vision_error_reset(void)
{
    receive_value = 0U;
    receive_sign = 1;
    receive_has_digit = 0U;
    receive_target_id = 0U;
    receive_has_target = 0U;
}

static void vision_error_commit(void)
{
    // 一行 ASCII 整数接收完成
    if(receive_has_digit)
    {
        if(receive_sign < 0)
        {
            vision_error = (receive_value >= 32768U) ? -32768 : -(int16)receive_value;
        }
        else
        {
            vision_error = (receive_value >= 32767U) ? 32767 : (int16)receive_value;
        }

        if(receive_has_target && (receive_target_id != vision_target_id))
        {
            vision_target_id = receive_target_id;
            vision_target_changed = 1U;
        }

        vision_error_updated = 1U;
    }
    vision_error_reset();
}

static void vision_error_parse(uint8 dat)
{
    if('\r' == dat)
    {
        return;
    }

    if('\n' == dat)
    {
        vision_error_commit();
        return;
    }

    if(',' == dat)
    {
        if(!receive_has_target && receive_has_digit && (receive_sign > 0) &&
           (receive_value <= 255U))
        {
            receive_target_id = (uint8)receive_value;
            receive_has_target = 1U;
            receive_value = 0U;
            receive_sign = 1;
            receive_has_digit = 0U;
            return;
        }

        vision_error_reset();
        return;
    }

    if(('-' == dat) && !receive_has_digit)
    {
        receive_sign = -1;
        return;
    }

    if(('+' == dat) && !receive_has_digit)
    {
        receive_sign = 1;
        return;
    }

    if((dat >= '0') && (dat <= '9'))
    {
        receive_has_digit = 1U;
        if(receive_value < 32768U)
        {
            receive_value = receive_value * 10U + (uint32)(dat - '0');
            if(receive_value > 32768U)
            {
                receive_value = 32768U;
            }
        }
        return;
    }

    vision_error_reset();
}

static void vision_uart_callback(uint32 event, void *ptr)
{
    uint8 dat;

    (void)ptr;
    if(event & UART_INTERRUPT_STATE_RX)
    {
        // 读取 FIFO 中所有已到达的字节
        while(uart_query_byte(UART_1, &dat))
        {
            vision_error_parse(dat);
        }
    }
}

void vision_uart_init(void)
{
    vision_error_reset();
    vision_error = 0;
    vision_error_updated = 0U;
    vision_target_changed = 0U;
    vision_target_id = 0U;

    uart_init(UART_1, VISION_UART_BAUD, VISION_UART_TX_PIN, VISION_UART_RX_PIN);
    uart_set_callback(UART_1, vision_uart_callback, NULL);
    uart_set_interrupt_config(UART_1, UART_INTERRUPT_CONFIG_RX_ENABLE);
}
