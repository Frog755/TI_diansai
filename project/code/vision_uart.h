#ifndef VISION_UART_H_
#define VISION_UART_H_

#include "zf_common_headfile.h"

#define VISION_UART_BAUD       115200U
#define VISION_UART_TX_PIN     UART1_TX_B6
#define VISION_UART_RX_PIN     UART1_RX_B5

extern volatile int16 vision_error;
extern volatile uint8 vision_error_updated;
extern volatile uint8 vision_target_changed;

void vision_uart_init(void);

#endif /* VISION_UART_H_ */
