#pragma once

#include <stdint.h>
#include "esp_err.h"

/* 与 FOCUartCtl/foc_uart.py 相同：4 个小端 uint16，115200 8N1。
 * 转向左负右正，速度后负前正，范围 -1000~1000。 */

#define FOC_FRAME_HEAD       0xABCD
#define FOC_VALUE_LIMIT      1000
#define FOC_FRAME_SIZE       8

#define FOC_UART_BAUD        115200
/* GPIO19/20 固定给 USB Host（D-/D+），不能再作 UART。 */
#define FOC_UART_TX_GPIO     47
#define FOC_UART_RX_GPIO     21

/* 安装 UART1，并立刻发出停车帧（转向 0、速度 0）。之后按 20 Hz 重发最后一帧。 */
esp_err_t foc_uart_init(void);

/* 同时更新转向和速度并立刻发送。超出 ±1000 的值会被夹紧。 */
esp_err_t foc_uart_send(int16_t steer, int16_t speed);

/* 只改一路，另一路保持上次的值。 */
esp_err_t foc_uart_set_steer(int16_t steer);
esp_err_t foc_uart_set_speed(int16_t speed);

/* 转向、速度都置 0。 */
esp_err_t foc_uart_stop(void);
