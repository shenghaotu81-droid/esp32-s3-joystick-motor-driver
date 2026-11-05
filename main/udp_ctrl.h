#pragma once

#include "esp_err.h"

#define UDP_CTRL_PORT           3333
#define UDP_CTRL_FAILSAFE_MS    400

/* WiFi 拿到 IP 后调用。内部起任务收 UDP 包，超时回中位。 */
esp_err_t udp_ctrl_start(void);
