#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Xbox 360 / XInput 风格 USB Host（vendor class FF/5D/01）。
 * 需先安装 USB Host（见 usb_hid_host_start）。
 * 盖世小鸡 2.4G 接收器多数走此路径，而非标准 HID Gamepad。
 */
esp_err_t usb_xinput_host_start(void);

#ifdef __cplusplus
}
#endif
