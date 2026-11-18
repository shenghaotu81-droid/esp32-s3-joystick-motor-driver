#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ESP32-S3 USB-OTG：GPIO19=D-，GPIO20=D+；接收器需 5V VBUS 与共地。 */

typedef struct {
    bool connected;
    uint16_t vid;
    uint16_t pid;
    int16_t x;
    int16_t y;
    int16_t z;
    int16_t rx;
    int16_t ry;
    int16_t rz;
    uint8_t hat;      /* 0-7 方向，8 = 松开 */
    uint32_t buttons;
    uint8_t modifiers;
    uint8_t keys[6];
    uint8_t raw[64];
    size_t raw_len;
} usb_hid_gamepad_state_t;

esp_err_t usb_hid_host_start(void);
bool usb_hid_host_get_state(usb_hid_gamepad_state_t *out);

/** HID / XInput 解码后统一发布状态（并映射成 FOC UART 指令）。 */
void usb_hid_host_publish_state(const usb_hid_gamepad_state_t *state);

#ifdef __cplusplus
}
#endif
