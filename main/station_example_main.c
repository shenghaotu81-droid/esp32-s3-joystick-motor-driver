#include "esp_log.h"
#include "foc_uart.h"
#include "usb_hid_host.h"

static const char *TAG = "app";

void app_main(void)
{
    /* 先发停车帧，避免上电乱转。 */
    ESP_ERROR_CHECK(foc_uart_init());

    /* USB Host：盖世小鸡 2.4G 走 XInput，其它标准手柄走 HID。 */
    ESP_ERROR_CHECK(usb_hid_host_start());

    ESP_LOGI(TAG, "joystick -> FOC UART ready");
}
