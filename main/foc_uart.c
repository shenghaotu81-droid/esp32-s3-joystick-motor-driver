#include "foc_uart.h"

#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "foc_uart";

#define FOC_UART_PORT          UART_NUM_1
#define FOC_UART_RX_BUF        256
#define FOC_UART_REFRESH_MS    50

static SemaphoreHandle_t s_lock;
static int16_t s_steer;
static int16_t s_speed;
static int16_t s_logged_steer;
static int16_t s_logged_speed;
static bool s_ready;

static int16_t clamp_foc(int32_t value)
{
    if (value < -FOC_VALUE_LIMIT) {
        return -FOC_VALUE_LIMIT;
    }
    if (value > FOC_VALUE_LIMIT) {
        return FOC_VALUE_LIMIT;
    }
    return (int16_t)value;
}

static void encode_frame(int16_t steer, int16_t speed, uint8_t out[FOC_FRAME_SIZE])
{
    const uint16_t steer_u = (uint16_t)steer;
    const uint16_t speed_u = (uint16_t)speed;
    const uint16_t chk = (uint16_t)(FOC_FRAME_HEAD ^ steer_u ^ speed_u);

    out[0] = (uint8_t)(FOC_FRAME_HEAD & 0xFF);
    out[1] = (uint8_t)((FOC_FRAME_HEAD >> 8) & 0xFF);
    out[2] = (uint8_t)(steer_u & 0xFF);
    out[3] = (uint8_t)((steer_u >> 8) & 0xFF);
    out[4] = (uint8_t)(speed_u & 0xFF);
    out[5] = (uint8_t)((speed_u >> 8) & 0xFF);
    out[6] = (uint8_t)(chk & 0xFF);
    out[7] = (uint8_t)((chk >> 8) & 0xFF);
}

static void log_if_changed(int16_t steer, int16_t speed)
{
    int d_steer = (int)steer - (int)s_logged_steer;
    int d_speed = (int)speed - (int)s_logged_speed;
    if (d_steer < 0) {
        d_steer = -d_steer;
    }
    if (d_speed < 0) {
        d_speed = -d_speed;
    }
    const bool stopped = (steer == 0 && speed == 0);
    const bool was_moving = (s_logged_steer != 0 || s_logged_speed != 0);
    if (d_steer < 25 && d_speed < 25 && !(stopped && was_moving)) {
        return;
    }
    s_logged_steer = steer;
    s_logged_speed = speed;
    ESP_LOGI(TAG, "steer=%d speed=%d", (int)steer, (int)speed);
}

/* 调用方已持有 s_lock。 */
static esp_err_t write_frame_locked(int16_t steer, int16_t speed)
{
    uint8_t frame[FOC_FRAME_SIZE];
    steer = clamp_foc(steer);
    speed = clamp_foc(speed);
    encode_frame(steer, speed, frame);

    const int written = uart_write_bytes(FOC_UART_PORT, frame, sizeof(frame));
    s_steer = steer;
    s_speed = speed;
    if (written != FOC_FRAME_SIZE) {
        return ESP_FAIL;
    }
    log_if_changed(steer, speed);
    return ESP_OK;
}

static void refresh_task(void *arg)
{
    (void)arg;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(FOC_UART_REFRESH_MS));
        if (!s_lock) {
            continue;
        }
        xSemaphoreTake(s_lock, portMAX_DELAY);
        const esp_err_t err = write_frame_locked(s_steer, s_speed);
        xSemaphoreGive(s_lock);
        if (err != ESP_OK) {
            static int64_t s_last_warn_us;
            const int64_t now = esp_timer_get_time();
            if (now - s_last_warn_us > 5 * 1000 * 1000LL) {
                s_last_warn_us = now;
                ESP_LOGW(TAG, "refresh write failed");
            }
        }
    }
}

esp_err_t foc_uart_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }

    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) {
            return ESP_ERR_NO_MEM;
        }
    }

    const uart_config_t cfg = {
        .baud_rate = FOC_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_RETURN_ON_ERROR(uart_driver_install(FOC_UART_PORT, FOC_UART_RX_BUF, 0, 0, NULL, 0),
                        TAG, "uart install");
    ESP_RETURN_ON_ERROR(uart_param_config(FOC_UART_PORT, &cfg), TAG, "uart config");
    ESP_RETURN_ON_ERROR(uart_set_pin(FOC_UART_PORT,
                                     FOC_UART_TX_GPIO,
                                     FOC_UART_RX_GPIO,
                                     UART_PIN_NO_CHANGE,
                                     UART_PIN_NO_CHANGE),
                        TAG, "uart pins");

    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t err = write_frame_locked(0, 0);
    xSemaphoreGive(s_lock);
    if (err != ESP_OK) {
        return err;
    }

    if (xTaskCreate(refresh_task, "foc_uart", 2048, NULL, 5, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    s_ready = true;
    ESP_LOGI(TAG, "UART%d TX=GPIO%d RX=GPIO%d %d 8N1, frame head=0x%04X",
             (int)FOC_UART_PORT, FOC_UART_TX_GPIO, FOC_UART_RX_GPIO,
             FOC_UART_BAUD, FOC_FRAME_HEAD);
    return ESP_OK;
}

esp_err_t foc_uart_send(int16_t steer, int16_t speed)
{
    if (!s_lock) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const esp_err_t err = write_frame_locked(steer, speed);
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t foc_uart_set_steer(int16_t steer)
{
    if (!s_lock) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const esp_err_t err = write_frame_locked(steer, s_speed);
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t foc_uart_set_speed(int16_t speed)
{
    if (!s_lock) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const esp_err_t err = write_frame_locked(s_steer, speed);
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t foc_uart_stop(void)
{
    return foc_uart_send(0, 0);
}
