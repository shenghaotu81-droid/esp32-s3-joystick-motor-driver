#include "udp_ctrl.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

#include "servo_pwm.h"

static const char *TAG = "udp_ctrl";

static int64_t s_last_cmd_us;
static bool s_started;

static bool parse_u32_after(const char *p, char prefix, uint32_t *out, const char **next)
{
    if (*p != prefix) {
        return false;
    }
    p++;
    char *end = NULL;
    unsigned long v = strtoul(p, &end, 10);
    if (end == p) {
        return false;
    }
    *out = (uint32_t)v;
    *next = end;
    return true;
}

static esp_err_t apply_ab(uint32_t a_us, uint32_t b_us)
{
    esp_err_t err = servo_pwm_set_pulse_us(SERVO_CH_A, a_us);
    if (err != ESP_OK) {
        return err;
    }
    return servo_pwm_set_pulse_us(SERVO_CH_B, b_us);
}

static void mark_alive(void)
{
    s_last_cmd_us = esp_timer_get_time();
}

static void format_idle_reply(char *reply, size_t reply_len, const char *prefix)
{
    snprintf(reply, reply_len, "%sA%luB%lu",
             prefix,
             (unsigned long)servo_pwm_get_idle_us(SERVO_CH_A),
             (unsigned long)servo_pwm_get_idle_us(SERVO_CH_B));
}

/* 支持：
 *   A1950B950
 *   STOP / FWD / BACK / LEFT / RIGHT
 *   PING     -> PONG
 *   GETIDLE  -> OK IDLE A1480B1488
 *   SETIDLEA1480B1488 / IDLEA1480B1488 -> 改运行时中值并立刻输出
 */
static int handle_packet(const char *raw, char *reply, size_t reply_len)
{
    char buf[64];
    strncpy(buf, raw, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    /* 去掉首尾空白与换行。 */
    size_t n = strlen(buf);
    while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r' || isspace((unsigned char)buf[n - 1]))) {
        buf[--n] = '\0';
    }
    char *p = buf;
    while (*p && isspace((unsigned char)*p)) {
        p++;
    }
    for (char *q = p; *q; ++q) {
        *q = (char)toupper((unsigned char)*q);
    }

    if (strcmp(p, "PING") == 0) {
        mark_alive();
        snprintf(reply, reply_len, "PONG");
        return (int)strlen(reply);
    }

    if (strcmp(p, "GETIDLE") == 0) {
        mark_alive();
        format_idle_reply(reply, reply_len, "OK IDLE ");
        return (int)strlen(reply);
    }

    if (strncmp(p, "SETIDLE", 7) == 0 || strncmp(p, "IDLE", 4) == 0) {
        const char *body = (strncmp(p, "SETIDLE", 7) == 0) ? (p + 7) : (p + 4);
        uint32_t a_us = 0;
        uint32_t b_us = 0;
        const char *next = NULL;
        if (!parse_u32_after(body, 'A', &a_us, &next) || !parse_u32_after(next, 'B', &b_us, &next)) {
            snprintf(reply, reply_len, "ERR IDLE");
            return (int)strlen(reply);
        }
        servo_pwm_set_idle_us(SERVO_CH_A, a_us, true);
        servo_pwm_set_idle_us(SERVO_CH_B, b_us, true);
        mark_alive();
        format_idle_reply(reply, reply_len, "OK IDLE ");
        return (int)strlen(reply);
    }

    if (strcmp(p, "STOP") == 0) {
        servo_pwm_apply(SERVO_CTRL_STOP);
        mark_alive();
        format_idle_reply(reply, reply_len, "OK STOP ");
        return (int)strlen(reply);
    }
    if (strcmp(p, "FWD") == 0 || strcmp(p, "FORWARD") == 0) {
        servo_pwm_apply(SERVO_CTRL_FORWARD);
        mark_alive();
        snprintf(reply, reply_len, "OK FWD");
        return (int)strlen(reply);
    }
    if (strcmp(p, "BACK") == 0 || strcmp(p, "BACKWARD") == 0) {
        servo_pwm_apply(SERVO_CTRL_BACKWARD);
        mark_alive();
        snprintf(reply, reply_len, "OK BACK");
        return (int)strlen(reply);
    }
    if (strcmp(p, "LEFT") == 0) {
        servo_pwm_apply(SERVO_CTRL_LEFT);
        mark_alive();
        snprintf(reply, reply_len, "OK LEFT");
        return (int)strlen(reply);
    }
    if (strcmp(p, "RIGHT") == 0) {
        servo_pwm_apply(SERVO_CTRL_RIGHT);
        mark_alive();
        snprintf(reply, reply_len, "OK RIGHT");
        return (int)strlen(reply);
    }

    if (p[0] == 'A') {
        uint32_t a_us = 0;
        uint32_t b_us = 0;
        const char *next = NULL;
        if (!parse_u32_after(p, 'A', &a_us, &next)) {
            snprintf(reply, reply_len, "ERR A");
            return (int)strlen(reply);
        }
        if (!parse_u32_after(next, 'B', &b_us, &next)) {
            snprintf(reply, reply_len, "ERR B");
            return (int)strlen(reply);
        }
        apply_ab(a_us, b_us);
        mark_alive();
        snprintf(reply, reply_len, "OK A%luB%lu", (unsigned long)a_us, (unsigned long)b_us);
        return (int)strlen(reply);
    }

    snprintf(reply, reply_len, "ERR CMD");
    return (int)strlen(reply);
}

static void failsafe_task(void *arg)
{
    (void)arg;
    static int64_t s_last_failsafe_log_us;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(50));
        if (s_last_cmd_us == 0) {
            continue;
        }
        int64_t now = esp_timer_get_time();
        int64_t age_ms = (now - s_last_cmd_us) / 1000;
        if (age_ms > UDP_CTRL_FAILSAFE_MS) {
            servo_pwm_apply(SERVO_CTRL_STOP);
            s_last_cmd_us = 0;
            /* 无主机时会反复触发；10s 内只打一次，避免刷屏淹没 USB 日志 */
            if (now - s_last_failsafe_log_us > 10 * 1000 * 1000LL) {
                s_last_failsafe_log_us = now;
                ESP_LOGW(TAG, "failsafe: idle (no packet > %dms)", UDP_CTRL_FAILSAFE_MS);
            }
        }
    }
}

static void udp_server_task(void *arg)
{
    (void)arg;
    char rx[96];
    char tx[64];
    struct sockaddr_in dest = {0};
    dest.sin_addr.s_addr = htonl(INADDR_ANY);
    dest.sin_family = AF_INET;
    dest.sin_port = htons(UDP_CTRL_PORT);

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "socket failed: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }

    int err = bind(sock, (struct sockaddr *)&dest, sizeof(dest));
    if (err < 0) {
        ESP_LOGE(TAG, "bind failed: errno %d", errno);
        close(sock);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "UDP control listening on port %d", UDP_CTRL_PORT);

    while (1) {
        struct sockaddr_storage source = {0};
        socklen_t socklen = sizeof(source);
        int len = recvfrom(sock, rx, sizeof(rx) - 1, 0, (struct sockaddr *)&source, &socklen);
        if (len < 0) {
            ESP_LOGE(TAG, "recvfrom failed: errno %d", errno);
            break;
        }
        rx[len] = '\0';

        int reply_len = handle_packet(rx, tx, sizeof(tx));
        if (reply_len > 0) {
            sendto(sock, tx, reply_len, 0, (struct sockaddr *)&source, socklen);
        }
    }

    if (sock >= 0) {
        close(sock);
    }
    vTaskDelete(NULL);
}

esp_err_t udp_ctrl_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    s_started = true;
    s_last_cmd_us = 0;

    BaseType_t ok = xTaskCreate(udp_server_task, "udp_ctrl", 4096, NULL, 5, NULL);
    if (ok != pdPASS) {
        s_started = false;
        return ESP_ERR_NO_MEM;
    }
    ok = xTaskCreate(failsafe_task, "udp_fs", 2048, NULL, 4, NULL);
    if (ok != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
