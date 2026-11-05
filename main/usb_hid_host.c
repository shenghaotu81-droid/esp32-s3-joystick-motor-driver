#include "usb_hid_host.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "usb/hid.h"
#include "usb/hid_host.h"
#include "usb/usb_host.h"

#include "servo_pwm.h"
#include "usb_xinput_host.h"

static const char *TAG = "usb_hid";

/* GameSir / 2.4G Xbox360 克隆：摇杆在 vendor XInput 接口，不在 HID。 */
static bool hid_should_defer_to_xinput(uint16_t vid, uint16_t pid)
{
    if (vid == 0x3537 && pid != 0x2106) {
        return true;
    }
    if (vid == 0x045e) {
        return true; /* Microsoft Xbox 360 */
    }
    return false;
}

#define HID_REPORT_MAX_LEN          64
#define HID_PARSE_FIELD_MAX         96
#define HID_USAGE_STACK_MAX         16
#define STICK_DEADZONE              4000
#define HID_RAW_LOG_FIRST           8

typedef enum {
    APP_EVENT_HID_HOST = 1,
} app_event_group_t;

typedef struct {
    app_event_group_t event_group;
    hid_host_device_handle_t handle;
    hid_host_driver_event_t event;
    void *arg;
} app_event_queue_t;

typedef struct {
    uint8_t report_id;
    uint16_t bit_offset;
    uint8_t bit_size;
    uint16_t usage_page;
    uint16_t usage;
    int32_t logical_min;
    int32_t logical_max;
    bool constant;
} hid_field_t;

static QueueHandle_t s_event_queue;
static SemaphoreHandle_t s_state_lock;
static usb_hid_gamepad_state_t s_state;
static hid_field_t s_fields[HID_PARSE_FIELD_MAX];
static size_t s_field_count;
static bool s_has_report_id;
static usb_hid_gamepad_state_t s_last_logged;
static unsigned s_raw_log_left;

static void init_last_logged(void)
{
    memset(&s_last_logged, 0, sizeof(s_last_logged));
    s_last_logged.hat = 8;
}

static bool keyboard_state_changed(const usb_hid_gamepad_state_t *a, const usb_hid_gamepad_state_t *b)
{
    if (a->modifiers != b->modifiers) {
        return true;
    }
    return memcmp(a->keys, b->keys, sizeof(a->keys)) != 0;
}

static const char *hid_proto_name(uint8_t proto)
{
    switch (proto) {
    case 1:
        return "KEYBOARD";
    case 2:
        return "MOUSE";
    default:
        return "NONE/GAMEPAD";
    }
}

static int32_t sign_extend(uint32_t raw, uint8_t nbytes)
{
    if (nbytes == 1) {
        return (int8_t)raw;
    }
    if (nbytes == 2) {
        return (int16_t)raw;
    }
    return (int32_t)raw;
}

static uint32_t hid_item_unsigned(const uint8_t *p, uint8_t size)
{
    uint32_t v = 0;
    memcpy(&v, p, size);
    return v;
}

static bool hid_parse_report_descriptor(const uint8_t *desc, size_t len)
{
    s_field_count = 0;
    s_has_report_id = false;
    memset(s_fields, 0, sizeof(s_fields));

    uint16_t usage_page = 0;
    uint16_t usage_stack[HID_USAGE_STACK_MAX];
    int usage_count = 0;
    uint16_t usage_min = 0;
    uint16_t usage_max = 0;
    bool has_usage_range = false;
    uint8_t report_size = 0;
    uint8_t report_count = 0;
    uint8_t report_id = 0;
    int32_t logical_min = 0;
    int32_t logical_max = 0;
    uint16_t bit_offset = 0;

    size_t i = 0;
    while (i < len) {
        uint8_t prefix = desc[i++];
        if (prefix == 0xFE) {
            if (i + 2 > len) {
                break;
            }
            uint8_t long_size = desc[i++];
            i += 1 + long_size;
            continue;
        }

        uint8_t b_size = prefix & 0x03;
        uint8_t b_type = (prefix >> 2) & 0x03;
        uint8_t b_tag = prefix >> 4;
        uint8_t data_len = (b_size == 3) ? 4 : b_size;
        if (i + data_len > len) {
            break;
        }

        uint32_t data_u = hid_item_unsigned(&desc[i], data_len);
        int32_t data_s = (data_len == 0) ? 0 : sign_extend(data_u, data_len);
        i += data_len;

        if (b_type == 1) { /* Global */
            switch (b_tag) {
            case 0:
                usage_page = (uint16_t)data_u;
                break;
            case 1:
                logical_min = data_s;
                break;
            case 2:
                logical_max = (logical_min < 0) ? data_s : (int32_t)data_u;
                break;
            case 7:
                report_size = (uint8_t)data_u;
                break;
            case 8:
                report_id = (uint8_t)data_u;
                s_has_report_id = true;
                bit_offset = 0;
                break;
            case 9:
                report_count = (uint8_t)data_u;
                break;
            default:
                break;
            }
        } else if (b_type == 2) { /* Local */
            switch (b_tag) {
            case 0:
                if (usage_count < HID_USAGE_STACK_MAX) {
                    usage_stack[usage_count++] = (uint16_t)data_u;
                }
                has_usage_range = false;
                break;
            case 1:
                usage_min = (uint16_t)data_u;
                has_usage_range = true;
                break;
            case 2:
                usage_max = (uint16_t)data_u;
                has_usage_range = true;
                break;
            default:
                break;
            }
        } else if (b_type == 0 && b_tag == 8) { /* Input */
            bool constant = (data_u & 0x01) != 0;
            uint16_t range_usage = usage_min;
            for (uint8_t n = 0; n < report_count; n++) {
                if (s_field_count >= HID_PARSE_FIELD_MAX) {
                    break;
                }
                uint16_t usage = 0;
                if (!constant) {
                    if (has_usage_range) {
                        usage = range_usage;
                        if (range_usage < usage_max) {
                            range_usage++;
                        }
                    } else if (n < usage_count) {
                        usage = usage_stack[n];
                    } else if (usage_count > 0) {
                        usage = usage_stack[usage_count - 1];
                    }
                }
                s_fields[s_field_count++] = (hid_field_t) {
                    .report_id = report_id,
                    .bit_offset = bit_offset,
                    .bit_size = report_size,
                    .usage_page = usage_page,
                    .usage = usage,
                    .logical_min = logical_min,
                    .logical_max = logical_max,
                    .constant = constant,
                };
                bit_offset += report_size;
            }
            usage_count = 0;
            has_usage_range = false;
        } else if (b_type == 0 && (b_tag == 9 || b_tag == 0xB)) {
            bit_offset += (uint16_t)report_size * report_count;
            usage_count = 0;
            has_usage_range = false;
        } else if (b_type == 0 && b_tag == 0xA) {
            usage_count = 0;
            has_usage_range = false;
        }
    }

    unsigned axes = 0;
    unsigned buttons = 0;
    for (size_t n = 0; n < s_field_count; n++) {
        const hid_field_t *f = &s_fields[n];
        if (f->constant) {
            continue;
        }
        if (f->usage_page == 0x01 && f->usage >= 0x30 && f->usage <= 0x35) {
            axes++;
        } else if (f->usage_page == 0x09) {
            buttons++;
        }
    }

    ESP_LOGI(TAG, "Parsed HID descriptor: %u fields, report_id=%s, axes=%u buttons=%u",
             (unsigned)s_field_count, s_has_report_id ? "yes" : "no", axes, buttons);
    if (s_field_count >= HID_PARSE_FIELD_MAX) {
        ESP_LOGW(TAG, "HID field table full (%u); descriptor may be truncated",
                 (unsigned)HID_PARSE_FIELD_MAX);
    }
    if (axes == 0) {
        ESP_LOGW(TAG, "No Generic Desktop X/Y axes in descriptor; will dump raw reports");
    }
    return s_field_count > 0;
}

static uint32_t extract_bits(const uint8_t *data, size_t len, uint16_t bit_offset, uint8_t bit_size)
{
    if (bit_size == 0 || bit_size > 32) {
        return 0;
    }
    uint32_t value = 0;
    for (uint8_t b = 0; b < bit_size; b++) {
        uint16_t bit = bit_offset + b;
        size_t byte_index = bit / 8;
        if (byte_index >= len) {
            break;
        }
        if (data[byte_index] & (1u << (bit % 8))) {
            value |= (1u << b);
        }
    }
    return value;
}

static int32_t field_value(const hid_field_t *f, const uint8_t *payload, size_t payload_len)
{
    uint32_t raw = extract_bits(payload, payload_len, f->bit_offset, f->bit_size);
    if (f->logical_min < 0 && f->bit_size > 0 && f->bit_size < 32) {
        uint32_t sign_bit = 1u << (f->bit_size - 1);
        if (raw & sign_bit) {
            raw |= ~((1u << f->bit_size) - 1);
        }
        return (int32_t)raw;
    }
    return (int32_t)raw;
}

static void decode_boot_keyboard_report(const uint8_t *data, size_t len, usb_hid_gamepad_state_t *out)
{
    if (len < 8) {
        return;
    }
    out->modifiers = data[0];
    memset(out->keys, 0, sizeof(out->keys));
    size_t n = 0;
    for (size_t i = 2; i < 8 && n < sizeof(out->keys); i++) {
        if (data[i] != 0) {
            out->keys[n++] = data[i];
        }
    }
}

/* 把任意 logical 范围缩放到 int16 全量程，供 stick_to_pulse 使用。 */
static int16_t scale_axis_to_i16(int32_t raw, int32_t lmin, int32_t lmax)
{
    if (lmax <= lmin) {
        if (raw < -32768) {
            return (int16_t)-32768;
        }
        if (raw > 32767) {
            return (int16_t)32767;
        }
        return (int16_t)raw;
    }
    const float mid = ((float)lmin + (float)lmax) * 0.5f;
    const float half = ((float)lmax - (float)lmin) * 0.5f;
    if (half < 1.0f) {
        return 0;
    }
    float n = ((float)raw - mid) / half;
    if (n > 1.0f) {
        n = 1.0f;
    } else if (n < -1.0f) {
        n = -1.0f;
    }
    return (int16_t)(n * 32767.0f + (n >= 0.0f ? 0.5f : -0.5f));
}

static void decode_gamepad_report(const uint8_t *data, size_t len, usb_hid_gamepad_state_t *out)
{
    const uint8_t *payload = data;
    size_t payload_len = len;
    uint8_t report_id = 0;
    if (s_has_report_id && len > 0) {
        report_id = data[0];
        payload = data + 1;
        payload_len = len - 1;
    }

    out->hat = 8;
    out->modifiers = 0;
    memset(out->keys, 0, sizeof(out->keys));

    for (size_t i = 0; i < s_field_count; i++) {
        const hid_field_t *f = &s_fields[i];
        if (f->constant || (s_has_report_id && f->report_id != report_id)) {
            continue;
        }
        int32_t raw = field_value(f, payload, payload_len);
        if (f->usage_page == 0x01) {
            switch (f->usage) {
            case 0x30:
                out->x = scale_axis_to_i16(raw, f->logical_min, f->logical_max);
                break;
            case 0x31:
                out->y = scale_axis_to_i16(raw, f->logical_min, f->logical_max);
                break;
            case 0x32:
                out->z = scale_axis_to_i16(raw, f->logical_min, f->logical_max);
                break;
            case 0x33:
                out->rx = scale_axis_to_i16(raw, f->logical_min, f->logical_max);
                break;
            case 0x34:
                out->ry = scale_axis_to_i16(raw, f->logical_min, f->logical_max);
                break;
            case 0x35:
                out->rz = scale_axis_to_i16(raw, f->logical_min, f->logical_max);
                break;
            case 0x39: {
                int32_t hat = raw;
                if (f->logical_min < 0 && hat == f->logical_min) {
                    out->hat = 8;
                } else if (hat < 0 || hat > 7) {
                    out->hat = 8;
                } else {
                    out->hat = (uint8_t)hat;
                }
                break;
            }
            default:
                break;
            }
        } else if (f->usage_page == 0x09 && f->usage >= 1 && f->usage <= 32) {
            if (raw) {
                out->buttons |= (1u << (f->usage - 1));
            }
        } else if (f->usage_page == 0x07 && f->bit_size == 8 && raw != 0) {
            for (size_t k = 0; k < sizeof(out->keys); k++) {
                if (out->keys[k] == 0) {
                    out->keys[k] = (uint8_t)raw;
                    break;
                }
            }
        }
    }

    if (out->keys[0] == 0 && out->modifiers == 0) {
        if (len == 8) {
            decode_boot_keyboard_report(data, len, out);
        } else if (s_has_report_id && len == 9) {
            decode_boot_keyboard_report(data + 1, 8, out);
        }
    }
}

static void log_wchar_ascii(const char *label, const wchar_t *text)
{
    char buf[HID_STR_DESC_MAX_LENGTH + 1] = {0};
    for (int i = 0; i < HID_STR_DESC_MAX_LENGTH && text[i] != 0; i++) {
        buf[i] = (text[i] < 128) ? (char)text[i] : '?';
    }
    if (buf[0] != 0) {
        ESP_LOGI(TAG, "%s: %s", label, buf);
    }
}

/* int16 摇杆 → 脉宽。+axis→pos_us，-axis→neg_us。全程用有符号运算，避免 neg_us<idle 时 uint 回绕。 */
static uint32_t stick_to_pulse(int16_t axis, uint32_t idle, uint32_t neg_us, uint32_t pos_us)
{
    const int32_t v = (int32_t)axis;
    const int32_t dz = STICK_DEADZONE;
    if (v > -dz && v < dz) {
        return idle;
    }

    float t;
    float target;
    if (v > 0) {
        t = (float)(v - dz) / (float)(32767 - dz);
        target = (float)pos_us;
    } else {
        t = (float)(-v - dz) / (float)(32768 - dz);
        target = (float)neg_us;
    }
    if (t > 1.0f) {
        t = 1.0f;
    }
    const float pulse = (float)idle + t * (target - (float)idle);
    if (pulse <= 0.0f) {
        return 0;
    }
    return (uint32_t)(pulse + 0.5f);
}

/* 本工程舵机映射：+Y 前进、−Y 后退、+X 右转、−X 左转。 */
static void apply_servo_from_state(const usb_hid_gamepad_state_t *state)
{
    /* B / Start 急停 */
    if ((state->buttons & (1u << 1)) || (state->buttons & (1u << 7))) {
        servo_pwm_apply(SERVO_CTRL_STOP);
        return;
    }

    uint32_t a_us = stick_to_pulse(state->y,
                                   servo_pwm_get_idle_us(SERVO_CH_A),
                                   SERVO_PWM_A_BACKWARD_US,
                                   SERVO_PWM_A_FORWARD_US);
    uint32_t b_us = stick_to_pulse(state->x,
                                   servo_pwm_get_idle_us(SERVO_CH_B),
                                   SERVO_PWM_B_LEFT_US,
                                   SERVO_PWM_B_RIGHT_US);
    servo_pwm_set_pulse_us(SERVO_CH_A, a_us);
    servo_pwm_set_pulse_us(SERVO_CH_B, b_us);
}

void usb_hid_host_publish_state(const usb_hid_gamepad_state_t *state)
{
    if (!state || !s_state_lock) {
        return;
    }

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_state = *state;
    xSemaphoreGive(s_state_lock);

    if (!state->connected) {
        servo_pwm_apply(SERVO_CTRL_STOP);
        init_last_logged();
        return;
    }

    bool button_changed = (state->buttons != s_last_logged.buttons) || (state->hat != s_last_logged.hat);
    bool keyboard_changed = keyboard_state_changed(state, &s_last_logged);
    bool stick_changed =
        abs(state->x - s_last_logged.x) > 4 ||
        abs(state->y - s_last_logged.y) > 4;
    bool analog_changed = stick_changed ||
        abs(state->z - s_last_logged.z) > 4 ||
        abs(state->rx - s_last_logged.rx) > 4 ||
        abs(state->ry - s_last_logged.ry) > 4 ||
        abs(state->rz - s_last_logged.rz) > 4;

    apply_servo_from_state(state);

    if (!button_changed && !keyboard_changed && !analog_changed) {
        return;
    }
    s_last_logged = *state;

    char hex[HID_REPORT_MAX_LEN * 3 + 1] = {0};
    size_t pos = 0;
    for (size_t i = 0; i < state->raw_len && pos + 3 < sizeof(hex); i++) {
        pos += (size_t)snprintf(hex + pos, sizeof(hex) - pos, "%02X ", state->raw[i]);
    }

    ESP_LOGI(TAG,
             "x=%d y=%d hat=%u btn=0x%08lX | %s",
             state->x, state->y, state->hat, (unsigned long)state->buttons, hex);
}

static void hid_host_interface_callback(hid_host_device_handle_t hid_device_handle,
                                        const hid_host_interface_event_t event,
                                        void *arg)
{
    uint8_t data[HID_REPORT_MAX_LEN] = {0};
    size_t data_length = 0;
    hid_host_dev_params_t dev_params;
    ESP_ERROR_CHECK(hid_host_device_get_params(hid_device_handle, &dev_params));

    switch (event) {
    case HID_HOST_INTERFACE_EVENT_INPUT_REPORT:
        ESP_ERROR_CHECK(hid_host_device_get_raw_input_report_data(hid_device_handle,
                                                                  data,
                                                                  sizeof(data),
                                                                  &data_length));
        {
            usb_hid_gamepad_state_t state = {0};
            xSemaphoreTake(s_state_lock, portMAX_DELAY);
            state.connected = s_state.connected;
            state.vid = s_state.vid;
            state.pid = s_state.pid;
            xSemaphoreGive(s_state_lock);
            state.hat = 8;
            state.raw_len = data_length;
            if (data_length > sizeof(state.raw)) {
                state.raw_len = sizeof(state.raw);
            }
            memcpy(state.raw, data, state.raw_len);
            if (s_raw_log_left > 0) {
                char hex[HID_REPORT_MAX_LEN * 3 + 1] = {0};
                size_t pos = 0;
                for (size_t i = 0; i < state.raw_len && pos + 3 < sizeof(hex); i++) {
                    pos += (size_t)snprintf(hex + pos, sizeof(hex) - pos, "%02X ", state.raw[i]);
                }
                ESP_LOGI(TAG, "raw[%u]: %s", (unsigned)state.raw_len, hex);
                s_raw_log_left--;
            }
            decode_gamepad_report(data, data_length, &state);
            usb_hid_host_publish_state(&state);
        }
        break;
    case HID_HOST_INTERFACE_EVENT_DISCONNECTED:
        ESP_LOGI(TAG, "HID %s disconnected", hid_proto_name(dev_params.proto));
        (void)hid_host_device_close(hid_device_handle);
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        memset(&s_state, 0, sizeof(s_state));
        s_state.hat = 8;
        xSemaphoreGive(s_state_lock);
        init_last_logged();
        s_field_count = 0;
        s_raw_log_left = 0;
        servo_pwm_apply(SERVO_CTRL_STOP);
        break;
    case HID_HOST_INTERFACE_EVENT_TRANSFER_ERROR:
        ESP_LOGW(TAG, "HID transfer error (%s)", hid_proto_name(dev_params.proto));
        break;
    default:
        break;
    }
    (void)arg;
}

static void hid_host_device_event(hid_host_device_handle_t hid_device_handle,
                                  const hid_host_driver_event_t event,
                                  void *arg)
{
    hid_host_dev_params_t dev_params;
    ESP_ERROR_CHECK(hid_host_device_get_params(hid_device_handle, &dev_params));

    switch (event) {
    case HID_HOST_DRIVER_EVENT_CONNECTED: {
        /* 组合接收器常同时有 KEYBOARD + GAMEPAD；开键盘易 STALL 弄挂手柄 IN。 */
        if (dev_params.proto == HID_PROTOCOL_KEYBOARD ||
            dev_params.proto == HID_PROTOCOL_MOUSE) {
            ESP_LOGI(TAG, "Skip HID %s iface=%u (gamepad-only host)",
                     hid_proto_name(dev_params.proto), dev_params.iface_num);
            break;
        }

        hid_host_dev_info_t info = {0};
        if (hid_host_get_device_info(hid_device_handle, &info) == ESP_OK) {
            ESP_LOGI(TAG, "HID connected proto=%s addr=%u iface=%u VID=0x%04X PID=0x%04X",
                     hid_proto_name(dev_params.proto),
                     dev_params.addr, dev_params.iface_num, info.VID, info.PID);
            log_wchar_ascii("Manufacturer", info.iManufacturer);
            log_wchar_ascii("Product", info.iProduct);

            /* Xbox360 风格 2.4G：摇杆在 FF/5D/01（XInput），不在此 HID 接口。 */
            if (hid_should_defer_to_xinput(info.VID, info.PID)) {
                ESP_LOGI(TAG, "Skip HID GAMEPAD iface=%u (use XInput for VID=0x%04X PID=0x%04X)",
                         dev_params.iface_num, info.VID, info.PID);
                break;
            }

            xSemaphoreTake(s_state_lock, portMAX_DELAY);
            s_state.connected = true;
            s_state.vid = info.VID;
            s_state.pid = info.PID;
            xSemaphoreGive(s_state_lock);
        } else {
            ESP_LOGI(TAG, "HID connected proto=%s addr=%u iface=%u",
                     hid_proto_name(dev_params.proto), dev_params.addr, dev_params.iface_num);
        }

        const hid_host_device_config_t dev_config = {
            .callback = hid_host_interface_callback,
            .callback_arg = NULL,
        };
        esp_err_t err = hid_host_device_open(hid_device_handle, &dev_config);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "hid_host_device_open failed: %s", esp_err_to_name(err));
            break;
        }

        size_t desc_len = 0;
        uint8_t *desc = hid_host_get_report_descriptor(hid_device_handle, &desc_len);
        if (desc && desc_len > 0) {
            ESP_LOGI(TAG, "Report descriptor %u bytes", (unsigned)desc_len);
            char dhex[96 * 3 + 1] = {0};
            size_t dpos = 0;
            size_t dump_n = desc_len < 96 ? desc_len : 96;
            for (size_t i = 0; i < dump_n && dpos + 3 < sizeof(dhex); i++) {
                dpos += (size_t)snprintf(dhex + dpos, sizeof(dhex) - dpos, "%02X ", desc[i]);
            }
            ESP_LOGI(TAG, "desc: %s%s", dhex, desc_len > dump_n ? "..." : "");
            hid_parse_report_descriptor(desc, desc_len);
        } else {
            ESP_LOGW(TAG, "No report descriptor; will only dump raw reports");
        }

        /* 不要发 SET_PROTOCOL / SET_IDLE，很多手柄会 STALL。 */

        err = hid_host_device_start(hid_device_handle);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "hid_host_device_start failed: %s", esp_err_to_name(err));
            (void)hid_host_device_close(hid_device_handle);
        } else {
            s_raw_log_left = HID_RAW_LOG_FIRST;
            ESP_LOGI(TAG, "HID input started iface=%u", dev_params.iface_num);
        }
        break;
    }
    default:
        break;
    }
    (void)arg;
}

static void hid_host_device_callback(hid_host_device_handle_t hid_device_handle,
                                     const hid_host_driver_event_t event,
                                     void *arg)
{
    const app_event_queue_t evt = {
        .event_group = APP_EVENT_HID_HOST,
        .handle = hid_device_handle,
        .event = event,
        .arg = arg,
    };
    if (s_event_queue) {
        xQueueSend(s_event_queue, &evt, 0);
    }
}

static void usb_lib_task(void *arg)
{
    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    ESP_ERROR_CHECK(usb_host_install(&host_config));
    xTaskNotifyGive(arg);

    while (true) {
        uint32_t event_flags = 0;
        /* 不可延时：IN 中断报告需要及时处理 */
        usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
    }
}

static void hid_event_task(void *arg)
{
    (void)arg;
    app_event_queue_t evt;
    while (true) {
        if (xQueueReceive(s_event_queue, &evt, portMAX_DELAY)) {
            if (evt.event_group == APP_EVENT_HID_HOST) {
                hid_host_device_event(evt.handle, evt.event, evt.arg);
            }
        }
    }
}

esp_err_t usb_hid_host_start(void)
{
    s_state_lock = xSemaphoreCreateMutex();
    s_event_queue = xQueueCreate(10, sizeof(app_event_queue_t));
    if (!s_state_lock || !s_event_queue) {
        return ESP_ERR_NO_MEM;
    }
    s_state.hat = 8;
    init_last_logged();

    BaseType_t ok = xTaskCreatePinnedToCore(usb_lib_task, "usb_events", 4096,
                                            xTaskGetCurrentTaskHandle(), 2, NULL, 0);
    if (ok != pdTRUE) {
        return ESP_ERR_NO_MEM;
    }
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000)) == 0) {
        ESP_LOGE(TAG, "USB Host library did not start");
        return ESP_ERR_TIMEOUT;
    }

    const hid_host_driver_config_t hid_host_driver_config = {
        .create_background_task = true,
        .task_priority = 5,
        .stack_size = 4096,
        .core_id = 0,
        .callback = hid_host_device_callback,
        .callback_arg = NULL,
    };
    ESP_RETURN_ON_ERROR(hid_host_install(&hid_host_driver_config), TAG, "hid_host_install failed");

    ok = xTaskCreate(hid_event_task, "hid_events", 4096, NULL, 5, NULL);
    if (ok != pdTRUE) {
        return ESP_ERR_NO_MEM;
    }

    ESP_RETURN_ON_ERROR(usb_xinput_host_start(), TAG, "usb_xinput_host_start failed");

    ESP_LOGI(TAG, "USB HID/XInput host ready on GPIO19(D-)/GPIO20(D+). Plug Gamesir receiver.");
    return ESP_OK;
}

bool usb_hid_host_get_state(usb_hid_gamepad_state_t *out)
{
    if (!out || !s_state_lock) {
        return false;
    }
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    *out = s_state;
    xSemaphoreGive(s_state_lock);
    return out->connected;
}
