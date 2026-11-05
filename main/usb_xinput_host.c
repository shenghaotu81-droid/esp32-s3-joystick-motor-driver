#include "usb_xinput_host.h"

#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "usb/usb_helpers.h"
#include "usb/usb_host.h"

#include "usb_hid_host.h"

static const char *TAG = "usb_xinput";

#define XINPUT_IF_CLASS       0xFF
#define XINPUT_IF_SUBCLASS    0x5D
#define XINPUT_IF_PROTOCOL    0x01   /* wired / most 2.4G Xbox360 clones */
#define XINPUT_REPORT_LEN     20
#define XINPUT_CLIENT_EVENTS  5

/* LED: player-1 blink then solid — wakes reporting on many clones */
static const uint8_t s_led_init[] = {0x01, 0x03, 0x02};

typedef struct {
    usb_host_client_handle_t client;
    usb_device_handle_t dev;
    uint8_t dev_addr;
    uint8_t iface_num;
    uint8_t ep_in;
    uint8_t ep_out;
    uint16_t ep_in_mps;
    uint16_t ep_out_mps;
    uint16_t vid;
    uint16_t pid;
    usb_transfer_t *xfer_in;
    usb_transfer_t *xfer_out;
    bool claimed;
    bool led_sent;
} xinput_dev_t;

static xinput_dev_t s_dev;
static SemaphoreHandle_t s_lock;
static volatile uint8_t s_pending_open_addr;
static volatile bool s_pending_gone;

static uint8_t xinput_dpad_to_hat(uint8_t buttons_lo)
{
    const bool u = (buttons_lo & 0x01) != 0;
    const bool d = (buttons_lo & 0x02) != 0;
    const bool l = (buttons_lo & 0x04) != 0;
    const bool r = (buttons_lo & 0x08) != 0;

    if (u && r) {
        return 1;
    }
    if (d && r) {
        return 3;
    }
    if (d && l) {
        return 5;
    }
    if (u && l) {
        return 7;
    }
    if (u) {
        return 0;
    }
    if (r) {
        return 2;
    }
    if (d) {
        return 4;
    }
    if (l) {
        return 6;
    }
    return 8;
}

static void decode_xinput_report(const uint8_t *data, size_t len, usb_hid_gamepad_state_t *out)
{
    memset(out, 0, sizeof(*out));
    out->hat = 8;
    out->connected = true;
    out->vid = s_dev.vid;
    out->pid = s_dev.pid;

    if (len > sizeof(out->raw)) {
        len = sizeof(out->raw);
    }
    memcpy(out->raw, data, len);
    out->raw_len = len;

    /* Status / LED ACKs are short; pad data is type=0 length=0x14 */
    if (len < XINPUT_REPORT_LEN || data[0] != 0x00 || data[1] != 0x14) {
        return;
    }

    const uint8_t b2 = data[2];
    const uint8_t b3 = data[3];
    out->hat = xinput_dpad_to_hat(b2);

    if (b3 & 0x10) {
        out->buttons |= (1u << 0); /* A */
    }
    if (b3 & 0x20) {
        out->buttons |= (1u << 1); /* B */
    }
    if (b3 & 0x40) {
        out->buttons |= (1u << 2); /* X */
    }
    if (b3 & 0x80) {
        out->buttons |= (1u << 3); /* Y */
    }
    if (b3 & 0x01) {
        out->buttons |= (1u << 4); /* LB */
    }
    if (b3 & 0x02) {
        out->buttons |= (1u << 5); /* RB */
    }
    if (b3 & 0x04) {
        out->buttons |= (1u << 8); /* Guide */
    }
    if (b2 & 0x10) {
        out->buttons |= (1u << 7); /* Start */
    }
    if (b2 & 0x20) {
        out->buttons |= (1u << 6); /* Back */
    }
    if (b2 & 0x40) {
        out->buttons |= (1u << 9); /* L thumb */
    }
    if (b2 & 0x80) {
        out->buttons |= (1u << 10); /* R thumb */
    }

    out->z = data[4];  /* LT */
    out->rz = data[5]; /* RT */
    out->x = (int16_t)(data[6] | ((uint16_t)data[7] << 8));
    out->y = (int16_t)(data[8] | ((uint16_t)data[9] << 8));
    out->rx = (int16_t)(data[10] | ((uint16_t)data[11] << 8));
    out->ry = (int16_t)(data[12] | ((uint16_t)data[13] << 8));
}

static void xinput_teardown_locked(void)
{
    if (s_dev.claimed && s_dev.dev) {
        if (s_dev.ep_in) {
            (void)usb_host_endpoint_halt(s_dev.dev, s_dev.ep_in);
            (void)usb_host_endpoint_flush(s_dev.dev, s_dev.ep_in);
            (void)usb_host_endpoint_clear(s_dev.dev, s_dev.ep_in);
        }
        if (s_dev.ep_out) {
            (void)usb_host_endpoint_halt(s_dev.dev, s_dev.ep_out);
            (void)usb_host_endpoint_flush(s_dev.dev, s_dev.ep_out);
            (void)usb_host_endpoint_clear(s_dev.dev, s_dev.ep_out);
        }
        (void)usb_host_interface_release(s_dev.client, s_dev.dev, s_dev.iface_num);
        s_dev.claimed = false;
    }
    if (s_dev.xfer_in) {
        (void)usb_host_transfer_free(s_dev.xfer_in);
        s_dev.xfer_in = NULL;
    }
    if (s_dev.xfer_out) {
        (void)usb_host_transfer_free(s_dev.xfer_out);
        s_dev.xfer_out = NULL;
    }
    if (s_dev.dev) {
        (void)usb_host_device_close(s_dev.client, s_dev.dev);
        s_dev.dev = NULL;
    }
    s_dev.dev_addr = 0;
    s_dev.led_sent = false;
}

static void transfer_in_cb(usb_transfer_t *xfer)
{
    if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
        usb_hid_gamepad_state_t state;
        decode_xinput_report(xfer->data_buffer, xfer->actual_num_bytes, &state);
        if (state.raw_len >= XINPUT_REPORT_LEN && state.raw[0] == 0x00 && state.raw[1] == 0x14) {
            usb_hid_host_publish_state(&state);
        }
        if (usb_host_transfer_submit(xfer) != ESP_OK) {
            ESP_LOGW(TAG, "resubmit IN failed");
        }
        return;
    }
    if (xfer->status == USB_TRANSFER_STATUS_NO_DEVICE ||
        xfer->status == USB_TRANSFER_STATUS_CANCELED) {
        return;
    }
    ESP_LOGW(TAG, "IN transfer status=%d", (int)xfer->status);
    if (usb_host_transfer_submit(xfer) != ESP_OK) {
        ESP_LOGW(TAG, "resubmit IN after error failed");
    }
}

static void transfer_out_cb(usb_transfer_t *xfer)
{
    if (xfer->status != USB_TRANSFER_STATUS_COMPLETED) {
        ESP_LOGW(TAG, "OUT transfer status=%d", (int)xfer->status);
    } else {
        ESP_LOGI(TAG, "LED init sent");
    }
}

static bool find_xinput_interface(const usb_config_desc_t *cfg,
                                  uint8_t *iface_num,
                                  const usb_ep_desc_t **ep_in,
                                  const usb_ep_desc_t **ep_out)
{
    int offset = 0;
    const usb_intf_desc_t *intf =
        (const usb_intf_desc_t *)usb_parse_next_descriptor_of_type(
            (const usb_standard_desc_t *)cfg, cfg->wTotalLength,
            USB_B_DESCRIPTOR_TYPE_INTERFACE, &offset);

    while (intf) {
        if (intf->bInterfaceClass == XINPUT_IF_CLASS &&
            intf->bInterfaceSubClass == XINPUT_IF_SUBCLASS &&
            intf->bInterfaceProtocol == XINPUT_IF_PROTOCOL) {
            const usb_ep_desc_t *in = NULL;
            const usb_ep_desc_t *out = NULL;
            int ep_offset = offset;
            for (int i = 0; i < intf->bNumEndpoints; i++) {
                const usb_ep_desc_t *ep =
                    usb_parse_endpoint_descriptor_by_index(intf, i, cfg->wTotalLength, &ep_offset);
                if (!ep) {
                    break;
                }
                if ((ep->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK) != USB_BM_ATTRIBUTES_XFER_INT) {
                    continue;
                }
                if (USB_EP_DESC_GET_EP_DIR(ep)) {
                    in = ep;
                } else {
                    out = ep;
                }
            }
            if (in) {
                *iface_num = intf->bInterfaceNumber;
                *ep_in = in;
                *ep_out = out;
                return true;
            }
        }
        intf = (const usb_intf_desc_t *)usb_parse_next_descriptor_of_type(
            (const usb_standard_desc_t *)intf, cfg->wTotalLength,
            USB_B_DESCRIPTOR_TYPE_INTERFACE, &offset);
    }
    return false;
}

static esp_err_t xinput_open_device(uint8_t addr)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_dev.dev) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }

    usb_device_handle_t dev = NULL;
    esp_err_t err = usb_host_device_open(s_dev.client, addr, &dev);
    if (err != ESP_OK) {
        xSemaphoreGive(s_lock);
        return err;
    }

    const usb_device_desc_t *dev_desc = NULL;
    const usb_config_desc_t *cfg = NULL;
    err = usb_host_get_device_descriptor(dev, &dev_desc);
    if (err != ESP_OK) {
        goto fail_close;
    }
    err = usb_host_get_active_config_descriptor(dev, &cfg);
    if (err != ESP_OK) {
        goto fail_close;
    }

    uint8_t iface_num = 0;
    const usb_ep_desc_t *ep_in = NULL;
    const usb_ep_desc_t *ep_out = NULL;
    if (!find_xinput_interface(cfg, &iface_num, &ep_in, &ep_out)) {
        ESP_LOGI(TAG, "addr=%u VID=0x%04X PID=0x%04X: no XInput iface (HID-only)",
                 addr, dev_desc->idVendor, dev_desc->idProduct);
        err = ESP_ERR_NOT_FOUND;
        goto fail_close;
    }

    err = usb_host_interface_claim(s_dev.client, dev, iface_num, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "claim iface %u failed: %s", iface_num, esp_err_to_name(err));
        goto fail_close;
    }

    s_dev.dev = dev;
    s_dev.dev_addr = addr;
    s_dev.iface_num = iface_num;
    s_dev.ep_in = ep_in->bEndpointAddress;
    s_dev.ep_in_mps = USB_EP_DESC_GET_MPS(ep_in);
    s_dev.ep_out = ep_out ? ep_out->bEndpointAddress : 0;
    s_dev.ep_out_mps = ep_out ? USB_EP_DESC_GET_MPS(ep_out) : 0;
    s_dev.vid = dev_desc->idVendor;
    s_dev.pid = dev_desc->idProduct;
    s_dev.claimed = true;
    s_dev.led_sent = false;

    err = usb_host_transfer_alloc(s_dev.ep_in_mps, 0, &s_dev.xfer_in);
    if (err != ESP_OK) {
        goto fail_teardown;
    }
    if (s_dev.ep_out) {
        err = usb_host_transfer_alloc(s_dev.ep_out_mps, 0, &s_dev.xfer_out);
        if (err != ESP_OK) {
            goto fail_teardown;
        }
    }

    ESP_LOGI(TAG,
             "XInput connected addr=%u iface=%u VID=0x%04X PID=0x%04X IN=0x%02X OUT=0x%02X",
             addr, iface_num, s_dev.vid, s_dev.pid, s_dev.ep_in, s_dev.ep_out);

    if (s_dev.xfer_out && s_dev.ep_out) {
        memcpy(s_dev.xfer_out->data_buffer, s_led_init, sizeof(s_led_init));
        s_dev.xfer_out->num_bytes = sizeof(s_led_init);
        s_dev.xfer_out->device_handle = s_dev.dev;
        s_dev.xfer_out->bEndpointAddress = s_dev.ep_out;
        s_dev.xfer_out->callback = transfer_out_cb;
        s_dev.xfer_out->context = NULL;
        s_dev.xfer_out->timeout_ms = 1000;
        err = usb_host_transfer_submit(s_dev.xfer_out);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "LED init submit failed: %s", esp_err_to_name(err));
        } else {
            s_dev.led_sent = true;
        }
    }

    s_dev.xfer_in->num_bytes = s_dev.ep_in_mps;
    s_dev.xfer_in->device_handle = s_dev.dev;
    s_dev.xfer_in->bEndpointAddress = s_dev.ep_in;
    s_dev.xfer_in->callback = transfer_in_cb;
    s_dev.xfer_in->context = NULL;
    s_dev.xfer_in->timeout_ms = 0;
    err = usb_host_transfer_submit(s_dev.xfer_in);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "IN submit failed: %s", esp_err_to_name(err));
        goto fail_teardown;
    }

    xSemaphoreGive(s_lock);
    return ESP_OK;

fail_teardown:
    xinput_teardown_locked();
    xSemaphoreGive(s_lock);
    return err;

fail_close:
    (void)usb_host_device_close(s_dev.client, dev);
    xSemaphoreGive(s_lock);
    return err;
}

static void xinput_client_event_cb(const usb_host_client_event_msg_t *event, void *arg)
{
    (void)arg;
    switch (event->event) {
    case USB_HOST_CLIENT_EVENT_NEW_DEV:
        ESP_LOGI(TAG, "new device addr=%u", event->new_dev.address);
        s_pending_open_addr = event->new_dev.address;
        break;
    case USB_HOST_CLIENT_EVENT_DEV_GONE:
        if (s_dev.dev == event->dev_gone.dev_hdl) {
            s_pending_gone = true;
        }
        break;
    default:
        break;
    }
}

static void xinput_client_task(void *arg)
{
    (void)arg;
    const usb_host_client_config_t cfg = {
        .is_synchronous = false,
        .max_num_event_msg = XINPUT_CLIENT_EVENTS,
        .async = {
            .client_event_callback = xinput_client_event_cb,
            .callback_arg = NULL,
        },
    };
    ESP_ERROR_CHECK(usb_host_client_register(&cfg, &s_dev.client));
    ESP_LOGI(TAG, "XInput client ready (looks for iface FF/5D/01)");

    while (true) {
        (void)usb_host_client_handle_events(s_dev.client, pdMS_TO_TICKS(100));

        if (s_pending_gone) {
            s_pending_gone = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            ESP_LOGI(TAG, "XInput disconnected");
            xinput_teardown_locked();
            xSemaphoreGive(s_lock);
            usb_hid_gamepad_state_t cleared = {0};
            cleared.hat = 8;
            usb_hid_host_publish_state(&cleared);
        }

        uint8_t addr = s_pending_open_addr;
        if (addr != 0) {
            s_pending_open_addr = 0;
            esp_err_t err = xinput_open_device(addr);
            if (err == ESP_ERR_NOT_FOUND) {
                ESP_LOGD(TAG, "addr=%u ignored (not XInput)", addr);
            } else if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
                ESP_LOGW(TAG, "open addr=%u failed: %s", addr, esp_err_to_name(err));
            }
        }
    }
}

esp_err_t usb_xinput_host_start(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) {
            return ESP_ERR_NO_MEM;
        }
    }
    memset(&s_dev, 0, sizeof(s_dev));

    BaseType_t ok = xTaskCreatePinnedToCore(xinput_client_task, "xinput", 4096, NULL, 5, NULL, 0);
    if (ok != pdTRUE) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
