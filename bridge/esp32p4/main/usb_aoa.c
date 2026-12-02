/*
 * USB side of the bridge: the board poses as an Android phone in accessory mode (Android Open Accessory),
 * which is what the SJRC remote, a USB host, expects at the end of its cable.
 *
 * The remote plugs into the board's USB-C port marked "USB" (not "UART"). It is wired to GPIO24/25, the
 * ESP32-P4's full-speed PHY 0, which belongs to the USB Serial/JTAG (the chip's debug port) by default.
 * At start-up the firmware hands that PHY to the full-speed USB-OTG controller. This is a register setting
 * only: the eFuse is not touched and every reset restores the default.
 *
 * TinyUSB then runs one vendor interface with a bulk IN and a bulk OUT endpoint, like a phone's accessory
 * interface (vendor 0x18D1, product 0x2D00), and answers the accessory requests (GET_PROTOCOL, SEND_STRING,
 * START) the same way as dgx-spark/pindad_gcs/gadget.py on a Raspberry Pi.
 */
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "soc/lp_system_struct.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "device/usbd_pvt.h"

#include "bridge.h"

static const char *TAG = "usb";

#define EP_IN  0x81  // board -> remote: heartbeats and flight messages
#define EP_OUT 0x02  // remote -> board: video, telemetry, status

// Android Open Accessory control requests (vendor type, device recipient)
enum { AOA_GET_PROTOCOL = 51, AOA_SEND_STRING = 52, AOA_START = 53 };
static const char *const AOA_NAMES[] = {"manufacturer", "model", "description", "version", "uri", "serial"};
#define AOA_COUNT (sizeof AOA_NAMES / sizeof AOA_NAMES[0])

static const tusb_desc_device_t s_device = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = 0x00,
    .bDeviceSubClass = 0x00,
    .bDeviceProtocol = 0x00,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0x18D1,   // Google: Android Open Accessory
    .idProduct = 0x2D00,  // accessory mode
    .bcdDevice = 0x0100,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + 9 + 7 + 7)
// one configuration, one interface, bus powered, 500 mA; interface 0: vendor class FF/FF/00 like a phone's accessory
// interface, 2 bulk endpoints, string 4
#define ACCESSORY_CONFIG(packet)                                                    \
    TUD_CONFIG_DESCRIPTOR(1, 1, 0, CONFIG_TOTAL_LEN, 0x00, 500),                   \
    9, TUSB_DESC_INTERFACE, 0, 0, 2, TUSB_CLASS_VENDOR_SPECIFIC, 0xFF, 0x00, 4,     \
    7, TUSB_DESC_ENDPOINT, EP_IN, TUSB_XFER_BULK, U16_TO_U8S_LE(packet), 0,        \
    7, TUSB_DESC_ENDPOINT, EP_OUT, TUSB_XFER_BULK, U16_TO_U8S_LE(packet), 0
static const uint8_t s_config_fs[] = {ACCESSORY_CONFIG(64)};
#if CONFIG_BRIDGE_USB_HIGH_SPEED
static const uint8_t s_config_hs[] = {ACCESSORY_CONFIG(512)};
#endif

static char s_serial[13];
static const char *s_strings[] = {
    (const char[]){0x09, 0x04},     // 0: English (0x0409)
    "Pindad",                       // 1: manufacturer
    "Pindad UGV-UAV bridge",        // 2: product
    s_serial,                       // 3: serial number (the board's MAC address)
    "Android Accessory Interface",  // 4: interface, as on a phone
};

static uint8_t s_rhport;
static uint8_t s_ctrl[256];         // data stage of the accessory requests
static char s_aoa[AOA_COUNT][64];   // what the remote sent with SEND_STRING
static TaskHandle_t s_reenum_task;
static int64_t s_last_reenum_us = -10000000;

bool usb_aoa_connected(void)
{
    return tud_mounted() && !tud_suspended();
}

bool usb_aoa_idle(void)
{
    return tud_vendor_n_write_available(0) > 0;  // the remote has collected the previous transfer
}

// ---------------------------------------------------------------- accessory requests

static void accessory_started(void)
{
    ESP_LOGI(TAG, "Remote asked for accessory mode: manufacturer=\"%s\" model=\"%s\" version=\"%s\"",
             s_aoa[0], s_aoa[1], s_aoa[3]);
    // A phone answers START by reconnecting as an accessory. We already are one, so reconnect once to look the
    // same, but never twice in a row (a remote that sends START every time would otherwise never settle).
    int64_t now = esp_timer_get_time();
    if (now - s_last_reenum_us > 5000000) {
        s_last_reenum_us = now;
        xTaskNotifyGive(s_reenum_task);
    }
}

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *req)
{
    if (req->bmRequestType_bit.type != TUSB_REQ_TYPE_VENDOR) {
        return false;
    }
    if (req->bmRequestType_bit.direction == TUSB_DIR_IN) {
        if (req->bRequest != AOA_GET_PROTOCOL) {
            return false;  // stall
        }
        static const uint8_t version[2] = {2, 0};  // protocol version 2, like Android
        return stage != CONTROL_STAGE_SETUP || tud_control_xfer(rhport, req, (void *)version, sizeof version);
    }
    // host -> device: SEND_STRING, START, and the HID/audio requests of version 2 (accepted, ignored)
    if (stage == CONTROL_STAGE_SETUP) {
        if (req->wLength == 0) {
            return tud_control_status(rhport, req);
        }
        if (req->wLength > sizeof s_ctrl) {
            return false;
        }
        return tud_control_xfer(rhport, req, s_ctrl, req->wLength);
    }
    if (stage == CONTROL_STAGE_ACK) {
        if (req->bRequest == AOA_SEND_STRING && req->wIndex < AOA_COUNT) {
            size_t n = req->wLength < sizeof s_aoa[0] - 1 ? req->wLength : sizeof s_aoa[0] - 1;
            memcpy(s_aoa[req->wIndex], s_ctrl, n);
            s_aoa[req->wIndex][n] = 0;
        } else if (req->bRequest == AOA_START) {
            accessory_started();
        }
    }
    return true;
}

static void reenum_task(void *arg)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(200));  // let the status stage finish
        tud_disconnect();
        vTaskDelay(pdMS_TO_TICKS(500));
        tud_connect();
    }
}

// ---------------------------------------------------------------- data

#if CFG_TUD_API_V0_19_COMPAT
void tud_vendor_rx_cb(uint8_t idx, const uint8_t *buffer, uint16_t bufsize)
#else
void tud_vendor_rx_cb(uint8_t idx, const uint8_t *buffer, uint32_t bufsize)
#endif
{
    (void)idx;
    if (buffer != NULL && bufsize > 0) {
        bridge_from_remote(buffer, bufsize);
    }
}

static bool wait_idle(int64_t deadline_us)
{
    // tud_vendor_n_write_available() is 0 while the previous transfer is still on its way (or not mounted).
    while (tud_vendor_n_write_available(0) == 0) {
        if (!usb_aoa_connected() || esp_timer_get_time() > deadline_us) {
            return false;
        }
        vTaskDelay(1);
    }
    return true;
}

bool usb_aoa_send(const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    const int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    const size_t total = len;
    while (len > 0) {
        // Unbuffered vendor mode: each write is one transfer of up to CONFIG_TINYUSB_VENDOR_EPSIZE bytes.
        if (!wait_idle(deadline)) {
            return false;
        }
        uint32_t n = tud_vendor_n_write(0, data, len);
        if (n == 0) {
            if (esp_timer_get_time() > deadline) {
                return false;
            }
            vTaskDelay(1);
            continue;
        }
        data += n;
        len -= n;
    }
    const size_t packet = tud_speed_get() == TUSB_SPEED_HIGH ? 512 : 64;
    if (total % packet == 0) {
        // A frame filling its last packet exactly gets a zero-length packet, so the remote's read ends with
        // it (Android's accessory driver does the same).
        if (!wait_idle(deadline)) {
            return false;
        }
        if (usbd_edpt_claim(s_rhport, EP_IN) && !usbd_edpt_xfer(s_rhport, EP_IN, NULL, 0, false)) {
            usbd_edpt_release(s_rhport, EP_IN);
        }
    }
    return true;
}

// ---------------------------------------------------------------- start

static void usb_event(tinyusb_event_t *event, void *arg)
{
    (void)arg;
    switch (event->id) {
    case TINYUSB_EVENT_ATTACHED:
        s_rhport = event->rhport;
        ESP_LOGI(TAG, "USB link to the remote: %s speed.", tud_speed_get() == TUSB_SPEED_HIGH ? "high" : "full");
        bridge_remote_state(true);
        break;
    case TINYUSB_EVENT_DETACHED:
    case TINYUSB_EVENT_SUSPENDED:  // the remote switched off or unplugged (VBUS is not monitored here)
        bridge_remote_state(false);
        break;
    case TINYUSB_EVENT_RESUMED:
        bridge_remote_state(usb_aoa_connected());
        break;
    default:
        break;
    }
}

void usb_aoa_start(void)
{
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_BASE);
    snprintf(s_serial, sizeof s_serial, "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

#if !CONFIG_BRIDGE_USB_HIGH_SPEED
    // Give the board's USB-C pins (GPIO24/25 = full-speed PHY 0) to the USB-OTG full-speed controller; the
    // USB Serial/JTAG moves to PHY 1 (GPIO26/27, unused). Software mapping, not the eFuse.
    LP_SYS.usb_ctrl.sw_hw_usb_phy_sel = 1;
    LP_SYS.usb_ctrl.sw_usb_phy_sel = 1;
    gpio_set_drive_capability(GPIO_NUM_24, GPIO_DRIVE_CAP_3);  // as the PHY driver does for its own pins
    gpio_set_drive_capability(GPIO_NUM_25, GPIO_DRIVE_CAP_3);
#endif

    xTaskCreatePinnedToCore(reenum_task, "usb-reenum", 3072, NULL, 5, &s_reenum_task, 0);

#if CONFIG_BRIDGE_USB_HIGH_SPEED
    tinyusb_config_t cfg = TINYUSB_CONFIG_HIGH_SPEED(usb_event, NULL);  // UTMI PHY: the bottom-left USB-A socket (jumper H3 removed)
    cfg.descriptor.high_speed_config = s_config_hs;
#else
    tinyusb_config_t cfg = TINYUSB_CONFIG_FULL_SPEED(usb_event, NULL);
#endif
    // Core 1 to itself, above the network (lwIP 18, Ethernet 15, both on core 0): an OUT transfer is re-armed
    // at once, so the remote's video is never refused (a refused full-speed OUT packet costs a whole retry).
    cfg.task.priority = 21;
    cfg.task.xCoreID = 1;
    cfg.descriptor.device = &s_device;
    cfg.descriptor.string = s_strings;
    cfg.descriptor.string_count = sizeof s_strings / sizeof s_strings[0];
    cfg.descriptor.full_speed_config = s_config_fs;
    ESP_ERROR_CHECK(tinyusb_driver_install(&cfg));
#if CONFIG_BRIDGE_USB_HIGH_SPEED
    ESP_LOGI(TAG, "Posing as the phone at high speed: remote on the bottom-left USB-A socket (jumper H3 off, OTG adapter, "
             "5 V wire cut).");
#else
    ESP_LOGI(TAG, "Posing as the phone: plug the remote into the board's USB-C port marked USB (not UART).");
#endif
}
