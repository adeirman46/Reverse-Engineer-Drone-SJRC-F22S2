/*
 * USB side of the bridge: the Teensy poses as an Android phone in accessory mode (Android Open Accessory), which is
 * what the SJRC remote, a USB host, expects at the end of its cable. The remote plugs into the Teensy's micro-USB
 * port (USB1, high speed); the Teensy core's own USB stack is switched off (USB_DISABLED) and TinyUSB runs the port.
 *
 * Same descriptors and answers as the ESP32-P4 bridge (bridge/esp32p4/main/usb_aoa.c) and gadget.py: one vendor
 * interface with a bulk IN and a bulk OUT endpoint, like a phone's accessory interface (vendor 0x18D1, product
 * 0x2D00), and the accessory requests GET_PROTOCOL, SEND_STRING and START.
 * No RTOS: everything here runs from usb_aoa_task() in loop(), and nothing waits.
 */
#include <string.h>

#include "bridge.h"
#include "tusb.h"  // first: arduino-cli finds the tinyusb library by this name
#include "device/usbd_pvt.h"

#define EP_IN  0x81  // board -> remote: heartbeats and flight messages
#define EP_OUT 0x02  // remote -> board: video, telemetry, status

extern volatile uint32_t systick_millis_count;  // the Teensy core's millis()

// Android Open Accessory control requests (vendor type, device recipient)
enum { AOA_GET_PROTOCOL = 51, AOA_SEND_STRING = 52, AOA_START = 53 };
#define AOA_COUNT 6  // manufacturer, model, description, version, uri, serial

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

static const tusb_desc_device_qualifier_t s_qualifier = {
    .bLength = sizeof(tusb_desc_device_qualifier_t),
    .bDescriptorType = TUSB_DESC_DEVICE_QUALIFIER,
    .bcdUSB = 0x0200,
    .bDeviceClass = 0x00,
    .bDeviceSubClass = 0x00,
    .bDeviceProtocol = 0x00,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .bNumConfigurations = 1,
    .bReserved = 0,
};

#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + 9 + 7 + 7)
// one configuration, one interface, bus powered, 500 mA; interface 0: vendor class FF/FF/00 like a phone's accessory
// interface, 2 bulk endpoints, string 4
#define ACCESSORY_CONFIG(packet)                                                    \
    TUD_CONFIG_DESCRIPTOR(1, 1, 0, CONFIG_TOTAL_LEN, 0x00, 500),                   \
    9, TUSB_DESC_INTERFACE, 0, 0, 2, TUSB_CLASS_VENDOR_SPECIFIC, 0xFF, 0x00, 4,     \
    7, TUSB_DESC_ENDPOINT, EP_IN, TUSB_XFER_BULK, U16_TO_U8S_LE(packet), 0,        \
    7, TUSB_DESC_ENDPOINT, EP_OUT, TUSB_XFER_BULK, U16_TO_U8S_LE(packet), 0
static const uint8_t s_config_hs[] = {ACCESSORY_CONFIG(512)};
static const uint8_t s_config_fs[] = {ACCESSORY_CONFIG(64)};
static uint8_t s_config_other[CONFIG_TOTAL_LEN];

static char s_serial[13];
static const char *const s_strings[] = {
    NULL,                           // 0: languages, see tud_descriptor_string_cb()
    "Pindad",                       // 1: manufacturer
    "Pindad UGV-UAV bridge",        // 2: product
    s_serial,                       // 3: serial number (the Teensy's Ethernet MAC address)
    "Android Accessory Interface",  // 4: interface, as on a phone
};
static uint16_t s_string_desc[1 + 40];

static uint8_t s_ctrl[256];             // data stage of the accessory requests
static char s_aoa[AOA_COUNT][64];       // what the remote sent with SEND_STRING
static enum { REENUM_NONE, REENUM_WAIT, REENUM_OFF } s_reenum;
static uint32_t s_reenum_at, s_last_reenum;
static bool s_reenum_done;

static uint32_t now_ms(void)
{
    return systick_millis_count;
}

uint32_t tusb_time_millis_api(void)
{
    return now_ms();
}

bool usb_aoa_connected(void)
{
    return tud_mounted() && !tud_suspended();
}

bool usb_aoa_high_speed(void)
{
    return tud_speed_get() == TUSB_SPEED_HIGH;
}

bool usb_aoa_idle(void)
{
    return tud_vendor_n_write_available(0) > 0;  // the remote has collected the previous transfer
}

size_t usb_aoa_write(const uint8_t *data, size_t len)
{
    if (len == 0 || !usb_aoa_connected() || !usb_aoa_idle()) {
        return 0;
    }
    return tud_vendor_n_write(0, data, (uint32_t)len);  // unbuffered: one transfer of up to CFG_TUD_VENDOR_EPSIZE
}

bool usb_aoa_zlp(void)
{
    if (!usb_aoa_connected() || !usb_aoa_idle() || !usbd_edpt_claim(0, EP_IN)) {
        return false;
    }
    if (!usbd_edpt_xfer(0, EP_IN, NULL, 0, false)) {
        usbd_edpt_release(0, EP_IN);
        return false;
    }
    return true;
}

// ---------------------------------------------------------------- descriptors

uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&s_device;
}

uint8_t const *tud_descriptor_device_qualifier_cb(void)
{
    return (uint8_t const *)&s_qualifier;
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return usb_aoa_high_speed() ? s_config_hs : s_config_fs;
}

uint8_t const *tud_descriptor_other_speed_configuration_cb(uint8_t index)
{
    (void)index;
    memcpy(s_config_other, usb_aoa_high_speed() ? s_config_fs : s_config_hs, CONFIG_TOTAL_LEN);
    s_config_other[1] = TUSB_DESC_OTHER_SPEED_CONFIG;
    return s_config_other;
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    size_t n;
    if (index == 0) {
        s_string_desc[1] = 0x0409;  // English
        n = 1;
    } else if (index < sizeof s_strings / sizeof s_strings[0]) {
        const char *s = s_strings[index];
        n = strlen(s);
        if (n > sizeof s_string_desc / 2 - 1) {
            n = sizeof s_string_desc / 2 - 1;
        }
        for (size_t i = 0; i < n; i++) {
            s_string_desc[1 + i] = (uint8_t)s[i];
        }
    } else {
        return NULL;
    }
    s_string_desc[0] = (uint16_t)(TUSB_DESC_STRING << 8 | (2 * n + 2));
    return s_string_desc;
}

// ---------------------------------------------------------------- accessory requests

static void accessory_started(void)
{
    blog("Remote asked for accessory mode: manufacturer=\"%s\" model=\"%s\" version=\"%s\"", s_aoa[0], s_aoa[1],
         s_aoa[3]);
    // A phone answers START by reconnecting as an accessory. We already are one, so reconnect once to look the
    // same, but never twice in a row (a remote that sends START every time would otherwise never settle).
    if (!s_reenum_done || now_ms() - s_last_reenum > 5000) {
        s_reenum_done = true;
        s_last_reenum = now_ms();
        s_reenum = REENUM_WAIT;
        s_reenum_at = now_ms();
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

// ---------------------------------------------------------------- data and link state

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

void tud_mount_cb(void)
{
    blog("USB link to the remote: %s speed.", usb_aoa_high_speed() ? "high" : "full");
    bridge_remote_state(true);
}

void tud_umount_cb(void)
{
    bridge_remote_state(false);
}

void tud_suspend_cb(bool remote_wakeup_en)
{
    (void)remote_wakeup_en;
    bridge_remote_state(false);
}

void tud_resume_cb(void)
{
    bridge_remote_state(usb_aoa_connected());
}

// ---------------------------------------------------------------- start, task

static void usb1_isr(void)
{
    tud_int_handler(0);
}

void usb_aoa_start(const char *serial)
{
    strncpy(s_serial, serial, sizeof s_serial - 1);
    usb_hw_init(usb1_isr);
    const tusb_rhport_init_t init = {.role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_HIGH};
    if (!tusb_init(0, &init)) {
        blog("USB did not start: the remote cannot connect until the next reset.");
        return;
    }
    blog("Posing as the phone at high speed: remote on the micro-USB port.");
}

void usb_aoa_task(void)
{
    tud_task();
    switch (s_reenum) {
    case REENUM_WAIT:  // let the status stage of START finish
        if (now_ms() - s_reenum_at >= 200) {
            tud_disconnect();
            s_reenum = REENUM_OFF;
            s_reenum_at = now_ms();
        }
        break;
    case REENUM_OFF:
        if (now_ms() - s_reenum_at >= 500) {
            tud_connect();
            s_reenum = REENUM_NONE;
        }
        break;
    default:
        break;
    }
}
