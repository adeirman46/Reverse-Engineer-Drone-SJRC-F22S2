// TinyUSB settings for the Pindad UGV-UAV bridge on a Teensy 4.1 (i.MX RT1062): the board poses as an Android
// phone in accessory mode on USB1, its micro-USB port, at high speed. The vendor settings are the ESP32-P4 bridge's
// (bridge/esp32p4/sdkconfig.defaults).
#pragma once

#define CFG_TUSB_MCU               OPT_MCU_MIMXRT1XXX
#define CFG_TUSB_OS                OPT_OS_NONE  // no RTOS: loop() calls tud_task()
#define CFG_TUSB_DEBUG             0

#define CFG_TUSB_RHPORT0_MODE      (OPT_MODE_DEVICE | OPT_MODE_HIGH_SPEED)
#define CFG_TUD_ENABLED            1
#define CFG_TUD_MAX_SPEED          OPT_MODE_HIGH_SPEED
#define CFG_TUD_ENDPOINT0_SIZE     64

// Every buffer the USB controller reads or writes is a static variable, which the Teensy core keeps in DTCM: the
// controller reaches DTCM directly, past the data cache, so no cache maintenance is needed (or wanted).
#define CFG_TUD_MEM_DCACHE_ENABLE  0
#define CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_ALIGN         __attribute__((aligned(32)))

// One vendor interface (the accessory interface), unbuffered: each transfer goes straight to tud_vendor_rx_cb(),
// and each tud_vendor_write() is one transfer of up to 4 KB to the remote.
#define CFG_TUD_VENDOR             1
#define CFG_TUD_VENDOR_RX_BUFSIZE  0
#define CFG_TUD_VENDOR_TX_BUFSIZE  0
#define CFG_TUD_VENDOR_EPSIZE      4096
