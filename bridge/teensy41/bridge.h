// Pindad UGV-UAV USB bridge on a Teensy 4.1: shared declarations.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BRIDGE_VERSION  "1.0"
#define BRIDGE_TCP_PORT 9000  // the ground station
#define BRIDGE_LOG_PORT 9001  // the log, for nc / telnet

// usb_aoa.c: the board poses as an Android phone in accessory mode on its micro-USB port. Nothing here waits.
void usb_aoa_start(const char *serial);
void usb_aoa_task(void);  // from loop(): TinyUSB's work, the accessory reconnect
bool usb_aoa_connected(void);
bool usb_aoa_high_speed(void);
bool usb_aoa_idle(void);  // no transfer waiting for the remote to collect it
// Starts one transfer to the remote (at most 4 KB) when idle, like a phone's write(); returns the bytes it took.
size_t usb_aoa_write(const uint8_t *data, size_t len);
bool usb_aoa_zlp(void);   // a zero-length packet, when idle

// usb_hw.cpp: clocks, regulator and PHY of USB1, and its interrupt.
void usb_hw_init(void (*isr)(void));

// bridge.cpp
void bridge_setup(void);
void bridge_loop(void);
void bridge_from_remote(const uint8_t *data, size_t len);
void bridge_remote_state(bool connected);
void blog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));  // the log: pin 1 and TCP 9001

#ifdef __cplusplus
}
#endif
