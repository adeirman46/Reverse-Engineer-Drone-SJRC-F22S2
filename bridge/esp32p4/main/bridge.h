// Pindad UGV-UAV USB bridge on an ESP32-P4: shared declarations.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BRIDGE_VERSION  "1.0"
#define BRIDGE_TCP_PORT 9000

// usb_aoa.c: the board poses as an Android phone in accessory mode on its "USB" USB-C port.
void usb_aoa_start(void);
bool usb_aoa_connected(void);
bool usb_aoa_idle(void);  // no transfer waiting for the remote to collect it
// One USB transfer per call, like a phone's write(); false if the remote is gone or the time ran out.
bool usb_aoa_send(const uint8_t *data, size_t len, uint32_t timeout_ms);

// net.c: Ethernet with an address from the router (DHCP).
void net_start(void);
bool net_ip(char *buf, size_t len);  // false while there is no address

// main.c, called from the USB task.
void bridge_from_remote(const uint8_t *data, size_t len);
void bridge_remote_state(bool connected);
