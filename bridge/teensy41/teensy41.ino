// Pindad UGV-UAV USB bridge on a Teensy 4.1: the remote on the micro-USB port, the ground station over Ethernet.
// The work is in bridge.cpp (relay, heartbeats, network) and usb_aoa.c (the phone the remote expects).
// Build and load with build.sh and flash.sh (see README.md).
#include "bridge.h"

#if !defined(USB_DISABLED)
#error "Build with build.sh: the micro-USB port belongs to the bridge, so the Teensy core's USB must be off (USB_DISABLED)."
#endif

void setup()
{
    bridge_setup();
}

void loop()
{
    bridge_loop();
}
