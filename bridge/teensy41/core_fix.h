// Put in front of every file the build compiles (build.sh: -include). Teensyduino 1.62's yield.cpp calls
// serialEvent() also in a build without the core's USB (USB_DISABLED), where usb_serial.h no longer declares it.
// The call never runs in such a build; it only needs the declaration (the same one usb_serial.h has).
#ifndef __ASSEMBLER__
#ifdef __cplusplus
extern "C" void serialEvent(void) __attribute__((weak));
#else
extern void serialEvent(void) __attribute__((weak));
#endif
#endif
