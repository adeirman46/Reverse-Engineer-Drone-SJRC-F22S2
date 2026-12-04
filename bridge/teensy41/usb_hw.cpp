// USB1 of the Teensy 4.1 (the micro-USB port), started for TinyUSB the way the Teensy core's own usb_init() does
// it (cores/teensy4/usb.c): the 3.0 V regulator, the controller clock and the PHY. The core's USB stack is
// switched off in this build (USB_DISABLED, see build.sh), so the port is all TinyUSB's.
#include <Arduino.h>

#include "bridge.h"

void usb_hw_init(void (*isr)(void))
{
    PMU_REG_3P0 = PMU_REG_3P0_OUTPUT_TRG(0x0F) | PMU_REG_3P0_BO_OFFSET(6) | PMU_REG_3P0_ENABLE_LINREG;
    CCM_CCGR6 |= CCM_CCGR6_USBOH3(CCM_CCGR_ON);  // the USB PLL already runs: the core starts it for every build
    if ((USBPHY1_PWD & (USBPHY_PWD_RXPWDRX | USBPHY_PWD_RXPWDDIFF | USBPHY_PWD_RXPWD1PT1 | USBPHY_PWD_RXPWDENV |
                        USBPHY_PWD_TXPWDV2I | USBPHY_PWD_TXPWDIBIAS | USBPHY_PWD_TXPWDFS)) ||
        (USB1_USBMODE & USB_USBMODE_CM_MASK)) {
        // Still on from the bootloader (just after a firmware load): reset controller and PHY first.
        USBPHY1_CTRL_SET = USBPHY_CTRL_SFTRST;
        USB1_USBCMD |= USB_USBCMD_RST;
        while (USB1_USBCMD & USB_USBCMD_RST) {
        }
        NVIC_CLEAR_PENDING(IRQ_USB1);
        USBPHY1_CTRL_CLR = USBPHY_CTRL_SFTRST;
        delay(25);
    }
    USBPHY1_CTRL_CLR = USBPHY_CTRL_CLKGATE;
    USBPHY1_PWD = 0;
    attachInterruptVector(IRQ_USB1, isr);  // TinyUSB enables it in tusb_init()
}

// The Teensy core's fault handler (startup.c) keeps the core's own USB alive with usb_isr() for 8 s, then restarts
// the board. That USB is not in this build: here the board just restarts after the 8 s.
extern "C" void usb_isr(void)
{
}
