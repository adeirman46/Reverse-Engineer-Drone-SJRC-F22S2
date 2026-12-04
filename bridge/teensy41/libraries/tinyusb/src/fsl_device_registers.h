// Stand-in for NXP's fsl_device_registers.h: only what TinyUSB's i.MX RT port (common/tusb_mcu.h,
// portable/chipidea/ci_hs/ci_hs_imxrt.h) uses. The Teensy core has its own register names (imxrt.h); this file
// does not include them, so the two never meet.
#pragma once

#include <stdint.h>

#define USB1_BASE     0x402E0000u  // USB_OTG1: the micro-USB port
#define USB2_BASE     0x402E0200u  // USB_OTG2: the 5-pin USB host header (not used)
#define USB_OTG1_IRQn 113
#define USB_OTG2_IRQn 112

typedef int IRQn_Type;

static inline void NVIC_EnableIRQ(IRQn_Type irq)
{
    ((volatile uint32_t *)0xE000E100u)[(uint32_t)irq >> 5] = 1u << ((uint32_t)irq & 31u);  // NVIC_ISERn
}

static inline void NVIC_DisableIRQ(IRQn_Type irq)
{
    ((volatile uint32_t *)0xE000E180u)[(uint32_t)irq >> 5] = 1u << ((uint32_t)irq & 31u);  // NVIC_ICERn
    __asm volatile("dsb 0xF\n\tisb 0xF" ::: "memory");
}
