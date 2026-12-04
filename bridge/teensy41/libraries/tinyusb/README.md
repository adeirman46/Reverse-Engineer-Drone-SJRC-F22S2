# TinyUSB for the Teensy 4.1 bridge

A copy of TinyUSB 0.21.0 (MIT license, see `LICENSE`), the same version the ESP32-P4 bridge builds with
(taken from Espressif's esp_tinyusb component). Only the parts the bridge uses are here: the device stack,
the vendor class, the no-RTOS layer and the ChipIdea high-speed driver for the i.MX RT1062. Those files are
unchanged.

Added for the Teensy:
- `src/tusb_config.h`: the settings (one vendor interface at high speed, no data cache maintenance).
- `src/fsl_device_registers.h`: the few NXP register definitions the i.MX RT port needs.
