# Teensy 4.1 bridge (second drone)

The same bridge as the ESP32-P4 board (`../esp32p4`): the Teensy poses as the phone the SJRC remote expects
(Android Open Accessory, USB high speed) and relays everything to the ground station over Ethernet, TCP 9000.
Same rules: it sends the remote's heartbeats itself, never sends frame types 18 and 20, serves one ground
station at a time, and pauses video when the drone's messages stop arriving.

**Status (2026-12-03):** works with the real remote and drone. With remote #2 on the micro-USB and the Teensy's
Ethernet straight into the DGX, `./run-gui.sh --teensy` connected:
- the drone's flight controller answered;
- the H265 1280×720 video came at 439 KB/s (the remote's full rate), with nothing lost or dropped;
- take-off from the window started the motors.

Before that, with the DGX playing the remote over USB, `tools/bridge_test.py --usb-only` passed everything:
- the accessory handshake and reconnection;
- heartbeats (types 1 and 5, correct XOR and frame numbers);
- 21.7 MB/s over USB from the "remote" into the bridge, with no Ethernet cable.

## Wiring

```
remote #2 (USB-C) ──USB-C to micro-USB data cable──► Teensy 4.1 micro-USB   (the remote powers it)
Teensy 4.1 Ethernet pins ──kit ribbon cable──► MagJack board ──Ethernet──┐
ESP32-P4 board (remote #1) ──Ethernet────────────────────────────────────┼── switch ──Ethernet── DGX
```

- **Teensy 4.1 with the Ethernet chip.** PJRC also sold a version without it ("NE").
- **PJRC Ethernet kit.** Solder the MagJack, the header and the capacitor on the kit board, and the 2×3 header on
  the Teensy's six Ethernet pads. Join them with the kit's ribbon cable, turned as in PJRC's photos.
- **The remote goes into the micro-USB port**, through a USB-C to micro-USB *data* cable (or the OTG adapter plus
  a USB-A to micro-USB cable). It is a normal device port: no jumper and no cut wire. The remote powers the Teensy.
- **Not the 5-pin USB host header**: that one is a host port, like the remote.
- **No second 5 V supply on VIN** while the remote powers the board, unless the VIN–VUSB pads on the back are cut.
- **Log, optional:** a 3.3 V USB-serial adapter, Teensy pin 1 (TX1) to its RX, GND to GND, 115200 baud.

## Network

Fixed address **192.168.50.3/24** (the ESP32-P4 bridge is .2, the DGX port .1), no DHCP. The DGX has one
Ethernet port, so a small switch joins it with both bridges; the Teensy alone can also go straight into the DGX.

```bash
cd dgx-spark
./run-gui.sh --esp32p4    # drone 1: the ESP32-P4 bridge (192.168.50.2)
./run-gui.sh --teensy     # drone 2: the Teensy bridge (192.168.50.3), in a second window
nc -d 192.168.50.3 9001   # the Teensy's log
```
(`-d` keeps nc from closing its sending side when its input ends, as it does in a script; the bridge would take
that as the reader leaving.)

The log has a status line every 15 s: remote and ground station connected or waiting, Ethernet link, video,
KB/s from the remote, frames and transfers to the remote, and anything dropped.
The LED (pin 13) is on while the remote is connected and blinks while the bridge waits for it.

## Build and load

Tools (on the DGX, without root): arduino-cli 1.6.0 and Teensyduino 1.62 under `~/drone-re/tools/arduino`.

```bash
./build.sh   # build/teensy41.ino.hex
./flash.sh   # opens the Teensy Loader with it; then press the button on the Teensy
python3 ../../tools/bridge_test.py --usb-only   # with the Teensy on a DGX USB-C port: the DGX plays the remote
```
(`bridge_test.py` needs pyusb: `~/drone-re/tools/esptool-venv/bin/python` has it.)

To load: unplug the Teensy from the remote, plug it into a DGX USB-C port with the same cable, run `./flash.sh`,
press the Teensy's button, then plug it back into the remote. The firmware has no USB serial port the loader could
use to restart it, hence the button. The loader needs `/etc/udev/rules.d/00-teensy.rules` (already on our DGX).

## How it is built

- `usb_aoa.c`: the phone, with TinyUSB 0.21.0 (`libraries/tinyusb`, the version the ESP32-P4 bridge uses) on
  USB1, the micro-USB port. The same descriptors and accessory answers as the ESP32-P4 bridge.
- `usb_hw.cpp`: starts USB1's regulator, clock and PHY the way the Teensy core does.
- `bridge.cpp`: the relay, heartbeats, video rule, network (NativeEthernet, MIT license) and log. No RTOS:
  `loop()` gives each part its turn, and nothing waits.
- `build.sh` turns the Teensy core's own USB off (`USB_DISABLED`), so the port is all TinyUSB's. `core_fix.h`
  adds a declaration the core misses in that mode.
- NativeEthernet's `begin()` with a fixed address waits forever for a cable. The bridge starts the stack another
  way and sets the address itself, so the remote is answered with or without a cable.
- QNEthernet would also do, but it is AGPL-3.0, which does not fit this repository's Apache-2.0 license.
