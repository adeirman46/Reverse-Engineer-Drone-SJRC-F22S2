# USB bridge for the remote

The SJRC remote is a USB **host** that expects an Android phone (Android Open Accessory). The DGX Spark's USB
ports are host-only too, so the remote cannot plug into it directly. A bridge board poses as the phone and
relays everything over Ethernet, on TCP port 9000. One board per remote, that is one per drone:

```
 drone 1 ))) remote #1 ──USB──► ESP32-P4 board 192.168.50.2 ──Ethernet──┐
                                                                        ├── switch ──Ethernet── DGX Spark 192.168.50.1
 drone 2 ))) remote #2 ──USB──► Teensy 4.1     192.168.50.3 ──Ethernet──┘   one ground-station window per drone
```

Both boards behave the same:
- they send the remote's heartbeats themselves;
- they serve one ground station at a time;
- they pause the video when the drone's messages stop arriving;
- they never send frame types 18 and 20 (power, relay firmware upgrade).

| Board | Folder | Status (2026-12-03) |
| --- | --- | --- |
| **ESP32-P4** (Waveshare ESP32-P4-Module-DEV-KIT) | [`esp32p4/`](esp32p4/) | flown: take-off and landing from the window, video at about 440 KB/s |
| **second ESP32-P4** for drone 2 (2026-12-13) | [`esp32p4/`](esp32p4/) with `sdkconfig.board2` | loaded; answers at 192.168.50.4; not yet flown |
| **Teensy 4.1** with the PJRC Ethernet kit | [`teensy41/`](teensy41/) | works: video at 439 KB/s, telemetry, take-off from the window |

The [system guide (PDF)](../docs/Pindad-UGV-UAV-system-guide.pdf) has the same information with diagrams,
including the phone.

## Addresses

| | Address | Ports |
| --- | --- | --- |
| DGX Spark, Ethernet port `enP7s7` | 192.168.50.1/24 (NetworkManager profile `pindad-bridge`) | |
| ESP32-P4 bridge, drone 1 | 192.168.50.2: it asks for an address first and takes this one when no router answers within 6 s | TCP 9000 ground station; log on the board's USB-C "UART" port |
| Teensy 4.1 bridge, drone 2 | 192.168.50.3, fixed | TCP 9000 ground station, TCP 9001 log |
| second ESP32-P4 bridge, drone 2 | 192.168.50.4, the same way as the first board (`sdkconfig.board2`) | TCP 9000 ground station; log on its "UART" port |

On another DGX, give its Ethernet port the address once (type it yourself):

```bash
sudo nmcli con add type ethernet ifname enP7s7 con-name pindad-bridge \
    ipv4.method manual ipv4.addresses 192.168.50.1/24 ipv4.never-default yes ipv6.method link-local
```

## Run

```bash
cd dgx-spark
./run-gui.sh --esp32p4    # drone 1: the ESP32-P4 bridge
./run-gui.sh --teensy     # drone 2: the Teensy bridge, in a second window
```

You can also double-click the desktop icons **Drone 1 · ESP32-P4** and **Drone 2 · Teensy**. Install them once
with `dgx-spark/install-launchers.sh`.
- **Startup order doesn't matter.** The window retries every few seconds until its bridge answers, and the bridge
  waits for its remote.
- **One window per bridge.** A second window for the same bridge is refused, and the bridge accepts only one ground
  station. The window title shows the bridge's address.
- **Messages:** when started from an icon, the window's messages go to `~/.cache/pindad-gcs/esp32p4.log` or
  `teensy.log`, and a refusal shows as a desktop notification.
- **`tcp://auto`** searches the DGX's networks and takes the first bridge that answers. With both boards
  connected, use the flags instead.

## ESP32-P4 board (drone 1)

```
remote USB-C ──► USB-C OTG adapter (C male, A female) ──► USB A-to-A cable, red 5 V wire cut ──► bottom-left USB-A
board USB-C "UART" ──► a DGX USB port                       (power, log, firmware)
board Ethernet     ──► the DGX's Ethernet port or the switch
```

- **Remove jumper H3.** Without it, the high-speed USB goes to the bottom-left USB-A (the left stack, next to the
  jumper). With H3 fitted, the USB goes to the board's hub instead, and the remote gets no connection.
- **Cut the 5 V wire.** The board's USB-A ports always supply 5 V, and so does the remote. Never connect the remote
  to a USB-A port through an ordinary cable.
- **Log:** serial at 115200 baud on the "UART" port (`/dev/serial/by-id/usb-1a86_*`). Opening the port restarts the
  board, so never open it during a flight.
- **Firmware:** `esp32p4/flash.sh`. It uses ESP-IDF v6.1.1 and the high-speed build (`build-hs`). After loading,
  the log shows "USB link to the remote: high speed."
- **Two boards:** `./flash.sh flash 1` loads drone 1's firmware (192.168.50.2), `./flash.sh flash 2` drone 2's
  (192.168.50.4, `sdkconfig.board2`). With both boards plugged in, name the port:
  `ESPPORT=/dev/serial/by-id/usb-1a86_..._SERIAL-if00 ./flash.sh flash 2` (`./flash.sh list` shows them).
- **Chip revision:** older boards carry ESP32-P4 revision v1.x, and the default build (for v3.x) is refused on
  them. `flash.sh` reads the chip's revision and builds the matching firmware (`sdkconfig.rev1`, `build-hs*-rev1`).
  On the laptop setup of 2026-12-13, board 1 (serial ending 6166) is v3.2 and board 2 (serial ending 7712) is v1.3.

## Teensy 4.1 (drone 2)

```
remote USB-C ──► USB-C to micro-USB data cable ──► Teensy micro-USB   (the remote powers the Teensy)
Teensy Ethernet pins ──► PJRC kit (MagJack) ──► the DGX's Ethernet port or the switch
```

- **Log:** `nc -d 192.168.50.3 9001`.
- **LED:** steady while the remote is connected, blinking while the board waits for it.
- **Firmware:** unplug the Teensy from the remote and plug it into a DGX USB-C port. Run `teensy41/flash.sh`, then
  press the button on the Teensy. Details are in [`teensy41/README.md`](teensy41/README.md).

## Two drones at once

The DGX has one Ethernet port. Join it and both boards with a small Ethernet switch (any unmanaged one), then
open both windows: each one flies its own drone. Or open one window for both, with the Swarm view that moves
them together: `./run-gui.sh --swarm` (see [`../dgx-spark/README.md`](../dgx-spark/README.md)).

On a computer whose Ethernet port already has another address (a laptop on another network), add the bridges'
network to it instead of replacing it: `nmcli device modify eno1 +ipv4.addresses 192.168.50.1/24` (until the
next reconnection), or `nmcli con mod PROFILE +ipv4.addresses 192.168.50.1/24` to keep it.

Prefer Ethernet throughout. The remotes fly the drones on 2.4 GHz, and a 2.4 GHz Wi-Fi radio right next to a
remote can reduce its range.

## Without a board: the phone

The Android app does the same job as a board.
1. Plug the phone into the remote, open the app and tap **Connect**.
2. Put the phone and the DGX on the same network (Wi-Fi).
3. In the app, open Settings › UGV / PC link:
   - **Link address** shows the phone's address;
   - **PC control** on lets the DGX fly (the app then stops sending its own flight commands);
   - **Send video to PC** on sends the video (about 3.5 Mbit/s of Wi-Fi).
4. On the DGX: `./run-gui.sh tcp://PHONE_IP:9000`.

Unplug the remote before closing or updating the app: on some phones, a pending USB read crashes the phone.
