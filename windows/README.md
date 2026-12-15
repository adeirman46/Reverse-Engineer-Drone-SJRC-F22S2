# Ground station on Windows

This is the same window as on the DGX Spark (video, telemetry, map and flight controls), for a drone behind the
ESP32-P4 or Teensy 4.1 bridge board, or behind the phone app. `pindad_windows.py` starts it. The program itself is
shared with the DGX Spark (`../dgx-spark/pindad_gcs`).

**Status (2026-12-05):** not yet run on a Windows PC. It was tested on the DGX Spark (Linux), with the Windows
video path switched on and recorded flights as input:
- the video is decoded and recorded through PyAV, without GStreamer;
- the full cockpit shows the live video;
- photos and MP4 recordings are saved;
- a second window for the same drone is refused.

## What you need

- **A PC:** Windows 10 or 11, 64-bit, with an Ethernet port (a USB Ethernet adapter also works).
- **This repository on the PC.** Use `git clone`, or the repository's "Download ZIP", unpacked. Keep the folders
  together: the window uses `dgx-spark` and `android/app/src/main/assets/ui` from it.
- **Internet:** about 400 MB for the installation, and the map pictures while flying.

## 1. Install Python 3.12

1. Download **Python 3.12, Windows installer (64-bit)** from python.org (Downloads › Windows).
2. Run it. On the first screen, tick **Add python.exe to PATH**, then click **Install Now**. The `py` command comes
   with it.
3. Check it in a Command Prompt (Start, type `cmd`):

```
py -3.12 --version
```

It should print `Python 3.12.x`.

## 2. Install the three packages

```
py -3.12 -m pip install PySide6==6.8.1 av==14.2.0 pillow==11.1.0
```

| Package | What it is for |
| --- | --- |
| PySide6 6.8.1 | the window: Qt, with the built-in browser that shows the cockpit |
| av 14.2.0 (PyAV) | decoding and recording the drone's H.265 video. FFmpeg is included, so there's nothing else to install |
| pillow 11.1.0 | turning the decoded frames into pictures for the window and the photo button |

These are the tested versions.

## 3. Give the Ethernet port an address on the drones' network

The bridge boards have fixed addresses, 192.168.50.2 (ESP32-P4) and 192.168.50.3 (Teensy), and give out none. So
the PC's Ethernet port needs a fixed address too: **192.168.50.20**, subnet mask **255.255.255.0**, and no gateway.
The DGX uses .1 and the Raspberry Pi .10; any other free address up to .254 also works.

- **Windows 11:** Settings › Network & internet › Ethernet › IP assignment › Edit › Manual. Turn IPv4 on, then
  enter IP address 192.168.50.20 and subnet mask 255.255.255.0 (or prefix length 24). Leave the gateway empty and
  save.
- **Windows 10:** Settings › Network & Internet › Ethernet › the adapter › IP settings › Edit, with the same values.
- **Or** in a Command Prompt run as administrator. `ipconfig` shows the adapter's name:

```
netsh interface ipv4 set address name="Ethernet" static 192.168.50.20 255.255.255.0
```

Then plug the cable into the drones' switch (or straight into a bridge board) and check:

```
ping 192.168.50.3
```

Wi-Fi keeps the internet.

## 4. Run

From the repository folder:

```
py -3.12 windows\pindad_windows.py --teensy                         drone 2, Teensy 4.1 bridge
py -3.12 windows\pindad_windows.py --esp32p4                        drone 1, ESP32-P4 bridge
py -3.12 windows\pindad_windows.py --link tcp://192.168.1.23:9000   the phone app (its Link address)
```

To make desktop shortcuts, run this once:

```
py -3.12 windows\pindad_windows.py --shortcuts
```

It puts **Drone 1 · ESP32-P4** and **Drone 2 · Teensy** on the desktop. A shortcut opens its drone's window without
a console:
- the window's messages go to `%LOCALAPPDATA%\pindad-gcs\teensy.log` or `esp32p4.log`;
- a problem shows as a message box.

If you move the repository folder, make the shortcuts again.

Good to know:
- **One window per drone.** A bridge serves one ground station at a time. While the DGX, the Raspberry Pi or another
  PC is connected to a drone's bridge, this window can't connect to it, and keeps retrying.
- **The phone app as the bridge:** in the app, turn on PC control and Send video to PC (Settings › UGV / PC link).
- **Photos and recordings** go to `%USERPROFILE%\Pindad UGV-UAV\Pictures` and `Videos`. A recording is an MP4 of the
  drone's video, unchanged.
- **Flight log for the map:** each recording also writes `%USERPROFILE%\Pindad UGV-UAV\Flights\FLIGHT_….zip` (the
  video with the drone's position, height and attitude). Maps are made on the DGX Spark: copy the zip into
  `~/Pindad UGV-UAV/Flights/` there and run `mapping/map.sh --latest` ([../mapping/README.md](../mapping/README.md)).
- **No RTSP server on Windows:** it needs GStreamer. The DGX Spark has it.
- **Windows Firewall needs no change:** the window only connects out to the bridge.

## If something is wrong

| What you see | What to do |
| --- | --- |
| "Some Python packages are missing" | Run the `pip install` line it shows. |
| `py` is not found | Install Python again with **Add python.exe to PATH** ticked, or use `python` instead of `py -3.12`. |
| The window keeps retrying the link | Check `ping 192.168.50.3` (or `.2`), and that `ipconfig` shows 192.168.50.20 on the Ethernet adapter. Is another ground station connected to that bridge? |
| "A ground-station window … is already open" | That drone's window is already open: use it, or close it first. |
| The window stays black or white | Update the graphics driver. Or, in the Command Prompt, run `set QTWEBENGINE_CHROMIUM_FLAGS=--disable-gpu` and then start it from that same Command Prompt. |
| Telemetry, but no video | The log should show "Video decoder: PyAV 14.2.0". If it shows "Video decoding error" again and again, send the log. |

## Safety

- **Remove the propellers** for any test that can start the motors. Fly outdoors, within sight, with the remote in
  your hands.
- **The remote keeps working** while it is plugged into a bridge. Take over with it, or press Stop in the window,
  if anything looks wrong.
- **The bridges never send the remote's power or firmware-upgrade frames**, and the window sends no calibration
  commands.
