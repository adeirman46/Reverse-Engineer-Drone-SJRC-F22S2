"""Pindad UGV - UAV ground station on Windows: the same window as on the DGX Spark (video, telemetry, map,
flight controls) for a drone behind the ESP32-P4 or Teensy 4.1 bridge board, or behind the phone app.

    py -3.12 pindad_windows.py --teensy        drone 2: the Teensy 4.1 bridge (192.168.50.3)
    py -3.12 pindad_windows.py --esp32p4       drone 1: the ESP32-P4 bridge (192.168.50.2)
    py -3.12 pindad_windows.py --swarm         both drones together in one window (ESP32-P4 bridges .2 and .4)
    py -3.12 pindad_windows.py --link tcp://192.168.1.23:9000     the phone app, or a bridge at another address
    py -3.12 pindad_windows.py --shortcuts     once: desktop shortcuts "Drone 1 · ESP32-P4" and "Drone 2 · Teensy"
    py -3.12 pindad_windows.py --teensy --fullscreen               anything else goes to the ground station

Installation (Python 3.12, three packages, the network address): README.md in this folder.
The program itself is in ../dgx-spark/pindad_gcs, shared with the DGX Spark; this file starts it on Windows.
"""
import os
import socket
import subprocess
import sys
import zlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
BRIDGES = {"--esp32p4": ("esp32p4", "tcp://192.168.50.2:9000", "Drone 1 · ESP32-P4", "drone1-esp32p4.ico"),
           "--teensy": ("teensy", "tcp://192.168.50.3:9000", "Drone 2 · Teensy", "drone2-teensy.ico")}
# --swarm: both drones in one window (Drone 1 / Drone 2 switch and the Swarm view), the two ESP32-P4 boards
SWARM_LINKS = ["tcp://192.168.50.2:9000", "tcp://192.168.50.4:9000"]
SWARM_SHORTCUT = ("--swarm", "Drone swarm · 1 + 2", "drone1-esp32p4.ico")
PACKAGES = {"PySide6": "PySide6==6.8.1", "av": "av==14.2.0", "PIL": "pillow==11.1.0"}
CONSOLE = sys.stderr is not None  # pythonw.exe (desktop shortcuts) has no console
USAGE = ("Start it with --teensy (drone 2), --esp32p4 (drone 1) or --swarm (both together), for example:\n\n"
         "    py -3.12 pindad_windows.py --teensy\n\n"
         "or make the desktop shortcuts once:\n\n"
         "    py -3.12 pindad_windows.py --shortcuts")


def tell(msg, error=True):
    """A message for the pilot: in the console, or in a message box when started from a shortcut."""
    if CONSOLE:
        print(msg, file=sys.stderr if error else sys.stdout)
    if sys.platform == "win32" and not CONSOLE:
        import ctypes
        ctypes.windll.user32.MessageBoxW(None, msg, "Pindad UGV - UAV", 0x10 if error else 0x40)


def check_python_and_packages():
    if sys.version_info < (3, 10):
        tell(f"This needs Python 3.10 or newer (3.12 recommended); this is {sys.version.split()[0]}.")
        sys.exit(1)
    missing = []
    for module, pin in PACKAGES.items():
        try:
            __import__("PySide6.QtWebEngineWidgets" if module == "PySide6" else module)
        except ImportError:
            missing.append(pin)
    if missing:
        tell("Some Python packages are missing. Install them in a Command Prompt:\n\n"
             f"    py -3.12 -m pip install {' '.join(missing)}\n\nthen start this again. See README.md.")
        sys.exit(1)


def lock(link):
    """One window per bridge: a local port only one program can hold. None when another window holds it."""
    s = socket.socket()
    if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):  # Windows: no one else may share the port
        s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
    try:
        s.bind(("127.0.0.1", 47000 + zlib.crc32(link.encode()) % 2000))
        s.listen(1)
    except OSError:
        s.close()
        return None
    return s


def free_port(start):
    for port in range(start, start + 200):
        with socket.socket() as s:
            try:
                s.bind(("127.0.0.1", port))
                return port
            except OSError:
                continue
    return start


def log_to_file(name):
    """Without a console the ground station's messages go to %LOCALAPPDATA%\\pindad-gcs\\<name>.log."""
    folder = Path(os.environ.get("LOCALAPPDATA") or Path.home()) / "pindad-gcs"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{name}.log"
    if path.exists() and path.stat().st_size > 2_000_000:
        path.replace(path.with_suffix(".old.log"))
    f = open(path, "a", encoding="utf-8", buffering=1)
    sys.stdout = sys.stderr = f
    return path


def ps_quote(text):
    return "'" + str(text).replace("'", "''") + "'"


def shortcut_script(pythonw, script):
    """PowerShell that makes the two desktop shortcuts (Windows' own shortcut maker, no extra package)."""
    lines = ["$ErrorActionPreference = 'Stop'", "$sh = New-Object -ComObject WScript.Shell",
             "$desk = [Environment]::GetFolderPath('Desktop')"]
    entries = [(flag, title, icon) for flag, (_name, _link, title, icon) in BRIDGES.items()] + [SWARM_SHORTCUT]
    for flag, title, icon in entries:
        arguments = '"' + str(script) + '" ' + flag
        lines += ["$l = $sh.CreateShortcut((Join-Path $desk " + ps_quote(title + ".lnk") + "))",
                  "$l.TargetPath = " + ps_quote(pythonw),
                  "$l.Arguments = " + ps_quote(arguments),
                  "$l.WorkingDirectory = " + ps_quote(script.parent),
                  "$l.IconLocation = " + ps_quote(script.parent / icon),
                  "$l.Description = " + ps_quote("Pindad UGV - UAV ground station: " + title),
                  "$l.Save()"]
    return "; ".join(lines)


def make_shortcuts():
    if sys.platform != "win32":
        tell("--shortcuts makes Windows desktop shortcuts; on Linux use dgx-spark/install-launchers.sh.")
        return 1
    exe = Path(sys.executable)
    pythonw = exe.with_name("pythonw.exe")  # starts the window without a console
    if not pythonw.exists():
        pythonw = exe
    try:
        subprocess.run(["powershell", "-NoProfile", "-NonInteractive", "-Command",
                        shortcut_script(pythonw, Path(__file__).resolve())], check=True)
    except (OSError, subprocess.CalledProcessError) as e:
        tell(f"Could not make the shortcuts: {e}")
        return 1
    tell('Made the desktop shortcuts "Drone 1 · ESP32-P4", "Drone 2 · Teensy" and "Drone swarm · 1 + 2".', error=False)
    return 0


def run_swarm(rest):
    """Both drones in one window: --swarm [LINK1 LINK2] (default the two ESP32-P4 boards)."""
    links = [a for a in rest if "://" in a or a.startswith("sim")][:2] or SWARM_LINKS
    rest = [a for a in rest if a not in links]
    check_python_and_packages()
    holders = [lock(link) for link in links]
    if None in holders:
        busy = links[holders.index(None)]
        tell(f"A ground-station window for {busy} is already open on this computer. Close it first.")
        return 1
    log_path = None if CONSOLE else log_to_file("swarm")
    sys.path.insert(0, str(REPO / "dgx-spark"))
    from pindad_gcs.app import main as ground_station
    from pindad_gcs.video import HAVE_RTSP
    args = ["--swarm", *links, "--preview-port", str(free_port(8081))]
    if not HAVE_RTSP and "--rtsp-port" not in rest:
        args.append("--no-rtsp")
    if log_path:
        print(f"\n=== swarm: messages of this window (log file {log_path})", flush=True)
    try:
        return ground_station(args + rest)
    finally:
        for h in holders:
            h.close()


def main(argv):
    if "--shortcuts" in argv:
        return make_shortcuts()
    if "--swarm" in argv:
        return run_swarm([a for a in argv if a != "--swarm"])
    choice = next((a for a in argv if a in BRIDGES), None)
    rest = [a for a in argv if a not in BRIDGES]
    if choice:
        name, link = BRIDGES[choice][0], BRIDGES[choice][1]
    elif "--link" in rest and rest.index("--link") + 1 < len(rest):
        i = rest.index("--link")
        link = rest[i + 1]
        del rest[i:i + 2]
        name = "link-" + "".join(c if c.isalnum() else "-" for c in link.split("://")[-1]).strip("-")
    else:
        tell(USAGE, error=not argv)
        return 0 if any(a in ("-h", "--help") for a in argv) else 2

    check_python_and_packages()
    holder = lock(link)
    if holder is None:
        tell(f"A ground-station window for {link} is already open on this computer.\n"
             "Use that one, or close it first.")
        return 1
    log_path = None if CONSOLE else log_to_file(name)

    sys.path.insert(0, str(REPO / "dgx-spark"))
    from pindad_gcs.app import main as ground_station
    from pindad_gcs.video import HAVE_RTSP

    args = ["--link", link, "--preview-port", str(free_port(8081))]
    if not HAVE_RTSP and "--rtsp-port" not in rest:
        args.append("--no-rtsp")  # the RTSP server needs GStreamer, which Windows normally lacks
    if log_path:
        print(f"\n=== {name}: messages of this window (log file {log_path})", flush=True)
    try:
        return ground_station(args + rest)
    finally:
        holder.close()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
