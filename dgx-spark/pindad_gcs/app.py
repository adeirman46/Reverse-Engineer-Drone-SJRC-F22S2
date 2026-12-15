"""Pindad UGV - UAV ground station for the NVIDIA DGX Spark (or any Linux computer).

    python3 -m pindad_gcs                                     # find the bridge on the network (tcp://auto)
    python3 -m pindad_gcs --link tcp://BRIDGE_IP:9000         # USB bridge board or the phone app
    python3 -m pindad_gcs --link gadget                       # this computer has a USB device port
    python3 -m pindad_gcs --link replay:capture.bin           # test with a recorded capture
    python3 -m pindad_gcs --swarm                             # two drones together (the two ESP32-P4 bridges)
    python3 -m pindad_gcs --swarm sim                         # the same with two simulated drones
Options: --headless (no window: link + RTSP + MAVLink only), --mavlink udpout:GCS_IP:14550,
--rtsp-port 8554 --rtsp-path /drone, --fullscreen, --limits ALT,DIST,RTH (drone flight limits in metres,
kept in the settings file and re-sent after every connection; also set from the window's Settings),
--no-flight-log (record the video only, without the position/attitude log and its zip for mapping/map.sh).
"""
import argparse
import json
import os
import sys
import threading
import time

from . import __version__
from .link import Link, make_backend
from .video import BACKEND, HAVE_RTSP, Media, Preview, RtspServer, VideoHub

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DEFAULT_UI = os.path.join(ROOT, "android", "app", "src", "main", "assets", "ui")
SETTINGS_FILE = os.path.expanduser("~/.config/pindad-gcs/settings.json")
# The swarm's two drones by default: the two ESP32-P4 bridge boards (bridge/esp32p4, sdkconfig.board2).
SWARM_LINKS = ["tcp://192.168.50.2:9000", "tcp://192.168.50.4:9000"]


def load_settings():
    try:
        with open(SETTINGS_FILE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save_settings(changes):
    s = load_settings()
    s.update(changes)
    os.makedirs(os.path.dirname(SETTINGS_FILE), exist_ok=True)
    tmp = SETTINGS_FILE + ".tmp"
    with open(tmp, "w") as f:
        json.dump(s, f, indent=1)
    os.replace(tmp, SETTINGS_FILE)


class Log:
    def __init__(self, prefix=""):
        self.lines, self.version, self.lock = [], 0, threading.Lock()
        self.prefix = prefix + ": " if prefix else ""

    def __call__(self, msg):
        line = time.strftime("%H:%M:%S  ") + self.prefix + msg
        print(line, flush=True)
        with self.lock:
            self.lines.append(line)
            del self.lines[:-300]
            self.version += 1

    def text(self):
        with self.lock:
            return "\n".join(self.lines) + "\n"


def finish_recordings(links):
    """On the way out (window closed, Ctrl+C): a recording still running is stopped properly, so its MP4 is
    playable and its flight log zipped, instead of left half-written."""
    for link in links:
        if link.flight.recording:
            link.log("Closing: stopping the recording.")
            link.flight.stop_recording(send=link.connected)
        link.flightlog.wait(30)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="pindad_gcs", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--link", default="tcp://auto", help="tcp://auto | tcp://HOST[:9000] | gadget | replay:FILE")
    ap.add_argument("--headless", action="store_true", help="no window (link, RTSP and MAVLink only)")
    ap.add_argument("--rtsp-port", type=int, default=8554)
    ap.add_argument("--rtsp-path", default="/drone")
    ap.add_argument("--no-rtsp", action="store_true")
    ap.add_argument("--mavlink", default="", help="e.g. udpout:192.168.1.50:14550 (needs pymavlink)")
    ap.add_argument("--preview-port", type=int, default=8081, help="local MJPEG port for the window")
    ap.add_argument("--media-dir", default=os.path.expanduser("~/Pindad UGV-UAV"))
    ap.add_argument("--ui-dir", default=DEFAULT_UI)
    ap.add_argument("--fullscreen", action="store_true")
    ap.add_argument("--limits", default="", metavar="ALT,DIST,RTH",
                    help="drone flight limits in metres, e.g. 500,2000,40 (saved and re-sent after each connection)")
    ap.add_argument("--swarm", nargs="*", metavar="LINK", default=None,
                    help="fly two drones together: the swarm window and a cockpit per drone. Two links, default "
                         "the two ESP32-P4 bridges (192.168.50.2 and .4); 'sim' for two simulated drones")
    ap.add_argument("--start-view", choices=("swarm", "fly"), default="swarm",
                    help="with --swarm: open on the Swarm view (default) or on drone 1's cockpit")
    ap.add_argument("--no-flight-log", action="store_true",
                    help="record the video only: no flight log (position, height and attitude with the video, zipped "
                         "in MEDIA_DIR/Flights for mapping/map.sh)")
    ap.add_argument("--screenshot", default="", help=argparse.SUPPRESS)
    ap.add_argument("--ui-js", default="", help=argparse.SUPPRESS)  # tests: JavaScript run in the window after 3 s
    ap.add_argument("--screenshot-after", type=float, default=6, help=argparse.SUPPRESS)
    args = ap.parse_args(argv)
    if args.swarm is not None:
        return run_swarm(args, ap)

    log = Log()
    log(f"Pindad UGV - UAV ground station {__version__}")
    if not BACKEND:
        log("No video decoder: no video or recording on this computer. Install GStreamer (Linux: python3-gi) "
            "or PyAV and Pillow (pip install av pillow).")
    hub = VideoHub(log)
    preview = None
    if BACKEND and not args.headless:
        preview = Preview(args.preview_port, log)
        hub.add(preview)
    media = Media(args.media_dir, log, preview)
    if BACKEND:
        hub.add(media)
    rtsp = None
    if not args.no_rtsp:
        if HAVE_RTSP:
            rtsp = RtspServer(args.rtsp_port, args.rtsp_path, log)
            hub.add(rtsp)
        elif sys.platform.startswith("linux"):
            log("RTSP server not available (install gir1.2-gst-rtsp-server-1.0).")
        else:
            log("RTSP server not available on this computer (it needs GStreamer).")
    link = Link(make_backend(args.link), log, hub, media)
    # The flight log: Settings › Flight log with each video (kept in the settings file); --no-flight-log: off this time.
    link.flightlog.enabled = not args.no_flight_log and load_settings().get("flight_log", True) is not False
    if args.limits:
        try:
            lim = [int(v) for v in args.limits.split(",")]
            if len(lim) != 3:
                raise ValueError
        except ValueError:
            ap.error("--limits needs three whole numbers: ALT,DIST,RTH (metres)")
        save_settings({"limits": lim})
    lim = load_settings().get("limits")
    if isinstance(lim, list) and len(lim) == 3:
        link.flight.saved_limits = tuple(int(v) for v in lim)
        log(f"Flight limits to apply after connecting: altitude {lim[0]} m, distance {lim[1]} m, return {lim[2]} m.")
    link.start()
    if args.mavlink:
        try:
            from .mavlink_bridge import MavlinkBridge
            MavlinkBridge(args.mavlink, link, log)
        except ImportError:
            log("MAVLink needs pymavlink: pip install pymavlink")
    ctx = {"args": args, "log": log, "hub": hub, "preview": preview, "media": media, "rtsp": rtsp, "link": link}

    if args.headless:
        try:
            while True:
                time.sleep(10)
                d = link.tel.snapshot()
                log(f"link={'up' if link.connected else 'down'} video={hub.state()['fps']}fps "
                    f"armed={d['armed']} alt={d['alt']:.1f}m bat={d['batPct']}% gps={d['gpsNum']}")
        except KeyboardInterrupt:
            finish_recordings([link])
            return 0
    from .ui import run_ui
    return run_ui(ctx)


def _free_port(port):
    """The first port from `port` on that nobody listens on (each drone needs its own preview and RTSP ports)."""
    import socket
    for p in range(port, port + 50):
        s = socket.socket()
        try:
            s.bind(("0.0.0.0", p))
            return p
        except OSError:
            continue
        finally:
            s.close()
    return port


def run_swarm(args, ap):
    links = args.swarm or SWARM_LINKS
    if links == ["sim"]:
        links = ["sim:1", "sim:2"]
    if len(links) != 2:
        ap.error("--swarm takes two links (or none: the two ESP32-P4 bridges, or 'sim')")
    if args.headless:
        ap.error("--swarm needs the window (no --headless)")
    log = Log("Swarm")
    log(f"Pindad UGV - UAV ground station {__version__}: swarm of {links[0]} and {links[1]}")
    if args.limits:
        try:
            lim = [int(v) for v in args.limits.split(",")]
            if len(lim) != 3:
                raise ValueError
        except ValueError:
            ap.error("--limits needs three whole numbers: ALT,DIST,RTH (metres)")
        save_settings({"limits": lim})
    settings = load_settings()
    lim = settings.get("limits")
    ctxs, preview_port, rtsp_port = [], args.preview_port, args.rtsp_port
    for i, spec in enumerate(links):
        name = f"Drone {i + 1}"
        dlog = Log(name)
        hub = VideoHub(dlog)
        preview = None
        if BACKEND:
            preview_port = _free_port(preview_port)
            preview = Preview(preview_port, dlog)
            hub.add(preview)
        media = Media(os.path.join(args.media_dir, name), dlog, preview)
        if BACKEND:
            hub.add(media)
        rtsp = None
        if not args.no_rtsp and HAVE_RTSP:
            rtsp_port = _free_port(rtsp_port)
            rtsp = RtspServer(rtsp_port, args.rtsp_path, dlog)
            hub.add(rtsp)
            dlog(f"RTSP: rtsp://THIS_COMPUTER:{rtsp_port}{args.rtsp_path}")
        link = Link(make_backend(spec), dlog, hub, media)
        link.flightlog.enabled = not args.no_flight_log and settings.get("flight_log", True) is not False
        if isinstance(lim, list) and len(lim) == 3:
            link.flight.saved_limits = tuple(int(v) for v in lim)
        dargs = argparse.Namespace(**vars(args))
        dargs.link, dargs.preview_port, dargs.rtsp_port = spec, preview_port, rtsp_port
        ctxs.append({"args": dargs, "log": dlog, "hub": hub, "preview": preview, "media": media, "rtsp": rtsp,
                     "link": link, "spec": spec, "name": name})
        preview_port, rtsp_port = preview_port + 1, rtsp_port + 1
    from .swarm import Swarm
    swarm = Swarm([c["link"] for c in ctxs], [c["name"] for c in ctxs], log)
    for c in ctxs:
        c["link"].start()
    from .ui import run_swarm_ui
    return run_swarm_ui(ctxs, swarm)


if __name__ == "__main__":
    sys.exit(main())
