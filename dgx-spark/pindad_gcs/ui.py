"""Qt window: the same interface as the Android app (HTML/CSS/JS) in a QWebEngineView.

Works with PySide6 (pip) or PyQt5 (Ubuntu / DGX OS: apt install python3-pyqt5.qtwebengine).
"""
import json
import os
import platform
import socket
import subprocess
import sys
import time

try:
    from PySide6.QtCore import QFile, QIODevice, QObject, QTimer, QUrl, Signal, Slot
    from PySide6.QtGui import QColor
    from PySide6.QtWebChannel import QWebChannel
    from PySide6.QtWebEngineCore import QWebEngineScript, QWebEngineSettings
    from PySide6.QtWebEngineWidgets import QWebEngineView
    from PySide6.QtWidgets import QApplication
    QT = "PySide6"
except ImportError:
    from PyQt5.QtCore import QFile, QIODevice, QObject, QTimer, QUrl
    from PyQt5.QtCore import pyqtSignal as Signal, pyqtSlot as Slot
    from PyQt5.QtGui import QColor
    from PyQt5.QtWebChannel import QWebChannel
    from PyQt5.QtWebEngineWidgets import QWebEngineScript, QWebEngineSettings, QWebEngineView
    from PyQt5.QtWidgets import QApplication
    QT = "PyQt5"

from . import __version__


def local_addresses():
    if sys.platform.startswith("linux"):
        try:
            out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=2).stdout.split()
            return [a for a in out if ":" not in a]
        except (OSError, subprocess.TimeoutExpired):
            pass
    try:
        return [a for a in socket.gethostbyname_ex(socket.gethostname())[2] if not a.startswith("127.")]
    except OSError:
        return []


class Bridge(QObject):
    """Object "gcs" on the page's WebChannel; mirrors MainActivity.Api of the Android app.

    With two drones (--swarm) the same window flies both: "set drone N" picks the drone that the cockpit shows and
    commands (video, telemetry, sticks, buttons), the state carries "fleet" and "swarm" for the Swarm view, and
    swarm(cmd, json) runs the swarm's commands (pindad_gcs.swarm.Swarm.command)."""
    stateChanged = Signal(str)
    toast = Signal(str, str)
    video = Signal(str)  # the active drone's video address changed (another drone picked)

    def __init__(self, ctx, fleet=None, swarm=None):
        super().__init__()
        self.ctxs = fleet or [ctx]
        self.active = 0
        self.sw = swarm

    @property
    def ctx(self):
        return self.ctxs[self.active]

    def state_json(self):
        c = self.ctx
        link, flight, tel = c["link"], c["link"].flight, c["link"].tel
        d = tel.snapshot()
        s = {
            "link": {"connected": int(link.connected), "present": int(link.connected), "freshAttach": 0,
                     "rx": link.rx_bytes, "pc": "", "pcControl": 0 if flight.enabled else 1,
                     "videoOn": int(link.video_enabled)},
            "d": d,
            "home": {"lat": tel.home[0], "lon": tel.home[1]} if tel.home else None,
            "mission": flight.mission,
            "limits": flight.limits_state(),
            "alert": flight.alert,
            "blockers": tel.blockers(),
            "cam": {"rec": int(flight.recording),
                    "recS": time.monotonic() - flight.record_start if flight.recording else 0,
                    "log": int(link.flightlog.active)},
            "handshake": flight.handshake,
            "media": c["media"].state(),
            "video": c["hub"].state(),
            "phone": None,
            "insets": {"l": 0, "t": 0, "r": 0, "b": 0},
            "logV": c["log"].version,
        }
        if self.sw is not None:
            s["fleet"] = {"active": self.active, "names": [x["name"] for x in self.ctxs]}
            s["swarm"] = self.sw.state()
        return json.dumps(s)

    @Slot(str, str, result=str)
    def swarm(self, cmd, arg):
        """The Swarm view's commands; arg is JSON (or empty)."""
        if self.sw is None:
            return "Two drones are needed: start the ground station with --swarm."
        try:
            value = json.loads(arg) if arg else None
        except ValueError as e:
            return f"Bad swarm data: {e}"
        return self.sw.command(cmd, value) or ""

    @Slot(str, result=str)
    def command(self, name):
        if name == "photo":
            err = self.ctx["link"].flight.command("photo") or ""
            saved = self.ctx["media"].save_photo()
            return err or saved
        return self.ctx["link"].flight.command(name) or ""

    @Slot(str, result=str)
    def mission(self, text):
        try:
            o = json.loads(text)
            pts = [(float(p[0]), float(p[1])) for p in o["points"]]
            return self.ctx["link"].flight.start_mission(pts, float(o["alt"]), int(o["speed"]), int(o["hover"])) or ""
        except (ValueError, KeyError, TypeError) as e:
            return f"Bad mission data: {e}"

    @Slot(str, result=str)
    def limits(self, text):
        """Flight limits {"alt", "dist", "rth"} in metres: sent to the drone and kept for next time."""
        try:
            o = json.loads(text)
            alt, dist, rth = int(o["alt"]), int(o["dist"]), int(o["rth"])
        except (ValueError, KeyError, TypeError) as e:
            return f"Bad limits: {e}"
        flight = self.ctx["link"].flight
        r = flight.set_limits(alt, dist, rth)
        if r:
            return r
        flight.saved_limits = (alt, dist, rth)
        try:
            from .app import save_settings
            save_settings({"limits": [alt, dist, rth]})
        except OSError as e:
            return f"Sent, but could not save the limits: {e}"
        return ""

    @Slot(float, float, float, float)
    def sticks(self, yaw, thr, roll, pitch):
        self.ctx["link"].flight.set_sticks(yaw, thr, roll, pitch)

    @Slot()
    def clearMission(self):
        self.ctx["link"].flight.clear_mission()

    @Slot()
    def connect(self):
        pass  # the ground station connects by itself

    @Slot(result=str)
    def log(self):
        return self.ctx["log"].text()

    @Slot(result=str)
    def videoUrl(self):
        return f"http://127.0.0.1:{self.ctx['args'].preview_port}/video.mjpg" if self.ctx["preview"] else ""

    @Slot(result=str)
    def settings(self):
        a, link = self.ctx["args"], self.ctx["link"]
        addr = ", ".join(local_addresses())
        where = (f"RTSP rtsp://{local_addresses()[0] if local_addresses() else '<pi>'}:{a.rtsp_port}{a.rtsp_path}"
                 if self.ctx["rtsp"] else "RTSP off")
        return json.dumps({"video": int(link.video_enabled), "fill": 0, "pcControl": 0 if link.flight.enabled else 1,
                           "pcVideo": 0, "sticks": int(link.flight.sticks_enabled), "stickPriority": 0, "port": 0,
                           "flightLog": int(link.flightlog.enabled),
                           "addresses": f"{addr}  ·  {where}",
                           "version": f"{__version__} ({platform.system()} ground station, {QT})"})

    @Slot(str, str)
    def set(self, key, value):
        if key == "drone":  # the cockpit shows and flies this drone
            try:
                i = int(value)
            except ValueError:
                return
            if 0 <= i < len(self.ctxs) and i != self.active:
                self.ctx["link"].flight.set_sticks(0, 0, 0, 0)  # never leave the other drone with a held stick
                self.active = i
                self.video.emit(self.videoUrl())
                self.stateChanged.emit(self.state_json())
            return
        on = value in ("1", "true")
        link = self.ctx["link"]
        if key == "video":
            link.video_enabled = on
        elif key == "sticks":
            link.flight.sticks_enabled = on
        elif key == "pcControl":
            link.flight.enabled = not on
        elif key == "flightLog":  # Record: the video only, or also the flight log for mapping/map.sh (every drone)
            for c in self.ctxs:
                c["link"].flightlog.enabled = on
                if not on:
                    c["link"].flightlog.stop()  # during a recording: what was logged is still zipped
            from .app import save_settings
            save_settings({"flight_log": on})
            link.log("Flight log " + ("ON: each recording also logs position, height and attitude for maps."
                                      if on else "OFF: recordings are the video only."))

    @Slot(result=str)
    def snapshot(self):
        return ""  # the photo command already saves the picture on this computer

    @Slot(result=str)
    def openLast(self):
        path = self.ctx["media"].last_path
        if not path:
            return "Nothing saved yet."
        if path.endswith(".zip"):  # the flight log: its folder (Flights), where mapping/map.sh takes it from
            path = os.path.dirname(path)
        try:
            if sys.platform == "win32":
                os.startfile(path)  # the program Windows uses for photos and videos
            else:
                subprocess.Popen(["open" if sys.platform == "darwin" else "xdg-open", path])
            return ""
        except OSError as e:
            return f"Could not open it: {e}"


def _script(name, source):
    s = QWebEngineScript()
    s.setName(name)
    s.setSourceCode(source)
    s.setInjectionPoint(QWebEngineScript.InjectionPoint.DocumentCreation)
    s.setWorldId(QWebEngineScript.ScriptWorldId.MainWorld)
    s.setRunsOnSubFrames(False)
    return s


def _web_view(scripts):
    """A web view whose page may read local files and the map tiles, with the WebChannel script (and `scripts`)."""
    view = QWebEngineView()
    page = view.page()
    page.setBackgroundColor(QColor("black"))
    st = page.settings()
    st.setAttribute(QWebEngineSettings.WebAttribute.LocalContentCanAccessRemoteUrls, True)
    st.setAttribute(QWebEngineSettings.WebAttribute.LocalContentCanAccessFileUrls, True)
    f = QFile(":/qtwebchannel/qwebchannel.js")
    f.open(QIODevice.OpenModeFlag.ReadOnly)
    webchannel_js = bytes(f.readAll()).decode()
    f.close()
    page.scripts().insert(_script("qwebchannel", webchannel_js))
    for name, source in scripts:
        page.scripts().insert(_script(name, source))
    return view


def make_cockpit(ctx, title, fleet=None, swarm=None, query=""):
    """The cockpit window (the Android app's interface), not shown yet; with fleet and swarm it flies both drones."""
    shim = open(os.path.join(os.path.dirname(__file__), "qt_shim.js"), encoding="utf-8").read()
    view = _web_view([("android-shim", shim)])
    page = view.page()
    bridge = Bridge(ctx, fleet, swarm)
    channel = QWebChannel(page)
    channel.registerObject("gcs", bridge)
    page.setWebChannel(channel)
    timer = QTimer()
    timer.timeout.connect(lambda: bridge.stateChanged.emit(bridge.state_json()))
    timer.start(100)
    view.setWindowTitle(title)
    url = QUrl.fromLocalFile(os.path.abspath(os.path.join(ctx["args"].ui_dir, "index.html")))
    if query:
        url.setQuery(query)
    view.load(url)
    ctx["view"] = view  # keep references alive
    ctx["timer"] = timer
    ctx["bridge"] = bridge
    ctx["channel"] = channel
    return view


def link_label(spec):
    return spec[6:].rsplit(":", 1)[0] if spec.startswith("tcp://") else spec


def _finish_on_quit(app, ctxs):
    from .app import finish_recordings
    app.aboutToQuit.connect(lambda: finish_recordings([c["link"] for c in ctxs]))


def run_ui(ctx):
    args = ctx["args"]
    app = QApplication.instance() or QApplication([])
    _finish_on_quit(app, [ctx])
    # With one window per drone, the title says which bridge (drone) this one flies.
    view = make_cockpit(ctx, f"Pindad UGV - UAV  ({link_label(args.link)})")
    view.resize(1280, 720)
    if args.fullscreen:
        view.showFullScreen()
    else:
        view.show()
    if args.screenshot:  # for documentation/tests: grab the window after a few seconds and quit
        def grab():
            view.grab().save(args.screenshot)
            app.quit()
        QTimer.singleShot(int(args.screenshot_after * 1000), grab)
    return app.exec() if hasattr(app, "exec") else app.exec_()


def run_swarm_ui(ctxs, swarm):
    """One cockpit window for both drones: a Drone 1 / Drone 2 switch in the toolbar and the Swarm view."""
    args = ctxs[0]["args"]
    app = QApplication.instance() or QApplication([])
    _finish_on_quit(app, ctxs)
    names = " + ".join(f"{c['name']} {link_label(c['spec'])}" for c in ctxs)
    view = make_cockpit(ctxs[0], f"Pindad UGV - UAV  ·  Swarm: {names}", fleet=ctxs, swarm=swarm,
                        query="" if args.start_view == "fly" else "view=swarm")
    view.resize(1360, 800)
    if args.fullscreen:
        view.showFullScreen()
    else:
        view.show()
    if args.ui_js:  # tests: drive the window from JavaScript
        QTimer.singleShot(3000, lambda: view.page().runJavaScript(args.ui_js))
    if args.screenshot:  # documentation/tests: grab the window after a few seconds and quit
        def grab():
            view.grab().save(args.screenshot)
            app.quit()
        QTimer.singleShot(int(args.screenshot_after * 1000), grab)
    return app.exec() if hasattr(app, "exec") else app.exec_()
