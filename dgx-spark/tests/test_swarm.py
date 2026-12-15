"""Swarm tests with two simulated drones (pindad_gcs.sim), no hardware, about 40 s.

    cd dgx-spark && python3 tests/test_swarm.py          (or: python3 -m pytest tests)

The Swarm view: pick up / down / left / right, Start: both keep moving until Stop, then hold.
"""
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pindad_gcs.flight import distance_m  # noqa: E402
from pindad_gcs.link import Link  # noqa: E402
from pindad_gcs.sim import SimBackend  # noqa: E402
from pindad_gcs.swarm import Swarm  # noqa: E402


class _Stub:
    def feed(self, *a):
        pass

    def start_recording(self):
        pass

    def stop_recording(self):
        pass


def _quiet(msg):
    if os.environ.get("SWARM_TEST_LOG"):
        print("   ", msg)


def _wait(cond, secs, what):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        if cond():
            return
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


def _swarm():
    links = [Link(SimBackend(str(i + 1)), _quiet, _Stub(), _Stub()) for i in range(2)]
    for ln in links:
        ln.start()
    sw = Swarm(links, ["Drone 1", "Drone 2"], _quiet)
    _wait(lambda: all(ln.tel.fresh() and ln.flight.handshake == "ok" for ln in links), 5, "both simulated drones")
    return sw, links


def _take_off(sw, links):
    assert sw.command("takeoff") is None
    _wait(lambda: all(ln.tel.d["armed"] == 2 and ln.tel.d["alt"] >= 1.9 for ln in links), 12, "take-off of both")
    time.sleep(0.5)


def _east(ln):
    """East position in metres from the simulator's origin (the drones face north: left = west)."""
    lat0, lon0 = -6.9175, 107.6191
    return math.radians(ln.tel.d["lon"] - lon0) * 6371000 * math.cos(math.radians(lat0))


def _apart(links):
    a, b = [(ln.tel.d["lat"], ln.tel.d["lon"]) for ln in links]
    return distance_m(a[0], a[1], b[0], b[1])


def test_move_together_until_stop():
    """Up + Start: both climb together until Stop, then hold; Left + Start: both slide left together, keeping their
    places relative to each other; picking another direction while moving turns both to it."""
    sw, links = _swarm()
    assert "not flying" in sw.command("start")  # on the ground: refused
    _take_off(sw, links)
    alt0 = [ln.tel.d["alt"] for ln in links]
    assert sw.command("dir", "up") is None and sw.command("start") is None
    time.sleep(2.5)
    rise = [ln.tel.d["alt"] - a for ln, a in zip(links, alt0)]
    assert all(r > 1.5 for r in rise) and abs(rise[0] - rise[1]) < 0.6, rise
    assert sw.command("stop") is None and not sw.moving
    time.sleep(0.8)
    held = [ln.tel.d["alt"] for ln in links]
    time.sleep(1.5)
    assert all(abs(ln.tel.d["alt"] - h) < 0.3 for ln, h in zip(links, held)), "both hold their altitude after Stop"
    # left: both towards the west (they face north), side by side as before
    e0, gap0 = [_east(ln) for ln in links], _apart(links)
    assert sw.command("dir", "left") is None and sw.command("start") is None
    time.sleep(3.0)
    moved = [_east(ln) - e for ln, e in zip(links, e0)]
    assert all(m < -3 for m in moved) and abs(moved[0] - moved[1]) < 1.0, moved
    assert abs(_apart(links) - gap0) < 1.5, (_apart(links), gap0)
    # another direction while moving: both turn to it at once
    e_turn = [_east(ln) for ln in links]
    assert sw.command("dir", "right") is None and sw.moving
    time.sleep(3.0)
    back = [_east(ln) - e for ln, e in zip(links, e_turn)]
    assert all(b > 2 for b in back) and abs(back[0] - back[1]) < 1.0, back
    assert sw.command("stop") is None
    time.sleep(1.5)
    e1 = [_east(ln) for ln in links]
    time.sleep(1.0)
    assert all(abs(_east(ln) - e) < 0.6 for ln, e in zip(links, e1)), "both hold their position after Stop"
    assert sw.command("land") is None
    _wait(lambda: all(ln.tel.d["armed"] == 0 for ln in links), 30, "landing")


def test_safety_stops():
    """The pilot's sticks stop both; landing stops the move; Stop both never sends the GPS button twice within 4 s."""
    sw, links = _swarm()
    _take_off(sw, links)
    assert sw.command("dir", "up") is None and sw.command("start") is None
    time.sleep(1.0)
    links[1].flight.set_sticks(0, 0.3, 0, 0)  # the pilot takes drone 2's sticks in the cockpit
    _wait(lambda: not sw.moving, 2, "pilot takeover")
    assert "You took Drone 2's sticks" in sw.status["msg"] and sw.status["state"] == "stopped", sw.status
    time.sleep(0.6)
    assert sw.command("start") is None and sw.moving
    assert sw.command("land") is None and not sw.moving  # landing ends the move first
    _wait(lambda: all(ln.tel.d["armed"] == 0 for ln in links), 30, "landing")
    t0 = [m.last_cancel for m in sw.members]
    sw.command("stopAll")
    t1 = [m.last_cancel for m in sw.members]
    sw.command("stopAll")
    assert t1 != t0 and [m.last_cancel for m in sw.members] == t1


def test_window_commands():
    """The cockpit's calls, and (with Qt) the bridge that passes them and shows one drone or the other."""
    links = [Link(SimBackend(str(i + 1)), _quiet, _Stub(), _Stub()) for i in range(2)]
    sw = Swarm(links, ["Drone 1", "Drone 2"], _quiet)
    assert sw.command("dir", "down") is None and sw.dir == "down"
    assert sw.command("dir", "sideways") == "Unknown direction: sideways"
    assert sw.command("jump") == "Unknown swarm command: jump"
    st = sw.state()
    assert st["dir"] == "down" and st["moving"] == 0 and len(st["drones"]) == 2
    try:
        from PySide6.QtCore import QCoreApplication  # noqa: F401
    except ImportError:
        print("     (no PySide6 here: the Qt bridge part skipped)")
        return
    from pindad_gcs import ui
    ctxs = [{"link": ln, "name": f"Drone {i + 1}", "spec": f"sim:{i + 1}", "log": type("L", (), {"version": 0})(),
             "media": type("M", (), {"state": lambda self: {}})(), "hub": type("H", (), {"state": lambda self: {}})(),
             "preview": None, "rtsp": None, "args": type("A", (), {"preview_port": 8081 + i})()}
            for i, ln in enumerate(links)]
    br = ui.Bridge(ctxs[0], ctxs, sw)
    assert br.swarm("dir", json.dumps("left")) == "" and sw.dir == "left"
    assert "No live data" in br.swarm("start", "")  # links not started: refused with the reason
    s0 = json.loads(br.state_json())
    assert s0["fleet"]["active"] == 0 and s0["swarm"]["dir"] == "left"
    br.set("drone", "1")
    assert br.active == 1 and br.ctx is ctxs[1] and json.loads(br.state_json())["fleet"]["active"] == 1
    # Settings › Flight log with each video: both drones, kept in the settings file (a temporary one here)
    import tempfile
    from pindad_gcs import app
    keep, app.SETTINGS_FILE = app.SETTINGS_FILE, os.path.join(tempfile.mkdtemp(), "settings.json")
    try:
        assert json.loads(br.settings())["flightLog"] == 1
        br.set("flightLog", "0")
        assert not any(ln.flightlog.enabled for ln in links) and json.loads(br.settings())["flightLog"] == 0
        assert app.load_settings()["flight_log"] is False
        br.set("flightLog", "1")
        assert all(ln.flightlog.enabled for ln in links) and app.load_settings()["flight_log"] is True
    finally:
        app.SETTINGS_FILE = keep


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            t = time.monotonic()
            fn()
            print(f"ok   {name}  ({time.monotonic() - t:.0f} s)")
    print("all passed")
