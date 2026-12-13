"""Swarm tests with two simulated drones (pindad_gcs.sim), no hardware, about 60 s.

    cd dgx-spark && python3 tests/test_swarm.py          (or: python3 -m pytest tests)
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pindad_gcs.flight import distance_m  # noqa: E402
from pindad_gcs.link import Link  # noqa: E402
from pindad_gcs.sim import SimBackend  # noqa: E402
from pindad_gcs.swarm import Swarm, frame_axes, parse_program, to_en  # noqa: E402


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


def _swarm(cfg=None):
    links = [Link(SimBackend(str(i + 1)), _quiet, _Stub(), _Stub()) for i in range(2)]
    for ln in links:
        ln.start()
    sw = Swarm(links, ["Drone 1", "Drone 2"], _quiet, cfg)
    _wait(lambda: all(ln.tel.fresh() and ln.flight.handshake == "ok" for ln in links), 5, "both simulated drones")
    return sw, links


def _apart(links):
    """Distance between the two simulated drones from their GPS positions (for the tests only)."""
    a, b = [(ln.tel.d["lat"], ln.tel.d["lon"]) for ln in links]
    return distance_m(a[0], a[1], b[0], b[1])


def _take_off(sw, links):
    assert sw.group("takeoff") is None
    _wait(lambda: all(ln.tel.d["armed"] == 2 and ln.tel.d["alt"] >= 1.9 for ln in links), 12, "take-off of both")


def test_parse_program():
    assert parse_program("up 10, left 15, right 30") == [
        {"dir": "up", "m": 10.0}, {"dir": "left", "m": 15.0}, {"dir": "right", "m": 30.0}]
    assert parse_program("naik 10 meter lalu ke kiri 15 m, kanan 2,5") == [
        {"dir": "up", "m": 10.0}, {"dir": "left", "m": 15.0}, {"dir": "right", "m": 2.5}]
    assert parse_program("maju 20; mundur 5\nturun 3") == [
        {"dir": "forward", "m": 20.0}, {"dir": "back", "m": 5.0}, {"dir": "down", "m": 3.0}]
    for bad, why in (("left", "one direction and one distance"), ("jump 4", "unknown word"),
                     ("left 5000", "must be"), ("", "No moves")):
        try:
            parse_program(bad)
            raise AssertionError(f"{bad!r} accepted")
        except ValueError as e:
            assert why in str(e), (bad, str(e))


def test_frame_axes():
    f, r = frame_axes(0)  # facing north: right is east
    assert abs(f[1] - 1) < 1e-9 and abs(r[0] - 1) < 1e-9
    f, r = frame_axes(90)  # facing east: right is south
    assert abs(f[0] - 1) < 1e-9 and abs(r[1] + 1) < 1e-9


def test_swarm_program_keeps_distance():
    """Take off both, then "up 4, left 8, forward 6, right 8": both end at their start position + the moves, the
    distance between them stays the start distance (10 m), and they climb together."""
    sw, links = _swarm({"speed": 6, "heading_mode": "compass", "heading": 0})
    _take_off(sw, links)
    start = [(ln.tel.d["lat"], ln.tel.d["lon"]) for ln in links]
    alt0 = [ln.tel.d["alt"] for ln in links]
    # not flying high enough for a waypoint move: the plan says so
    assert "at least 5 m" in sw.run([{"dir": "left", "m": 8}])
    assert sw.run(parse_program("up 4, left 8, forward 6, right 8")) is None
    seps, alt_gap = [], 0.0
    while sw.status["state"] == "running":
        seps.append(_apart(links))
        if sw.prog and sw.prog["steps"][sw.prog["i"]]["kind"] == "climb":
            alt_gap = max(alt_gap, abs((links[0].tel.d["alt"] - alt0[0]) - (links[1].tel.d["alt"] - alt0[1])))
        time.sleep(0.1)
        assert len(seps) < 900, "program too slow"
    assert sw.status["state"] == "done", sw.status
    assert min(seps) > 8.5 and max(seps) < 11.5, (min(seps), max(seps))
    assert alt_gap < 1.6, alt_gap  # they climbed together
    for ln, (lat, lon), a in zip(links, start, alt0):
        e, n = to_en((lat, lon), ln.tel.d["lat"], ln.tel.d["lon"])
        assert abs(e - 0) < 1.5 and abs(n - 6) < 1.5, (e, n)  # left 8 then right 8: back east-west, 6 m north
        assert abs(ln.tel.d["alt"] - (a + 4)) < 0.8, ln.tel.d["alt"]
    # land both
    assert sw.group("land") is None
    _wait(lambda: all(ln.tel.d["armed"] == 0 for ln in links), 25, "landing")


def test_form_up_and_safety():
    """Form up puts drone 2 behind drone 1; a way over drone 1 is refused; the pilot's sticks stop a program;
    Stop never sends the GPS button twice within 4 s."""
    sw, links = _swarm({"speed": 8, "heading_mode": "compass", "heading": 0})
    _take_off(sw, links)
    assert sw.run(parse_program("up 4")) is None
    _wait(lambda: sw.status["state"] != "running", 20, "climb")
    assert sw.status["state"] == "done", sw.status
    # drone 2 is 10 m east (right, heading north): to the left of drone 1 means through it
    r = sw.form_up(12, "left")
    assert "would fly over it" in r, r
    assert sw.form_up(12, "behind") is None
    _wait(lambda: sw.status["state"] != "running", 25, "form up")
    assert sw.status["state"] == "done", sw.status
    a, b = [(ln.tel.d["lat"], ln.tel.d["lon"]) for ln in links]
    e, n = to_en(a, *b)
    assert abs(e) < 1.5 and abs(n + 12) < 1.5, (e, n)
    # the pilot takes drone 2's sticks during a move: the program stops, both hover
    assert sw.run(parse_program("up 6")) is None
    time.sleep(1.0)
    links[1].flight.set_sticks(0, 0.3, 0, 0)
    _wait(lambda: sw.status["state"] != "running", 3, "pilot takeover")
    assert "took Drone 2's sticks" in sw.status["msg"], sw.status
    _wait(lambda: all(ln.tel.d["flyMode"] == 0 for ln in links), 3, "hover after the stop")
    # Stop pressed twice: one GPS-button pulse per drone
    time.sleep(4.2)
    t0 = [m.last_cancel for m in sw.members]
    sw.stop_all()
    t1 = [m.last_cancel for m in sw.members]
    sw.stop_all()
    assert t1 != t0 and [m.last_cancel for m in sw.members] == t1
    assert sw.group("land") is None
    _wait(lambda: all(ln.tel.d["armed"] == 0 for ln in links), 25, "landing")


def test_close_drones_not_blocked():
    """GPS positions are a few metres off: two drones side by side are not refused (no distance check)."""
    links = [Link(SimBackend(s), _quiet, _Stub(), _Stub()) for s in ("1", "1")]  # same spot
    for ln in links:
        ln.start()
    sw = Swarm(links, ["Drone 1", "Drone 2"], _quiet, {"min_sep": 5})  # an old setting is ignored
    _wait(lambda: all(ln.tel.fresh() and ln.flight.handshake == "ok" for ln in links), 5, "both simulated drones")
    assert "min_sep" not in sw.cfg
    assert sw.group("takeoff") is None
    _wait(lambda: all(ln.tel.d["armed"] == 2 for ln in links), 12, "take-off of both")
    p = sw.plan(parse_program("up 6, left 6"), strict=True)
    assert p["problems"] == [] and "sep" not in p, p
    assert "sep" not in sw.state() and "tooClose" not in sw.state()
    assert sw.group("land") is None
    _wait(lambda: all(ln.tel.d["armed"] == 0 for ln in links), 25, "landing")
    assert math.isfinite(distance_m(0, 0, 0, 0))


def test_window_commands():
    """The cockpit's Swarm view: the list of moves kept by the ground station, settings, and (with Qt) the bridge that
    passes the window's calls and shows one drone or the other."""
    saved = {}
    links = [Link(SimBackend(str(i + 1)), _quiet, _Stub(), _Stub()) for i in range(2)]
    sw = Swarm(links, ["Drone 1", "Drone 2"], _quiet, {"speed": 4}, save=saved.update, draft=[{"dir": "up", "m": 3}])
    assert [x["dir"] for x in sw.draft] == ["up"]
    assert sw.command("add", {"dir": "left", "m": 7}) is None
    assert sw.command("addText", "kanan 2,5; maju 4") is None
    assert [(x["dir"], x["m"]) for x in sw.draft] == [("up", 3.0), ("left", 7.0), ("right", 2.5), ("forward", 4.0)]
    assert "unknown word" in sw.command("addText", "terbang tinggi")
    assert sw.command("remove", 0) is None and sw.draft[0]["dir"] == "left"
    assert "must be" in sw.command("add", {"dir": "up", "m": 900})
    assert sw.command("config", {"speed": 6, "side": "left"}) is None and sw.cfg["speed"] == 6
    assert "1 to 10" in sw.command("config", {"speed": 12})
    assert saved["swarm"]["side"] == "left" and len(saved["swarm_moves"]) == 3
    st = sw.state()
    assert [x["label"] for x in st["draft"]] == ["Left 7 m", "Right 2.5 m", "Forward 4 m"]
    assert sw.command("clear") is None and sw.draft == []
    assert sw.command("jump") == "Unknown swarm command: jump"
    try:
        from PySide6.QtCore import QCoreApplication  # noqa: F401
    except ImportError:
        print("     (no PySide6 here: the Qt bridge part skipped)")
        return
    import json
    from pindad_gcs import ui
    ctxs = [{"link": ln, "name": f"Drone {i + 1}", "spec": f"sim:{i + 1}", "log": type("L", (), {"version": 0})(),
             "media": type("M", (), {"state": lambda self: {}})(), "hub": type("H", (), {"state": lambda self: {}})(),
             "preview": None, "args": type("A", (), {"preview_port": 8081 + i})()} for i, ln in enumerate(links)]
    br = ui.Bridge(ctxs[0], ctxs, sw)
    assert br.swarm("add", json.dumps({"dir": "back", "m": 5})) == "" and sw.draft[-1]["dir"] == "back"
    assert "unknown word" in br.swarm("addText", json.dumps("xyz 3"))
    s0 = json.loads(br.state_json())
    assert s0["fleet"]["active"] == 0 and len(s0["swarm"]["drones"]) == 2 and s0["swarm"]["draft"][-1]["label"] == "Back 5 m"
    br.set("drone", "1")
    assert br.active == 1 and br.ctx is ctxs[1] and json.loads(br.state_json())["fleet"]["active"] == 1


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            t = time.monotonic()
            fn()
            print(f"ok   {name}  ({time.monotonic() - t:.0f} s)")
    print("all passed")
