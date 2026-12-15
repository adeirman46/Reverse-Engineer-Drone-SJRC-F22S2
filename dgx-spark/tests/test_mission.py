"""Mission altitude and heading tests with one simulated drone (pindad_gcs.sim), no hardware, about 40 s.

    cd dgx-spark && python3 tests/test_mission.py          (or: python3 -m pytest tests)

The drone flies its waypoints at the height it has, so the ground station first takes it to the mission's altitude
with the throttle stick, then uploads the waypoints. The drone's 8B yaw turns counter-clockwise: the ground station
shows a compass heading.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pindad_gcs.link import Link  # noqa: E402
from pindad_gcs.sim import SimBackend  # noqa: E402


class _Stub:
    def feed(self, *a):
        pass

    def start_recording(self):
        pass

    def stop_recording(self):
        pass


def _quiet(msg):
    if os.environ.get("MISSION_TEST_LOG"):
        print("   ", msg)


def _wait(cond, secs, what):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        if cond():
            return
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


def _flying(limits=None):
    sim = SimBackend("1")
    if limits:
        sim.limits = limits
    link = Link(sim, _quiet, _Stub(), _Stub())
    link.flightlog.enabled = False
    link.start()
    _wait(lambda: link.tel.fresh() and link.flight.handshake == "ok", 5, "the simulated drone")
    assert link.flight.command("takeoff") is None
    _wait(lambda: link.tel.d["armed"] == 2 and link.tel.d["alt"] >= 1.9, 12, "take-off")
    time.sleep(0.3)
    return sim, link


def _north(link, m):
    d = link.tel.d
    return [d["lat"] + m / 111195.0, d["lon"]]


def test_heading():
    """The simulator flies with a compass heading and sends it the drone's way (counter-clockwise): east is 90."""
    sim, link = _flying()
    try:
        for heading in (90.0, -90.0, 180.0, 30.0):
            sim.yaw = heading
            _wait(lambda: abs((link.tel.d["yaw"] - heading) % 360) < 0.05, 2, f"heading {heading}")
    finally:
        link.connected = False


def test_mission_climbs_then_flies():
    """2 m -> mission at 12 m: climbing (no waypoint sent yet), at 12 m the upload, then the mission at that height.
    Then a mission at 6 m from there: descending first."""
    sim, link = _flying()
    f = link.flight
    try:
        assert f.start_mission([_north(link, 15)], 12, 4, 0) is None
        assert f.mission["state"] == "climbing" and "Climbing to 12 m" in f.mission["msg"], f.mission
        time.sleep(1.0)
        assert f.climb_stick and f.climb_stick > 0.15 and not sim.wps, (f.climb_stick, sim.wps)
        _wait(lambda: f.mission["state"] == "uploading", 25, "the climb")
        assert abs(link.tel.d["alt"] - 12) <= 0.8, link.tel.d["alt"]
        _wait(lambda: f.mission["state"] == "running", 5, "the upload")
        _wait(lambda: f.mission["state"] == "idle" and "finished" in f.mission["msg"], 25, "the mission")
        assert abs(sim.alt - 12) <= 0.9, sim.alt  # the drone kept its height through the mission

        assert f.start_mission([_north(link, -10)], 6, 4, 0) is None
        assert f.mission["state"] == "climbing" and "Descending to 6 m" in f.mission["msg"], f.mission
        _wait(lambda: f.mission["state"] in ("uploading", "running"), 25, "the descent")
        assert abs(link.tel.d["alt"] - 6) <= 0.8, link.tel.d["alt"]
        _wait(lambda: f.mission["state"] == "idle", 25, "the second mission")
    finally:
        link.connected = False


def test_mission_at_current_height_uploads_at_once():
    """Fly here (the current height): no climb, straight to the upload."""
    sim, link = _flying()
    f = link.flight
    try:
        with sim.lock:
            sim.alt = 8.3  # missions start at 5 m
        _wait(lambda: abs(link.tel.d["alt"] - 8.3) < 0.15, 2, "the new height")
        alt = round(link.tel.d["alt"])
        assert f.start_mission([_north(link, 8)], alt, 4, 0) is None
        assert f.mission["state"] == "uploading", f.mission
    finally:
        link.connected = False


def test_climb_stops_at_max_altitude():
    """The drone's maximum altitude is 10 m (its 9C height-limit flag): a mission at 20 m fails with the reason."""
    sim, link = _flying(limits=(10, 1500, 10))
    f = link.flight
    try:
        assert f.start_mission([_north(link, 15)], 20, 4, 0) is None
        _wait(lambda: f.mission["state"] == "failed", 20, "the failure")
        assert "maximum altitude" in f.mission["msg"] and "Flight limits" in f.mission["msg"], f.mission
        assert f.climb_stick is None and not sim.wps
    finally:
        link.connected = False


def test_pilot_takes_over_and_stop():
    """Moving the sticks during the climb stops the mission; so does Stop."""
    sim, link = _flying()
    f = link.flight
    try:
        assert f.start_mission([_north(link, 15)], 15, 4, 0) is None
        time.sleep(0.5)
        f.set_sticks(0, 0, 0.3, 0)
        _wait(lambda: f.mission["state"] == "failed", 2, "the take-over")
        assert "took over" in f.mission["msg"] and f.climb_stick is None, f.mission
        time.sleep(0.5)
        assert f.start_mission([_north(link, 15)], 15, 4, 0) is None
        time.sleep(0.5)
        assert f.command("cancel") is None
        assert f.mission["state"] == "cancelled" and f.climb_stick is None
        before = sim.alt
        time.sleep(1.0)
        assert abs(sim.alt - before) < 0.3, (before, sim.alt)  # the stick is centred again: it holds
    finally:
        link.connected = False


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            t = time.monotonic()
            fn()
            print(f"{name}: ok ({time.monotonic() - t:.1f} s)")
    print("all passed")
