"""Offline tests of the ground station logic (no drone, no remote, about 15 s).

    cd dgx-spark && python3 tests/test_offline.py          (or: python3 -m pytest tests)

Known answers for the limits message come from the official app's native encoder (convertHy1BSetInfo).
"""
import os
import random
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pindad_gcs import protocol as P  # noqa: E402
from pindad_gcs.battery import BatteryEstimator  # noqa: E402
from pindad_gcs.link import Link  # noqa: E402


def test_flight_limits_message():
    assert P.flight_limits(10, 20, 20).hex() == "681b0a00000a001400140000001b"
    assert P.flight_limits(120, 1500, 30).hex() == "681b0a00007800dc051e000000ae"
    assert P.flight_limits(500, 2000, 120).hex() == "681b0a0000f401d007780000004b"


def test_settings_replies():
    ab = b"HF-SH-F22N7R406.024.0509" + struct.pack("<HHHH", 500, 2000, 40, 0)
    assert struct.unpack_from("<HHH", ab, 24) == (500, 2000, 40)
    nine_a = bytearray(28)
    v = 120 | 1500 << 10 | 30 << 22
    nine_a[24:28] = v.to_bytes(4, "little")
    assert (P.bits(nine_a, 192, 10), P.bits(nine_a, 202, 12), P.bits(nine_a, 214, 10)) == (120, 1500, 30)


def test_battery_steady_in_flight():
    """Simulated flight: true charge drains 3 %/min; the drone's own % = true - voltage sag (16 %, 24 % in
    fast flight) with noise. The shown % stays within 3 % of the truth and never rises in flight."""
    rnd = random.Random(3)
    e, t, soc, worst, last = BatteryEstimator(), 0, 76.0, 0.0, None

    def step(armed, sag):
        nonlocal t
        e.update(max(0, min(100, int(soc - sag + rnd.uniform(-1.2, 1.2)))), armed, 0, t)
        t += 100

    for _ in range(300):
        step(0, 0)
    for _ in range(20):
        step(1, 2)
    for i in range(2700):
        soc -= 3 / 600
        step(2, 16 + (8 if 900 <= i < 1200 else 0))
        shown = e.percent()
        if last is not None:
            assert shown <= last, "rose in flight"
        last = shown
        worst = max(worst, abs(shown - soc))
    assert worst <= 3.5, worst
    for i in range(200):  # landed: the voltage recovers, the number must not jump up
        step(0, max(0, 6 - i * 0.06))
        assert e.percent() <= last + 1
    assert abs(e.percent() - soc) <= 2.5


class _Backend:
    sends_heartbeats = False
    name = "test"

    def __init__(self):
        self.sent = []

    def start(self, link):
        pass

    def send_frame(self, ftype, payload, seq):
        self.sent.append((time.monotonic(), ftype, payload))
        return True


class _Stub:
    def feed(self, *a):
        pass

    def start_recording(self):
        pass

    def stop_recording(self):
        pass


def _pack(fields, n):
    v = 0
    for lo, width, val in fields:
        v |= (val & ((1 << width) - 1)) << lo
    return v.to_bytes(n, "little")


def _msg(mid, p):
    x = mid ^ len(p)
    for b in p:
        x ^= b
    return bytes([0x58, mid, len(p)]) + p + bytes([x])


def _frame(ftype, payload):
    return b"\xff\x56\x53\x00\x00" + struct.pack("<HH", len(payload), ftype) + b"\x00\x01" + payload


def test_flight_logic():
    st = dict(armed=0, lowBat=1, sensors=0xEF, gpsNum=20, gpsFine=1, forbid=0, magInt=212, magCal=1,
              batPct=39, batV=11.18, indoor=0)
    be = _Backend()
    link = Link(be, lambda m: None, _Stub(), _Stub())
    link.tel.relay_reply, link.tel.got_version = 2, True  # skip the startup handshake
    stop = threading.Event()

    def feed():
        while not stop.is_set():
            p8 = _pack([(48, 8, st["sensors"]), (70, 2, st["lowBat"]), (75, 2, st["armed"]), (90, 5, st["gpsNum"]),
                        (95, 1, st["gpsFine"]), (109, 1, st["forbid"])], 14)
            p9 = _pack([(0, 10, st["magInt"]), (10, 12, round(st["batV"] * 100)), (32, 1, st["indoor"]),
                        (33, 7, st["batPct"]), (73, 1, st["magCal"])], 12)
            link.on_bytes(_frame(5, _msg(0x8B, p8) + _msg(0x9C, p9)))
            time.sleep(0.1)

    threading.Thread(target=feed, daemon=True).start()
    try:
        link.start()
        link.on_connected(True)
        time.sleep(1.0)
        f = link.flight
        # 1. the drone does not start: the message gives its reasons, not GPS
        assert f.command("takeoff") is None
        time.sleep(7.6)
        a = f.alert["text"]
        assert "Compass disturbed here (interference 212" in a and "low battery (11.18 V)" in a
        assert "attitude mode" in a and "needs a GPS fix" not in a  # GPS is fine (20 satellites)
        # 2. motors start: take-off follows 1.5 s later
        st.update(magInt=60, magCal=0, lowBat=0)
        time.sleep(0.3)
        assert link.tel.blockers() == []
        assert f.command("takeoff") is None
        time.sleep(0.5)
        st["armed"] = 1
        t0 = time.monotonic()
        time.sleep(2.2)
        assert any(s[0] > t0 and s[2][:3] == b"\x68\x01\x0d" and P.bits(s[2][3:16], 51, 1) for s in be.sent)
        st["armed"] = 2
        # 3. flight limits: sent until the drone answers; its answer is reported
        assert f.set_limits(5000, 3000, 60) is None
        time.sleep(0.4)
        assert [s for s in be.sent if s[2] == P.flight_limits(5000, 3000, 60)]
        link.on_bytes(_frame(5, _msg(0xAB, b"HF-SH-F22N7R406.024.0509" + struct.pack("<HHHH", 500, 3000, 60, 0))))
        time.sleep(0.3)
        s = f.limits_state()
        assert s["state"] == "ok" and s["dAlt"] == 500 and "keeps its own maximum" in s["msg"]
        link.tel.d["alt"] = 50.0
        assert "set the max altitude above" in f.set_limits(30, 3000, 20)
        link.tel.d["alt"] = 0.0
        # 4. no-fly block left by the official app: one 1 s ForbidTakeOff pulse, then the result
        st.update(armed=0, forbid=1)
        time.sleep(0.3)
        t0 = time.monotonic()
        assert f.command("clearNoFly") is None
        time.sleep(1.3)
        pulse = [s for s in be.sent if s[0] > t0 and s[2][:3] == b"\x68\x0b\x08" and P.bits(s[2][3:11], 21, 1)]
        assert 8 <= len(pulse) <= 11
        st["forbid"] = 0
        time.sleep(3.2)
        assert f.alert["text"] == "No-fly block cleared."
    finally:
        stop.set()
        link.connected = False


def test_compass_reasons():
    """Compass flag 9C bit 73 with a normal field: ask for a calibration, do not say the place is disturbed."""
    link = Link(_Backend(), lambda m: None, _Stub(), _Stub())
    t = link.tel
    t.last_8b = time.monotonic()  # fresh
    t.d.update(sensors=0xEF, magInt=14, magCal=1, indoor=1, gpsFine=0)
    r = " ".join(t.blockers())
    assert "asks for a compass calibration" in r and "(its magnetic interference, 14, is normal here)" in r, r
    assert "disturbed" not in r, r
    t.d.update(magInt=212)
    r = " ".join(t.blockers())
    assert "Compass disturbed here (interference 212" in r and "asks for a compass calibration" not in r, r


def test_mission_distance():
    """Waypoints: at most 16; measured from home; inside the drone's confirmed distance limit (else the one set
    here, else 1500 m) by 30 m."""
    home = (-6.1758, 106.8263)
    north = lambda m: [home[0] + m / 111195.0, home[1]]  # noqa: E731
    be = _Backend()
    link = Link(be, lambda m: None, _Stub(), _Stub())
    link.tel.relay_reply, link.tel.got_version = 2, True
    stop = threading.Event()

    def feed():
        p8 = _pack([(48, 8, 0xEF), (75, 2, 2), (90, 5, 18), (95, 1, 1)], 14)
        p9c = _pack([(10, 12, 1150), (33, 7, 50)], 12)
        p9d = struct.pack("<iihhBb", round(home[1] * 1e7), round(home[0] * 1e7), 300, 0, 0, 0)
        while not stop.is_set():
            link.on_bytes(_frame(5, _msg(0x9D, p9d) + _msg(0x9C, p9c) + _msg(0x8B, p8)))
            time.sleep(0.1)

    threading.Thread(target=feed, daemon=True).start()
    try:
        link.start()
        link.on_connected(True)
        time.sleep(0.6)
        f = link.flight
        assert link.tel.home is not None
        assert "At most 16" in f.start_mission([north(100)] * 17, 30, 4, 2)
        r = f.start_mission([north(100), north(1600)], 30, 4, 2)  # limit unknown: 1500 m
        assert r.startswith("Waypoint 2 is 1.60 km from home") and "limit is 1.50 km" in r, r
        f.saved_limits = [120, 6000, 30]
        link.on_bytes(_frame(5, _msg(0xAB, b"HF-SH-F22N7R406.024.0509" + struct.pack("<HHHH", 120, 500, 30, 0))))
        time.sleep(0.2)
        r = f.start_mission([north(900)], 30, 4, 2)  # the drone kept 500 m: its answer wins
        assert r.startswith("Waypoint 1 is 900 m from home") and "limit is 500 m" in r, r
        link.on_bytes(_frame(5, _msg(0xAB, b"HF-SH-F22N7R406.024.0509" + struct.pack("<HHHH", 120, 6000, 30, 0))))
        time.sleep(0.2)
        assert "limit is 6.00 km" in f.start_mission([north(5980)], 30, 10, 2)  # within 30 m of the limit
        assert f.start_mission([north(2000), north(5900)], 30, 10, 2) is None
        assert f.mission["state"] == "uploading" and f.mission["total"] == 2
        assert f.start_mission([north(100)], 30, 4, 2) == "A mission is already starting."
    finally:
        stop.set()
        link.connected = False


def _video_frame(n, key):
    """A video payload as the remote sends it: the 44-byte header, then an H.265 access unit (a VPS first on
    keyframes, so the hub recognises the codec, then a slice)."""
    au = (b"\x00\x00\x00\x01\x40\x01\x0c\x01\xff\xff" if key else b"") + b"\x00\x00\x00\x01\x26\x01" + bytes([n]) * 40
    hdr = bytearray(44)
    hdr[0:4] = b"\x00\x00\x01" + (b"\xa1" if key else b"\xa0")
    struct.pack_into("<H", hdr, 10, n)
    struct.pack_into("<i", hdr, 16, len(au))
    struct.pack_into("<HH", hdr, 24, 720, 1280)
    struct.pack_into("<I", hdr, 36, n * 33333)
    return bytes(hdr) + au


def test_flight_log_zip():
    """Record: video frames (from the first keyframe) and telemetry on one clock, the pilot's photo and gimbal, then
    one zip with all of it, which the window is told about."""
    import csv
    import io
    import json
    import tempfile
    import zipfile
    from pindad_gcs.video import VideoHub

    folder = tempfile.mkdtemp(prefix="flightlog-test-")
    saved = []

    class _Media(_Stub):
        def __init__(self):
            self.folder = folder

        def notify_saved(self, path, mime):
            saved.append((path, mime))

    link = Link(_Backend(), lambda m: None, VideoHub(lambda m: None), _Media())
    link.connected = True
    link.tel.relay_reply, link.tel.got_version = 2, True
    link.tel.d["fc"] = "HF-SH-TEST"
    f = link.flight

    def pos(lat, lon, alt_dm):
        return _frame(5, _msg(0x9D, struct.pack("<iihhBb", round(lon * 1e7), round(lat * 1e7), alt_dm, 40, 52, 0)))

    # yaw -90.00: the drone's yaw turns counter-clockwise, so it faces east (heading 90)
    att = _frame(5, _msg(0x8B, struct.pack("<hhh", 150, -320, -9000) + bytes(8)))
    gimbal = _frame(5, _msg(0x9E, struct.pack("<hH", 90, 345) + bytes(6)))
    link.on_bytes(_frame(3, _video_frame(1, True)) + pos(-6.9, 107.6, 300))  # before recording: not logged
    assert f.command("record") is None and link.flightlog.active
    link.on_bytes(_frame(3, _video_frame(2, False)))                       # no keyframe yet: not in the video
    link.on_bytes(pos(-6.935, 107.650, 305) + att)
    for n in range(3, 8):
        link.on_bytes(_frame(3, _video_frame(n, n == 3)))
        link.on_bytes(pos(-6.935 + n * 1e-5, 107.650, 305 + n) + gimbal)
        time.sleep(0.01)
    assert f.command("gimbalDown") is None and f.command("photo") is None
    link.on_bytes(att)
    assert f.command("record") is None and not link.flightlog.active
    for _ in range(100):
        if saved:
            break
        time.sleep(0.05)
    assert saved and saved[0][1] == "application/zip", saved
    path = saved[0][0]
    assert path.startswith(os.path.join(folder, "Flights", "FLIGHT_")) and path.endswith(".zip"), path
    assert not os.path.exists(path[:-4]), "the work folder stays only when the zip fails"
    with zipfile.ZipFile(path) as z:
        assert sorted(z.namelist()) == ["README.txt", "events.csv", "frames.csv", "meta.json", "telemetry.csv",
                                        "video.h265"], z.namelist()
        rows = lambda name: list(csv.DictReader(io.TextIOWrapper(z.open(name), encoding="utf-8")))  # noqa: E731
        frames, tel, events = rows("frames.csv"), rows("telemetry.csv"), rows("events.csv")
        video, meta = z.read("video.h265"), json.loads(z.read("meta.json"))
    # The video: the five frames from the first keyframe on, back to back; frames.csv says where each one is.
    assert [int(r["index"]) for r in frames] == [0, 1, 2, 3, 4] and frames[0]["key"] == "1", frames
    assert [int(r["drone_us"]) for r in frames] == [n * 33333 for n in range(3, 8)]
    offset = 0
    for r in frames:
        assert int(r["offset"]) == offset
        offset += int(r["size"])
    assert offset == len(video) and video.startswith(b"\x00\x00\x00\x01\x40\x01")
    # Telemetry: the state after each message, on the frames' clock.
    msgs = [r["msg"] for r in tel]
    assert msgs.count("9D") == 6 and msgs.count("8B") == 2 and msgs.count("9E") == 5, msgs
    last = [r for r in tel if r["msg"] == "9D"][-1]
    assert (last["lat"], last["lon"], last["alt"], last["hs"]) == ("-6.9349300", "107.6500000", "31.2", "5.2"), last
    a = [r for r in tel if r["msg"] == "8B"][0]
    assert (a["roll"], a["pitch"], a["yaw"]) == ("1.50", "-3.20", "90.00"), a
    assert [r for r in tel if r["msg"] == "9E"][0]["terrain"] == "345"
    t_frame = [float(r["t"]) for r in frames]
    t_9d = [float(r["t"]) for r in tel if r["msg"] == "9D"]
    assert t_frame == sorted(t_frame) and t_frame[0] <= t_9d[1] <= t_frame[1], (t_frame, t_9d)
    assert [e["event"] for e in events] == ["record_start", "gimbal", "photo", "record_stop"], events
    assert events[1]["value"] == "9" and events[2]["value"] == "1"
    v = meta["video"]
    assert (meta["format"], v["file"], v["codec"], v["width"], v["height"], v["frames"], v["bytes"]) == \
        ("pindad-flight-log", "video.h265", "h265", 1280, 720, 5, len(video)), meta
    assert meta["drone"]["flight_controller"] == "HF-SH-TEST" and meta["telemetry"]["rows"] == len(tel)


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print("ok  ", name)
    print("all passed")
