"""A simulated drone behind a simulated remote, for testing the ground station and the swarm without hardware.

    python3 -m pindad_gcs --link sim:1                 one simulated drone
    python3 -m pindad_gcs --swarm sim                  two, 10 m apart (drone 2 east of drone 1)
    --link sim:2@-6.9175,107.6191                      drone 2 next to a given place (lat, lon of drone 1's spot)

It speaks the bytes of the real link (docs/PROTOCOL.md): FF 56 53 frames with the telemetry stream (8B 20 Hz;
9B, 9C, 9D, 9E 10 Hz), answers the startup handshake, the flight limits and the waypoints, and flies:
start motors, take off (to 2 m), land, return home, waypoint missions (flyMode 4, then hover at the last point),
Stop (the GPS-button pulse ends automatic flight) and the virtual sticks (only with ctrlPanel set, like the drone).
Like the real drone: missions are flown at the height the drone has (the waypoints' altitude is not used), it stops
at its maximum altitude (flight limits, 120 m until set; 9C height-limit flag) and its 8B yaw turns counter-clockwise.
GPS positions wander by a few decimetres. No video. The flight model is simple: it checks the ground station's
logic, not how the real drone flies.
"""
import math
import random
import struct
import threading
import time

from . import protocol as P

DEFAULT_ORIGIN = (-6.9175, 107.6191)
SPACING_M = 10.0      # sim:N stands (N - 1) x 10 m east of the origin
TAKEOFF_ALT = 2.0
R_EARTH = 6371000.0


def _pack(fields, n):
    v = 0
    for lo, width, val in fields:
        v |= (int(val) & ((1 << width) - 1)) << lo
    return v.to_bytes(n, "little")


def _unpack(fields, data):
    v, pos, out = int.from_bytes(data, "little"), 0, {}
    for name, width in fields:
        out[name] = (v >> pos) & ((1 << width) - 1)
        pos += width
    return out


def _tel(mid, p):
    return bytes([0x58, mid, len(p)]) + p + bytes([P.xor(bytes([mid, len(p)]) + p)])


class SimBackend:
    sends_heartbeats = False

    def __init__(self, spec):
        """spec: "N" or "N@lat,lon" (N = drone number: where it stands and its name)."""
        num, _, where = spec.partition("@")
        self.num = int(num or 1)
        origin = tuple(float(v) for v in where.split(",")) if where else DEFAULT_ORIGIN
        self.name = f"simulated drone {self.num}"
        self.ref = origin
        self.lock = threading.Lock()
        self.rnd = random.Random(self.num)
        # flight state, east / north / up in metres from the origin
        self.e, self.n, self.alt = (self.num - 1) * SPACING_M, 0.0, 0.0
        self.ve = self.vn = self.vz = 0.0
        self.yaw = 0.0
        self.home = None
        self.armed = 0
        self.fly_mode = 0
        self.takeoff = self.landing = False
        self.wps = {}
        self.mission, self.mission_i, self.hover_until = [], 0, 0.0
        self.rth_alt = 30
        self.limits = (120, 1500, 30)
        self.at_limit = False
        self.bat = 12.35
        self.gps_off = [0.0, 0.0]
        self.prev = {}
        self.ctrl = dict(P.CONTROL_DEFAULTS)
        self.ctrl_at = 0.0
        self.seq = 0
        self.link = None

    # ---------- backend interface ----------
    def start(self, link):
        self.link = link
        threading.Thread(target=self._run, name=f"sim-{self.num}", daemon=True).start()

    def send_frame(self, ftype, payload, seq):
        if ftype == 6:
            with self.lock:
                self._on_drone_message(bytes(payload))
        return True

    # ---------- the remote's frames ----------
    def _frame(self, ftype, payload):
        self.seq = (self.seq + 1) & 0xFFFF
        return (b"\xff\x56\x53" + struct.pack("<HHH", self.seq, len(payload), ftype)
                + bytes([P.xor(payload), 0]) + payload)

    def _reply(self, ftype, payload):
        if self.link is not None:
            self.link.on_bytes(self._frame(ftype, payload))

    def _on_drone_message(self, p):
        if p == P.FIX_HACK_FLY:
            self._reply(6, b"\xff\x53\x54\x24\x01")
            return
        if len(p) < 4 or p[0] != 0x68:
            return  # camera and gimbal commands: nothing to simulate
        mid, data = p[1], p[3:3 + p[2]]
        if mid == 0x7E:
            self._reply(5, _tel(0xFE, f"SIM-F22S2-{self.num}".ljust(12).encode() + b"000.000.0000"))
        elif mid == 0x01 and len(data) == 13:
            self._on_control(_unpack(P.CONTROL_FIELDS, data))
        elif mid == 0x04 and len(data) == 12:
            lon, lat, tail = struct.unpack("<iiI", data)
            idx = tail & 0x1F
            self.wps[idx] = (lat / 1e7, lon / 1e7, (tail >> 5 & 0xFFF) / 10, tail >> 17 & 0x7F, tail >> 24 & 0xFF)
            self._reply(5, _tel(0x84, bytes([idx])))
        elif mid == 0x1B and len(data) == 10:
            _, _, alt, dist, rth, _ = struct.unpack("<BBHHHH", data)
            self.limits = (min(alt, 500), min(dist, 6000), rth)
            self.rth_alt = rth
            name = f"SIM-F22S2-{self.num}".ljust(12).encode() + b"000.000.0000"
            self._reply(5, _tel(0xAB, name + struct.pack("<HHHH", *self.limits, 0)))

    def _on_control(self, c):
        def pressed(f):
            return c[f] and not self.prev.get(f)
        if pressed("lockUnlock") and self.armed == 0:
            self.armed = 1
            self.home = (self.e, self.n)
        if pressed("autoTakeoff") and self.armed == 1:
            self.armed, self.takeoff, self.landing, self.fly_mode = 2, True, False, 0
        if pressed("autoLand") and self.armed:
            self.landing, self.takeoff, self.fly_mode = True, False, 0
            if self.armed == 1:
                self.armed, self.landing = 0, False
        if pressed("goHome") and self.armed == 2:
            self.fly_mode, self.landing = 1, False
        if pressed("gpsMode") and self.fly_mode in (1, 4):
            self.fly_mode, self.mission = 0, []  # Stop: automatic flight ends, the drone hovers
        if pressed("popublicFly") and self.armed == 2 and self.wps:
            self.mission = [self.wps[i] for i in sorted(self.wps)]
            self.wps, self.mission_i, self.hover_until, self.fly_mode = {}, 0, 0.0, 4
        self.prev = c
        self.ctrl, self.ctrl_at = c, time.monotonic()

    # ---------- flight ----------
    def _approach(self, ve, vn, dt, tau=0.6):
        k = min(1.0, dt / tau)
        self.ve += (ve - self.ve) * k
        self.vn += (vn - self.vn) * k

    def _step(self, dt):
        now = time.monotonic()
        c = self.ctrl if now - self.ctrl_at < 0.5 else P.CONTROL_DEFAULTS
        if self.armed == 2:
            self.bat -= 0.0008 * dt
        want_ve = want_vn = vz = 0.0
        if self.landing:
            vz = -0.8
        elif self.takeoff:
            vz = 1.0
            if self.alt >= TAKEOFF_ALT:
                self.takeoff, vz = False, 0.0
        elif self.fly_mode == 4 and self.mission:
            lat, lon, alt, speed, hover = self.mission[self.mission_i]
            te, tn = self.to_en(lat, lon)
            de, dn = te - self.e, tn - self.n
            d = math.hypot(de, dn)
            v = min(max(speed, 1), 0.8 * d + 0.2)
            if d > 0.05:
                want_ve, want_vn = de / d * v, dn / d * v
                self.yaw = math.degrees(math.atan2(de, dn))
            # The real drone keeps its height through a mission (the ground station climbs first, flight.py).
            if d < 0.5:
                if not self.hover_until:
                    self.hover_until = now + hover
                elif now >= self.hover_until:
                    self.mission_i += 1
                    self.hover_until = 0.0
                    if self.mission_i >= len(self.mission):
                        self.fly_mode, self.mission = 0, []  # last point reached: hover there
        elif self.fly_mode == 1 and self.home is not None:
            if self.alt < self.rth_alt - 0.5:
                vz = 2.0
            else:
                de, dn = self.home[0] - self.e, self.home[1] - self.n
                d = math.hypot(de, dn)
                v = min(6.0, 0.8 * d + 0.2)
                if d > 0.5:
                    want_ve, want_vn = de / d * v, dn / d * v
                else:
                    self.fly_mode, self.landing = 0, True
        elif self.armed == 2 and c.get("ctrlPanel"):
            def axis(name):
                v = (c[name] - 128) / 127
                return 0.0 if abs(v) < 0.05 else v
            yaw = math.radians(self.yaw)
            fwd, right = axis("rocker3") * 8, axis("rocker1") * 8
            want_ve = fwd * math.sin(yaw) + right * math.cos(yaw)
            want_vn = fwd * math.cos(yaw) - right * math.sin(yaw)
            vz = axis("rocker2") * 3.0
            self.yaw = (self.yaw + axis("rocker4") * 90 * dt + 180) % 360 - 180
        if self.armed == 2:
            self._approach(want_ve, want_vn, dt)
        else:
            self.ve = self.vn = 0.0
        self.vz = vz
        self.e += self.ve * dt
        self.n += self.vn * dt
        self.alt = max(0.0, self.alt + vz * dt)
        self.at_limit = self.armed == 2 and self.alt >= self.limits[0]
        if self.at_limit:  # the drone's maximum altitude (68 1B flight limits)
            self.alt = float(self.limits[0])
        if self.landing and self.alt <= 0.0:
            self.armed, self.landing, self.fly_mode = 0, False, 0
            self.ve = self.vn = 0.0
        for i in range(2):  # GPS wander, a few decimetres
            self.gps_off[i] = 0.97 * self.gps_off[i] + self.rnd.gauss(0, 0.05)

    def to_en(self, lat, lon):
        return (math.radians(lon - self.ref[1]) * R_EARTH * math.cos(math.radians(self.ref[0])),
                math.radians(lat - self.ref[0]) * R_EARTH)

    def latlon(self, e, n):
        return (self.ref[0] + math.degrees(n / R_EARTH),
                self.ref[1] + math.degrees(e / (R_EARTH * math.cos(math.radians(self.ref[0])))))

    # ---------- telemetry ----------
    def _telemetry(self, slow):
        lat, lon = self.latlon(self.e + self.gps_off[0], self.n + self.gps_off[1])
        yaw = round(-self.yaw * 100)  # 8B yaw turns counter-clockwise (docs/PROTOCOL.md 5.1); self.yaw is a heading
        p8 = _pack([(0, 16, 0), (16, 16, 0), (32, 16, yaw),
                    (48, 8, 0xEF), (63, 7, round(self.bat * 10)), (75, 2, self.armed), (77, 4, self.fly_mode),
                    (87, 1, self.takeoff), (88, 1, self.landing), (90, 5, 14), (95, 1, 1), (103, 2, 1)], 14)
        out = _tel(0x8B, p8)
        if slow:
            pct = max(0, min(100, math.floor((self.bat - 10.4) * 50)))
            p9c = _pack([(0, 10, 40), (10, 12, round(self.bat * 100)), (32, 1, 0), (33, 7, pct), (54, 7, 85),
                         (64, 1, self.at_limit), (82, 4, 1 if self.fly_mode == 1 else 0)], 12)
            home = self.home or (self.e, self.n)
            dist = round(math.hypot(self.e - home[0], self.n - home[1]))
            hs = min(255, round(math.hypot(self.ve, self.vn) * 10))
            p9d = struct.pack("<iihhBb", round(lon * 1e7), round(lat * 1e7), round(self.alt * 10), dist, hs,
                              max(-128, min(127, round(self.vz * 10))))
            p9e = struct.pack("<hHBBHBBH", 0, 65535, 0, 255, 0, 128, 255, 0)  # 5: emergency, 9: low-battery countdown
            c = self.ctrl
            p9b = bytes(24) + bytes([c["rocker1"] - 1 if c["rocker1"] else 0, c["rocker3"] - 1 if c["rocker3"] else 0,
                                     c["rocker2"] - 1 if c["rocker2"] else 0, c["rocker4"] - 1 if c["rocker4"] else 0])
            p9b += struct.pack("<HHHH", *([1600] * 4 if self.armed == 2 else [1200] * 4 if self.armed else [0] * 4))
            out += _tel(0x9C, p9c) + _tel(0x9D, p9d) + _tel(0x9E, p9e) + _tel(0x9B, p9b)
        return out

    def _run(self):
        time.sleep(0.5)
        self.link.on_connected(True)
        dt, tick, nxt = 0.05, 0, time.monotonic()
        while True:
            with self.lock:
                self._step(dt)
                data = self._frame(5, self._telemetry(tick % 2 == 0))
            self.link.on_bytes(data)
            tick += 1
            nxt += dt
            time.sleep(max(0.0, nxt - time.monotonic()))
