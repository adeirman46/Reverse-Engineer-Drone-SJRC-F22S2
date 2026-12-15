"""Flight commands, sent the way the official app sends them (port of Flight.java).

After a startup handshake: a control and an extend message every 100 ms with the sticks centred; a
button press is a flag held at 1 for one second. Every command is checked against live telemetry.
Results of the drone tests (props off): start motors, take off (only with the motors running), land,
waypoint upload all work; sport is the remote's button only (GPS -> attitude from the app is untested).
"""
import math
import threading
import time

from . import protocol as P

STICK_LIMIT = 0.7  # never reach the full-deflection stick combinations (motor start, compass cal, reset)
# Flight limits (68 1B 0A) accepted from the pilot, in metres
LIM_ALT = (10, 5000)
LIM_DIST = (20, 10000)
LIM_RTH = (20, 120)
# Missions: the manual and the official app allow 16 waypoints. The drone turns home when it reaches its distance
# limit, so every waypoint stays a little inside it; 1500 m while the limit is unknown.
MISSION_MAX_POINTS = 16
MISSION_LIMIT_MARGIN_M = 30
DEFAULT_DIST_LIMIT = 1500
# Mission altitude. The drone flies its waypoints at the height it has when the mission starts: the official app
# always sends the current height in the waypoints, and with 50 m in them the drone stayed at 30 m (pilot,
# 2026-12-15). So before the upload the ground station takes the drone to the mission's altitude itself, with the
# throttle stick (the drone holds its position in GPS mode meanwhile). The stick sets a climb rate, so a PD loop:
# P on the height still to go, D on the measured vertical speed (brakes before the target, as the telemetry and the
# drone lag); no I-term, the climb rate already integrates into height.
CLIMB_TOL_M = 0.8            # close enough: the barometer reads 0.1 m steps and wanders by a few decimetres
CLIMB_SETTLE_S = 1.0         # held this long inside the tolerance: at the altitude
CLIMB_KP = 0.1               # stick per metre still to go
CLIMB_KD = 0.1               # stick per m/s of vertical speed
CLIMB_MIN_STICK = 0.2        # past the stick's dead band (0.45 is about 1 m/s on this drone, see swarm.py)
CLIMB_MAX_UP, CLIMB_MAX_DOWN = 0.6, 0.45   # about 1.5 m/s up, 1 m/s down
CLIMB_STALL_S = 8.0          # no metre of progress for this long while pushing: the drone does not move


def fmt_dist(m):
    return f"{m:.0f} m" if m < 1000 else f"{m / 1000:.2f} km"


def distance_m(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.atan2(math.sqrt(a), math.sqrt(1 - a))


class Flight:
    def __init__(self, link, tel, log):
        self.link, self.tel, self.log = link, tel, log
        self.lock = threading.RLock()
        self.holds = {}    # control field -> (value, until)
        self.xholds = {}   # extend field -> until
        self.sticks = [0.0, 0.0, 0.0, 0.0]  # yaw, throttle, roll, pitch (-1..1)
        self.sticks_at = 0.0
        self.sticks_enabled = True
        # Sticks from the swarm (both drones moved together): used only while the pilot's own sticks are idle.
        self.auto_sticks = [0.0, 0.0, 0.0, 0.0]
        self.auto_sticks_at = 0.0
        self.yaw_hold = (128, 0.0)
        self.enabled = True  # send flight messages (off when another device is the pilot)
        self.handshake = "idle"
        self.mission = {"state": "idle", "msg": "", "total": 0, "acked": 0}
        self._mission = None
        self.climb_stick = None  # throttle while a mission climbs to its altitude (-1..1), else None
        self.recording = False
        self.record_start = 0.0
        self.photo_seq = 1
        self.gimbal_target, self.gimbal_sent_at = 0, 0.0
        self.takeoff_deadline = self.takeoff_at = 0.0
        self.arm_deadline = self.no_fly_check_at = 0.0
        # messages for the pilot that arrive after the command returned (shown as a toast)
        self.alert = {"seq": 0, "text": "", "kind": ""}
        # flight limits: the pilot's values (re-sent after every connection), and the sending state
        self.saved_limits = None  # (alt, dist, rth) or None
        self.limits = {"state": "idle", "msg": ""}
        self._lim = None  # {"want", "tries", "next", "sent_at"}
        self._auto_limits = False
        self.thread = None

    # ---------- loop ----------
    def start(self):
        if self.thread and self.thread.is_alive():
            return
        self.thread = threading.Thread(target=self._run, name="flight", daemon=True)
        self.thread.start()

    def _run(self):
        self._auto_limits = True
        self._handshake()
        nxt = time.monotonic()
        while self.link.connected:
            try:
                self._tick()
            except Exception as e:  # keep the loop alive
                self.log(f"flight loop: {e}")
            nxt += 0.1
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()
        self.handshake = "idle"
        self.climb_stick = None
        if self.mission["state"] in ("climbing", "uploading"):
            self._fail("The remote was disconnected.")
        if self.recording:
            self.stop_recording(send=False)

    def stop_recording(self, send=True):
        """Ends the recordings: the drone's SD card (send), the MP4 on this computer, the flight log (zipped)."""
        if send:
            self.link.send_drone(P.camera(P.CAM_RECORD_STOP))
        self.recording = False
        self.link.media.stop_recording()
        self.link.flightlog.stop()

    def _handshake(self):
        self.handshake = "relay"
        for _ in range(20):
            if not self.link.connected or self.tel.relay_reply is not None:
                break
            self.link.send_drone(P.FIX_HACK_FLY)
            time.sleep(0.1)
        self.handshake = "version"
        req = P.version_request()
        for _ in range(25):
            if not self.link.connected or self.tel.got_version:
                break
            self.link.send_drone(req)
            time.sleep(0.2)
        self.handshake = "ok" if self.tel.got_version else "no-reply"

    def _tick(self):
        now = time.monotonic()
        self._mission_tick(now)
        self._takeoff_tick(now)
        self._arm_tick(now)
        if not self.enabled:
            return
        self._limits_tick(now)
        with self.lock:
            c = dict(P.CONTROL_DEFAULTS)
            for f, (v, until) in self.holds.items():
                if now < until:
                    c[f] = v
            x = {f: 1 for f, until in self.xholds.items() if now < until}
            if self.recording:
                c["video"] = 1
            # While the app steers, set both ctrlPanel and VisionFollow like the official app's follow mode.
            sticks = None
            if self.sticks_enabled and now - self.sticks_at < 0.4:
                sticks = self.sticks
            elif now - self.auto_sticks_at < 0.4:
                sticks = self.auto_sticks
            elif self.climb_stick is not None:  # a mission going to its altitude (_climb_tick)
                sticks = [0.0, self.climb_stick, 0.0, 0.0]
            if sticks is not None:
                for name, v in zip(("rocker4", "rocker2", "rocker1", "rocker3"), sticks):
                    c[name] = max(1, min(255, round(128 + v * 127)))
                c["ctrlPanel"] = c["VisionFollow"] = 1
            if now < self.yaw_hold[1]:
                c["rocker4"] = self.yaw_hold[0]
                c["ctrlPanel"] = c["VisionFollow"] = 1
        self.link.send_drone(P.control(c))
        self.link.send_drone(P.extend(x))

    def _hold(self, field, value, seconds):
        with self.lock:
            self.holds[field] = (value, time.monotonic() + seconds)

    # ---------- commands ----------
    def set_sticks(self, yaw, thr, roll, pitch):
        def clamp(v):
            v = float(v)
            return 0.0 if math.isnan(v) else max(-STICK_LIMIT, min(STICK_LIMIT, v))
        with self.lock:
            self.sticks = [clamp(yaw), clamp(thr), clamp(roll), clamp(pitch)]
            self.sticks_at = time.monotonic()

    def set_auto_sticks(self, yaw, thr, roll, pitch):
        """Sticks from the swarm. Like set_sticks, but the pilot's own sticks win while they are used."""
        def clamp(v):
            v = float(v)
            return 0.0 if math.isnan(v) else max(-STICK_LIMIT, min(STICK_LIMIT, v))
        with self.lock:
            self.auto_sticks = [clamp(yaw), clamp(thr), clamp(roll), clamp(pitch)]
            self.auto_sticks_at = time.monotonic()

    def pilot_sticks_active(self, within=0.4):
        """True while the pilot moves this drone's virtual sticks (in its cockpit window)."""
        with self.lock:
            return (self.sticks_enabled and time.monotonic() - self.sticks_at < within
                    and any(abs(v) > 0.05 for v in self.sticks))

    def command(self, name):
        """Runs a named command; returns None on success or a message for the pilot."""
        if not self.link.connected:
            return "The remote is not connected."
        flight_cmd = not name.startswith(("photo", "record"))
        if flight_cmd and not self.enabled:
            return "Flight control from this computer is off."
        if flight_cmd and not name.startswith(("gimbal", "yaw")) and name != "cancel" and not self.tel.fresh():
            return "No live data from the drone. Is it switched on?"
        d = self.tel.d
        armed = d["armed"]
        if name == "unlock":
            if armed:
                return "The motors are already running."
            self._hold("lockUnlock", 1, 1.0)
            self.arm_deadline = time.monotonic() + 7
        elif name == "takeoff":
            if armed == 2:
                return "Already flying."
            if armed == 0:  # take-off is ignored with the motors stopped: start them first
                self._hold("lockUnlock", 1, 1.0)
                with self.lock:
                    self.takeoff_at, self.takeoff_deadline = 0.0, time.monotonic() + 7
                self.log("Take off: starting the motors first.")
                return None
            self._hold("autoTakeoff", 1, 1.0)
        elif name == "land":
            if armed == 0:
                return "The motors are not running."
            self._hold("autoLand", 1, 1.0)
        elif name == "rth":
            if armed != 2:
                return "Return to home works in flight only."
            if d["indoor"] == 1:
                return "Return to home needs GPS mode (the drone is in attitude mode)."
            if not d["gpsFine"]:
                return "Return to home needs a GPS fix."
            self._hold("goHome", 1, 1.0)
        elif name == "cancel":
            self._hold("gpsMode", 1, 1.0)
            if self.mission["state"] in ("climbing", "uploading", "running"):
                self.climb_stick = None
                self.mission.update(state="cancelled", msg="Mission cancelled.")
        elif name in ("gimbalUp", "gimbalDown"):
            now = time.monotonic()
            base = self.gimbal_target if now - self.gimbal_sent_at < 1.5 else (
                d["gimbalPos"] if d["gimbalPos"] >= 0 else self.gimbal_target)
            step = -P.GIMBAL_STEP if name == "gimbalUp" else P.GIMBAL_STEP
            self.gimbal_target = max(0, min(P.GIMBAL_MAX, base + step))
            self.gimbal_sent_at = now
            self.link.send_drone(P.gimbal_position(self.gimbal_target))
            self.link.flightlog.event("gimbal", self.gimbal_target)
            return None
        elif name == "gimbalStop":
            return None
        elif name in ("yawLeft", "yawRight"):
            if armed != 2:
                return "Turning works in flight only."
            with self.lock:
                self.yaw_hold = (128 - 45 if name == "yawLeft" else 128 + 45, time.monotonic() + 0.45)
            return None
        elif name == "clearNoFly":
            # The official app toggles the drone's take-off block with a 1 s pulse of the extend bit
            # ForbidTakeOff (on inside its no-fly-zone list, again to clear it outside). This app has no
            # such list and never sets it; this clears a block the official app left on the drone.
            if armed:
                return "Only with the motors stopped."
            if d["forbid"] != 1:
                return "The drone has no no-fly block."
            with self.lock:
                self.xholds["ForbidTakeOff"] = time.monotonic() + 1.0
            self.no_fly_check_at = time.monotonic() + 4
        elif name == "beep":
            if armed:
                return "Only with the motors stopped."
            with self.lock:
                self.xholds["MotorBeepCrtl"] = time.monotonic() + 1.0
        elif name == "photo":
            self.link.send_drone(P.camera(P.CAM_PHOTO, self.photo_seq & 0xFF))
            self.link.flightlog.event("photo", self.photo_seq)  # where and when, for the SD card's photo
            self.photo_seq = 1 if self.photo_seq >= 255 else self.photo_seq + 1
            return None
        elif name == "record":
            # Three recordings at once: the drone's SD card (full quality), the live stream as an MP4 on this
            # computer, and the flight log (live stream + position, height, attitude) zipped for mapping/map.sh.
            if self.recording:
                self.stop_recording()
            else:
                self.link.send_drone(P.camera(P.CAM_RECORD_START))
                self.recording = True
                self.record_start = time.monotonic()
                self.link.media.start_recording()
                self.link.flightlog.start()
            return None
        else:
            return f"Unknown command: {name}"
        self.log(f"{name}: sent.")
        return None

    def _takeoff_tick(self, now):
        with self.lock:
            if not self.takeoff_deadline:
                return
            armed = self.tel.d["armed"]
            if armed == 2:
                self.takeoff_deadline = 0.0
            elif now > self.takeoff_deadline:
                self.takeoff_deadline = 0.0
                self.send_alert(self._not_started("Take off"), "bad")
            elif armed == 1:
                if not self.takeoff_at:
                    self.takeoff_at = now + 1.5
                elif now >= self.takeoff_at:
                    self._hold("autoTakeoff", 1, 1.0)
                    self.takeoff_deadline = 0.0
                    self.log("Take off: sent.")

    def _arm_tick(self, now):
        if self.arm_deadline:
            if self.tel.d["armed"]:
                self.arm_deadline = 0.0
            elif now > self.arm_deadline:
                self.arm_deadline = 0.0
                self.send_alert(self._not_started("Start motors"), "bad")
        if self.no_fly_check_at and now > self.no_fly_check_at:
            self.no_fly_check_at = 0.0
            if self.tel.d["forbid"] == 0:
                self.send_alert("No-fly block cleared.", "ok")
            else:
                self.send_alert("The no-fly block is still set. Restart the drone and try again.", "bad")

    def _not_started(self, what):
        why = self.tel.blockers()
        if not why:
            return (f"{what}: the motors did not start and the drone reports no reason. Try again, or start"
                    " them with the remote's sticks (both down and outward).")
        return f"{what}: the motors did not start. " + " ".join(why)

    def send_alert(self, text, kind):
        self.alert = {"seq": self.alert["seq"] + 1, "text": text, "kind": kind}
        self.log(text)

    # ---------- flight limits ----------
    def set_limits(self, alt, dist, rth):
        """Sends the drone's flight limits; returns None when sending started, else the reason."""
        d = self.tel.d
        if not self.link.connected:
            return "The remote is not connected."
        if not self.enabled:
            return "Flight control from this computer is off."
        if not self.tel.fresh():
            return "No live data from the drone."
        if not LIM_ALT[0] <= alt <= LIM_ALT[1]:
            return "Max altitude must be 10 to 5000 m."
        if not LIM_DIST[0] <= dist <= LIM_DIST[1]:
            return "Max distance must be 20 to 10000 m."
        if not LIM_RTH[0] <= rth <= LIM_RTH[1]:
            return "Return-home altitude must be 20 to 120 m."
        if rth > alt:
            return "The return-home altitude cannot be above the max altitude."
        if d["armed"] == 2:
            if alt < d["alt"] + 5:
                return f"The drone is at {d['alt']:.0f} m: set the max altitude above that, or land first."
            if dist < d["dist"] + 10:
                return f"The drone is {d['dist']} m away: set the max distance above that, or land first."
        with self.lock:
            self._lim = {"want": (alt, dist, rth), "tries": 0, "next": 0.0, "sent_at": time.monotonic()}
            self.limits = {"state": "sending", "msg": "Sending the limits to the drone..."}
        self.log(f"Flight limits: sending max altitude {alt} m, max distance {dist} m, return altitude {rth} m.")
        return None

    def _limits_tick(self, now):
        if self._auto_limits and self.handshake in ("ok", "no-reply"):
            if self.saved_limits is None:
                self._auto_limits = False
            elif self.tel.fresh():
                self._auto_limits = False
                r = self.set_limits(*self.saved_limits)
                if r:
                    self.log("Flight limits not re-applied: " + r)
        lim = self._lim
        if self.limits["state"] != "sending" or lim is None:
            return
        got = self.tel.lim
        if got and got["at"] > lim["sent_at"]:
            a, dd, r = got["alt"], got["dist"], got["rth"]
            w = lim["want"]
            if (a, dd, r) == tuple(w):
                msg = f"The drone confirmed: max altitude {a} m, max distance {dd} m, return altitude {r} m."
                self.limits = {"state": "ok", "msg": msg}
                self.log("Flight limits: " + msg)
            else:
                msg = (f"The drone answered max altitude {a} m, max distance {dd} m, return altitude {r} m"
                       f" (asked for {w[0]}, {w[1]} and {w[2]} m): it keeps its own maximum.")
                self.limits = {"state": "ok", "msg": msg}
                self.send_alert("Flight limits: " + msg, "bad")
            return
        if now < lim["next"]:
            return
        if lim["tries"] >= 5:
            msg = "The drone did not confirm the limits. Is it switched on?"
            self.limits = {"state": "no-reply", "msg": msg}
            self.send_alert("Flight limits: " + msg, "bad")
            return
        self.link.send_drone(P.flight_limits(*lim["want"]))
        lim["tries"] += 1
        lim["next"] = now + 2.0

    def limits_state(self):
        """The interface's "limits" object (same keys as the Android app)."""
        s = dict(self.limits)
        if self.saved_limits:
            s.update(alt=self.saved_limits[0], dist=self.saved_limits[1], rth=self.saved_limits[2])
        got = self.tel.lim
        if got:
            s.update(dAlt=got["alt"], dDist=got["dist"], dRth=got["rth"])
        return s

    # ---------- waypoint mission ----------
    def start_mission(self, points, alt, speed, hover):
        d = self.tel.d
        if not self.link.connected:
            return "The remote is not connected."
        if not self.enabled:
            return "Flight control from this computer is off."
        if not self.tel.fresh():
            return "No live data from the drone."
        if d["armed"] != 2:
            return "Take off first: waypoints are flown from the air."
        if d["indoor"] == 1:
            return "Switch the drone to GPS mode first."
        if not d["gpsFine"] or not d["hasFix"]:
            return "Waiting for a GPS fix."
        if not points:
            return "Add at least one waypoint."
        if len(points) > MISSION_MAX_POINTS:
            return "At most 16 waypoints (the drone's manual allows 16)."
        if not 5 <= alt <= P.WAYPOINT_MAX_ALT_M:
            return "Altitude must be 5 to 409 m (the most a waypoint message can carry)."
        if self.tel.lim and self.tel.lim["alt"] > 0 and alt > self.tel.lim["alt"]:
            return f"The drone's max altitude is {self.tel.lim['alt']} m. Raise it in Settings › Flight limits."
        if not 1 <= speed <= 10:
            return "Speed must be 1 to 10 m/s."
        if not 0 <= hover <= 60:
            return "Hover time must be 0 to 60 s."
        if self.mission["state"] in ("climbing", "uploading"):
            return "A mission is already starting."
        # The drone measures its distance limit from home (the take-off point).
        max_dist = self.mission_distance_limit()
        home = self.tel.home
        ref = home if home else (d["lat"], d["lon"])
        for i, (lat, lon) in enumerate(points):
            dist = distance_m(ref[0], ref[1], lat, lon)
            if math.isnan(dist) or dist > max_dist - MISSION_LIMIT_MARGIN_M:
                return (f"Waypoint {i + 1} is {fmt_dist(dist)} from {'home' if home else 'the drone'}, but the"
                        f" drone's distance limit is {fmt_dist(max_dist)} (waypoints must stay"
                        f" {MISSION_LIMIT_MARGIN_M} m inside it). Raise Max distance in Settings › Flight limits"
                        " (up to 10 km).")
        now = time.monotonic()
        climb = abs(alt - d["alt"]) > CLIMB_TOL_M
        with self.lock:
            self._mission = {"points": points, "alt": alt, "speed": int(speed), "hover": int(hover),
                             "step": 0, "step_start": now, "last_send": 0.0, "saw_point": False,
                             # the climb: when it started, how far it had to go, its best so far and when
                             "climb_start": now, "climb_from": d["alt"], "best": abs(alt - d["alt"]),
                             "best_at": now, "inside_since": 0.0, "hlimit_since": 0.0}
            self.tel.waypoint_ack = -1
            if climb:
                self.mission = {"state": "climbing", "msg": self._climb_msg(alt, d["alt"]), "total": len(points),
                                "acked": 0}
            else:
                self.mission = {"state": "uploading", "msg": "Uploading waypoints...", "total": len(points),
                                "acked": 0}
        if climb:
            self.log(f"Mission: {len(points)} waypoints at {alt:.0f} m, {speed} m/s. First"
                     f" {'climbing' if alt > d['alt'] else 'descending'} from {d['alt']:.1f} m to {alt:.0f} m.")
        else:
            self.log(f"Mission: uploading {len(points)} waypoints at {alt:.0f} m, {speed} m/s.")
        return None

    @staticmethod
    def _climb_msg(alt, now_alt):
        return f"{'Climbing' if alt > now_alt else 'Descending'} to {alt:.0f} m (now {now_alt:.1f} m)..."

    def mission_distance_limit(self):
        """The distance limit missions must stay inside: the drone's confirmed one, else the one set here, else 1500 m."""
        lim = self.tel.lim
        if lim and lim["dist"] > 0:
            return lim["dist"]
        return self.saved_limits[1] if self.saved_limits else DEFAULT_DIST_LIMIT

    def clear_mission(self):
        if self.mission["state"] not in ("climbing", "uploading"):
            self.mission = {"state": "idle", "msg": "", "total": 0, "acked": 0}

    def _fail(self, why):
        self.climb_stick = None
        self.mission.update(state="failed", msg=why)
        self.log("Mission: " + why)

    def _climb_tick(self, now, m, ms):
        """The mission's first step: up (or down) to its altitude with the throttle stick, then the upload."""
        d, alt = self.tel.d, m["alt"]
        why = None
        if not self.tel.fresh():
            why = "No live data from the drone: the climb stopped."
        elif d["armed"] != 2:
            why = "The drone is not flying any more."
        elif d["indoor"] == 1:
            why = "The drone left GPS mode."
        elif d["flyMode"] == 1 or d["lowBat"] >= 2:
            why = "The drone is returning home or landing on its own (battery?)."
        elif not self.enabled:
            why = "Flight control from this computer is off."
        elif self.pilot_sticks_active():
            why = "You took over with the sticks: mission stopped."
        if why:
            self._fail(why)
            return
        if self.sticks_enabled and now - self.sticks_at < 0.4:
            m["best_at"] = now  # the pilot touches the sticks (centred, they win): paused, not stalled
        err = alt - d["alt"]
        if abs(err) <= CLIMB_TOL_M:
            self.climb_stick = 0.0  # the drone holds this height by itself
            if not m["inside_since"]:
                m["inside_since"] = now
            elif now - m["inside_since"] >= CLIMB_SETTLE_S:
                self.climb_stick = None
                m["step_start"], m["last_send"] = now, 0.0
                ms.update(state="uploading", msg=f"At {d['alt']:.1f} m. Uploading waypoints...")
                self.log(f"Mission: at {d['alt']:.1f} m after {now - m['climb_start']:.0f} s; uploading the waypoints.")
            return
        m["inside_since"] = 0.0
        # The drone reports its height limit while we push up (9C bit 64): it will not climb any further.
        if err > 0 and d.get("hLimit"):
            if not m["hlimit_since"]:
                m["hlimit_since"] = now
            elif now - m["hlimit_since"] > 1.0:
                self._fail(f"The drone stopped at its maximum altitude ({d['alt']:.0f} m). Raise Max altitude in"
                           " Settings › Flight limits, or plan the mission lower.")
                return
        else:
            m["hlimit_since"] = 0.0
        if abs(err) < m["best"] - 1.0:  # a metre closer: progress
            m["best"], m["best_at"] = abs(err), now
        elif now - m["best_at"] > CLIMB_STALL_S:
            lim = self.tel.lim["alt"] if self.tel.lim else 0
            hint = (f" Its maximum altitude is {lim} m." if lim else
                    " Its maximum altitude may be lower (beginner mode: 30 m): set it in Settings › Flight limits.")
            self._fail(f"The drone did not {'climb' if err > 0 else 'descend'}: it stayed at {d['alt']:.0f} m for"
                       f" {CLIMB_STALL_S:.0f} s.{hint if err > 0 else ''}")
            return
        u = CLIMB_KP * err - CLIMB_KD * d["vs"]
        if u * err > 0:  # pushing towards the target: always past the dead band
            u = math.copysign(max(abs(u), CLIMB_MIN_STICK), u)
        # (else it is already moving fast towards the target: the small or reverse stick brakes)
        self.climb_stick = max(-CLIMB_MAX_DOWN, min(CLIMB_MAX_UP, u))
        ms["msg"] = self._climb_msg(alt, d["alt"])

    def _mission_tick(self, now):
        m, ms = self._mission, self.mission
        if m is None:
            return
        if ms["state"] != "climbing":
            self.climb_stick = None
        if ms["state"] == "climbing":
            self._climb_tick(now, m, ms)
            return
        if ms["state"] == "running":
            if self.tel.d["flyMode"] == 4:
                m["saw_point"] = True
            elif m["saw_point"]:
                self.mission = {"state": "idle", "msg": "Mission finished.", "total": ms["total"], "acked": ms["total"]}
                self._mission = None
            return
        if ms["state"] != "uploading":
            return
        ack = self.tel.waypoint_ack
        if m["step"] <= ack < ms["total"]:
            m["step"] = ack + 1
            ms["acked"] = m["step"]
            m["step_start"], m["last_send"] = now, 0.0
        if m["step"] >= ms["total"]:
            ms.update(state="running", msg="All waypoints confirmed. Starting the mission.")
            self._hold("popublicFly", 1, 1.0)
            self.log("Mission: all waypoints confirmed, start sent.")
            return
        if now - m["step_start"] > 6:
            self._fail(f"The drone did not confirm waypoint {m['step'] + 1}.")
            return
        if now - m["last_send"] >= 0.2:
            lat, lon = m["points"][m["step"]]
            self.link.send_drone(P.waypoint(m["step"], lat, lon, m["alt"], m["speed"], m["hover"]))
            m["last_send"] = now
