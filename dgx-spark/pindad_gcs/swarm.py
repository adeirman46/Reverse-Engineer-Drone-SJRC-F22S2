"""Two drones moved together from one window (the cockpit's Swarm view), on top of one Link per drone.

Pick a direction (up, down, left, right) and Start: both drones get the same stick at the same time and keep moving
that way until Stop. Stop centres the sticks: both hold where they are (in GPS mode they hold their position, in
attitude mode only their altitude: they drift with the wind). Left and right are each drone's own left and right, as
on its remote: face both drones the same way before take-off. Picking another direction while they move turns both
to it at once.

While they move, any of these stops both (sticks centred, both hover), with the reason for the pilot: no live data
from a drone; a drone not flying, returning home or reporting a critically low battery; flight control switched off;
the pilot moving a drone's sticks in the cockpit (the pilot takes over). The drones' own limits (maximum altitude and
distance) still apply.

"Stop both" (stop_all) also ends automatic flight on both, like the cockpit's Stop: the GPS button for 1 s, sent at
most once every 4 s per drone so that it never becomes the 3 s hold that switches GPS to attitude mode.
"""
import threading
import time

# Stick of each direction: (yaw, throttle, roll, pitch), -1..1. Moderate: about 1 m/s up or down and a walking pace
# sideways on this drone; the drone's own speed limits apply on top.
DIRS = {"up": (0, 0.45, 0, 0), "down": (0, -0.4, 0, 0), "left": (0, 0, -0.35, 0), "right": (0, 0, 0.35, 0)}
CANCEL_EVERY_S = 4.0


class Member:
    def __init__(self, index, name, link):
        self.i, self.name, self.link = index, name, link
        self.last_cancel = -100.0

    @property
    def tel(self):
        return self.link.tel

    @property
    def flight(self):
        return self.link.flight


class Swarm:
    def __init__(self, links, names, log):
        self.members = [Member(i, n, ln) for i, (ln, n) in enumerate(zip(links, names))]
        self.log = log
        self.lock = threading.RLock()
        self.dir = "up"       # the direction picked
        self.moving = False
        self.status = {"state": "idle", "msg": ""}
        self.alert = {"seq": 0, "text": "", "kind": ""}
        threading.Thread(target=self._run, name="swarm", daemon=True).start()

    def say(self, text, kind="warn"):
        self.alert = {"seq": self.alert["seq"] + 1, "text": text, "kind": kind}
        self.log(text)

    # ---------- the window's calls ----------
    def command(self, cmd, arg=None):
        """The cockpit's Swarm view: dir up|down|left|right, start, stop (hold), stopAll, takeoff, land, rth.
        Returns None, or a message for the pilot."""
        if cmd == "dir":
            return self.select(arg)
        if cmd == "start":
            return self.start()
        if cmd == "stop":
            return self.halt("Stopped: both drones hold where they are.", "ok")
        if cmd == "stopAll":
            return self.stop_all()
        if cmd in ("takeoff", "land", "rth"):
            return self.group(cmd)
        return f"Unknown swarm command: {cmd}"

    def select(self, d):
        if d not in DIRS:
            return f"Unknown direction: {d}"
        with self.lock:
            self.dir = d
            if self.moving:
                self.status = {"state": "moving", "msg": self._moving_msg()}
                self.log(f"Both drones now moving {d}.")
        return None

    def start(self):
        with self.lock:
            why = self._not_ready()
            if why:
                return why
            self.moving = True
            self.status = {"state": "moving", "msg": self._moving_msg()}
        self.say(f"Both drones moving {self.dir}.", "ok")
        return None

    def halt(self, msg, kind="ok"):
        """Stops moving: sticks centred on both, so both hover where they are."""
        with self.lock:
            was = self.moving
            self.moving = False
            for m in self.members:
                m.flight.set_auto_sticks(0, 0, 0, 0)  # centred at once; the swarm's sticks then end
            self.status = {"state": "idle" if kind == "ok" else "stopped", "msg": msg}
        if was or kind != "ok":
            self.say(msg, kind)
        return None

    def stop_all(self):
        """Stops moving and ends both drones' automatic flight (return home, missions): both hover."""
        self.halt("Stop both: both drones hover.", "ok")
        for m in self.members:
            now = time.monotonic()
            if now - m.last_cancel >= CANCEL_EVERY_S:  # a second pulse now would make a long press
                m.last_cancel = now
                m.flight.command("cancel")
        return None

    def group(self, name):
        """takeoff, land or rth for both drones; None, or the reasons (per drone)."""
        ms = self.members
        not_ready = [m.name for m in ms if not m.link.connected or not m.tel.fresh()]
        if not_ready:
            return f"No live data from {' and '.join(not_ready)}."
        if self.moving:
            self.halt("Stopped moving: " + {"takeoff": "take-off.", "land": "landing.", "rth": "returning home."}[name])
        if name == "takeoff":
            flying = [m.name for m in ms if m.tel.d["armed"] == 2]
            if flying:
                return f"{' and '.join(flying)} {'is' if len(flying) == 1 else 'are'} already flying."
            if not all(m.flight.enabled for m in ms):
                return "Flight control from this computer is off for one of the drones."
        errors = []
        for m in ms:
            if name == "land" and m.tel.d["armed"] == 0:
                continue
            r = m.flight.command(name)
            if r:
                errors.append(f"{m.name}: {r}")
        if name == "land" and all(m.tel.d["armed"] == 0 for m in ms):
            return "Neither drone's motors are running."
        if not errors:
            self.say({"takeoff": "Take off both: sent.", "land": "Land both: sent.",
                      "rth": "Return home both: sent."}[name], "ok")
        return " ".join(errors) or None

    # ---------- moving ----------
    def _moving_msg(self):
        return f"Both drones moving {self.dir}. Stop (or the space bar) holds them where they are."

    def _not_ready(self):
        for m in self.members:
            d = m.tel.d
            if not m.link.connected or not m.tel.fresh():
                return f"No live data from {m.name}."
            if d["armed"] != 2:
                return f"{m.name} is not flying: take off first (Take off both)."
            if d["flyMode"] == 1:
                return f"{m.name} is returning home: Stop both first."
            if not m.flight.enabled:
                return f"Flight control from this computer is off for {m.name}."
        return None

    def _safety(self):
        for m in self.members:
            d = m.tel.d
            if not m.link.connected or not m.tel.fresh():
                return f"No live data from {m.name}: both stopped, the other one hovers."
            if d["armed"] != 2:
                return f"{m.name} is not flying any more: both stopped."
            if d["flyMode"] == 1:
                return f"{m.name} is returning home (low battery, lost signal or its limit): both stopped."
            if d["lowBat"] >= 2:
                return f"{m.name} reports a critically low battery: both stopped."
            if not m.flight.enabled:
                return f"Flight control from this computer was switched off for {m.name}: both stopped."
            if m.flight.pilot_sticks_active():
                return f"You took {m.name}'s sticks: both stopped, the pilot flies."
        return None

    def _run(self):
        nxt = time.monotonic()
        while True:
            try:
                with self.lock:
                    if self.moving:
                        why = self._safety()
                        if why:
                            self.halt(why, "bad")
                        else:
                            for m in self.members:
                                m.flight.set_auto_sticks(*DIRS[self.dir])
            except Exception as e:  # keep the loop alive
                self.log(f"swarm loop: {e}")
            nxt += 0.1
            time.sleep(max(0.0, nxt - time.monotonic()))

    # ---------- for the window ----------
    def state(self):
        out = []
        for m in self.members:
            d = m.tel.snapshot()
            f = m.flight
            out.append({
                "name": m.name, "link": m.link.backend.name, "connected": int(m.link.connected),
                # TCP bridges: reachable (a remote may still be missing); other links count as reachable
                "bridge": int(getattr(m.link.backend, "sock", True) is not None),
                "fresh": d["fresh"], "armed": d["armed"], "flyMode": d["flyMode"], "indoor": d["indoor"],
                "gpsNum": d["gpsNum"], "gpsFine": d["gpsFine"], "hasFix": d["hasFix"], "lat": d["lat"], "lon": d["lon"],
                "alt": d["alt"], "yaw": d["yaw"], "batPct": d["batPct"], "lowBat": d["lowBat"],
                "blockers": m.tel.blockers(), "alert": dict(f.alert), "pilot": int(f.pilot_sticks_active(1.0)),
            })
        with self.lock:
            return {"drones": out, "dir": self.dir, "moving": int(self.moving), "status": dict(self.status),
                    "alert": dict(self.alert)}
