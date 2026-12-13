"""Two drones that move together (swarm), on top of one Link per drone.

A program is a list of moves, for example "up 10, left 15, right 30". Both drones make each move at the same time:

- up / down: both climb or descend with the throttle stick until their altitude reaches the target. The one that
  gets ahead waits for the other, so they climb together.
- forward / back / left / right: each drone flies to its own target with a one-waypoint mission (the cockpit's
  "Fly here"), uploaded to both drones first and started on both in the same tick, at the same speed.

Directions are taken from a heading: drone 1's nose when the program starts (left = left in drone 1's video), or a
compass heading. Every target is a drone's start position plus the sum of the moves so far: both get the same
moves, so they keep their places relative to each other, and small arrival errors do not add up from move to move.
"Form up" puts drone 2 at a set distance to the right, left, behind or ahead of drone 1 first. There is no check of
the distance between the drones: it would come from two GPS positions, each a few metres off, which says little
when the drones are close (the pilot keeps them apart).

Safety, checked 10 times a second while a program runs (any one stops it, and both drones hover):
- no live data from a drone; a drone not flying, returning home, or reporting low battery;
- the pilot moving a drone's sticks in its cockpit window (the pilot takes over);
- a waypoint the drone does not confirm, start or reach in time; a climb that does not move.
Stopping is the cockpit's Stop (the GPS button for 1 s: automatic flight ends, the drone hovers), sent at most once
every 4 s per drone, so that it never becomes the 3 s hold that switches the drone from GPS to attitude mode.
"""
import math
import re
import threading
import time

from . import protocol as P
from .flight import MISSION_LIMIT_MARGIN_M, distance_m

R_EARTH = 6371000.0
MIN_WAYPOINT_ALT = 5.0     # a waypoint below 5 m is refused (Flight.start_mission)
MAX_STEPS = 30
H_RANGE = (1.0, 1000.0)    # metres per horizontal move
V_RANGE = (0.5, 200.0)     # metres per vertical move
VERT_STICK = 0.5           # most throttle stick the swarm uses (of 0.7 allowed)
ARRIVE_BAND_M = 0.4        # altitude counted as reached
CANCEL_EVERY_S = 4.0
VERT_RATE_GUESS = 1.0      # m/s, for the time estimate only

DIRS = {  # (forward, right, up) unit of each direction
    "up": (0, 0, 1), "down": (0, 0, -1), "forward": (1, 0, 0), "back": (-1, 0, 0),
    "left": (0, -1, 0), "right": (0, 1, 0),
}
WORDS = {
    "up": "up", "naik": "up", "atas": "up", "climb": "up", "keatas": "up",
    "down": "down", "turun": "down", "bawah": "down", "descend": "down", "kebawah": "down",
    "left": "left", "kiri": "left", "kekiri": "left",
    "right": "right", "kanan": "right", "kekanan": "right",
    "forward": "forward", "forwards": "forward", "fwd": "forward", "ahead": "forward", "maju": "forward",
    "depan": "forward", "kedepan": "forward",
    "back": "back", "backward": "back", "backwards": "back", "mundur": "back", "belakang": "back",
    "kebelakang": "back",
}
FILLER = {"ke", "m", "meter", "meters", "metre", "metres", "sejauh", "by", "to", "the", "go", "move", "fly",
          "terbang", "bergerak", "geser", "sebanyak", "setinggi", "and", "dan", "x"}
ARROWS = {"up": "↑", "down": "↓", "left": "←", "right": "→", "forward": "⇡", "back": "⇣"}
DEFAULTS = {"speed": 3, "heading_mode": "drone1", "heading": 0, "spacing": 10, "side": "right"}
FORM_CLEAR_M = 3.0         # Form up: drone 2's straight way to its place must not pass over drone 1
SIDES = {"right": (0, 1), "left": (0, -1), "behind": (-1, 0), "ahead": (1, 0)}  # (forward, right)


# ---------------------------------------------------------------- geometry

def to_en(ref, lat, lon):
    """East, north in metres of (lat, lon) from ref (flat earth: fine over a few km)."""
    return (math.radians(lon - ref[1]) * R_EARTH * math.cos(math.radians(ref[0])),
            math.radians(lat - ref[0]) * R_EARTH)


def from_en(ref, e, n):
    return (ref[0] + math.degrees(n / R_EARTH),
            ref[1] + math.degrees(e / (R_EARTH * math.cos(math.radians(ref[0])))))


def frame_axes(heading):
    """Unit vectors (east, north) of forward and right for a compass heading in degrees."""
    h = math.radians(heading)
    return (math.sin(h), math.cos(h)), (math.cos(h), -math.sin(h))


def seg_point_dist(a, b, p):
    """Distance from point p to the segment a-b (2D)."""
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(ax + t * dx - p[0], ay + t * dy - p[1])


def compass(h):
    return ["N", "NE", "E", "SE", "S", "SW", "W", "NW"][round((h % 360) / 45) % 8]


def fmt_m(m):
    return f"{m:.0f} m" if abs(m - round(m)) < 0.05 else f"{m:.1f} m"


# ---------------------------------------------------------------- program text

def parse_program(text):
    """"up 10, left 15, right 30" (also "naik 10 lalu ke kiri 15 m") -> [{"dir", "m"}]. Raises ValueError."""
    steps = []
    parts = re.split(r"[;\n]+|,(?!\d)|\bthen\b|\blalu\b|\bkemudian\b|\bterus\b|\bdan\b|\band\b", text.lower())
    for part in parts:
        part = part.strip()
        if not part:
            continue
        words = re.findall(r"[a-z]+|\d+(?:[.,]\d+)?", part)
        dirs = [WORDS[w] for w in words if w in WORDS]
        nums = [float(w.replace(",", ".")) for w in words if w[0].isdigit()]
        unknown = [w for w in words if not w[0].isdigit() and w not in WORDS and w not in FILLER]
        if unknown:
            raise ValueError(f"\"{part}\": unknown word \"{unknown[0]}\" (use up, down, left, right, forward, back)")
        if len(dirs) != 1 or len(nums) != 1:
            raise ValueError(f"\"{part}\": give one direction and one distance, like \"left 15\"")
        steps.append(check_step({"dir": dirs[0], "m": nums[0]}))
    if not steps:
        raise ValueError("No moves: write for example \"up 10, left 15, right 30\".")
    if len(steps) > MAX_STEPS:
        raise ValueError(f"At most {MAX_STEPS} moves in one program.")
    return steps


def check_step(s):
    d, m = s.get("dir"), float(s.get("m", 0))
    if d not in DIRS:
        raise ValueError(f"Unknown direction {d!r}.")
    lo, hi = V_RANGE if d in ("up", "down") else H_RANGE
    if not (lo <= m <= hi) or math.isnan(m):
        raise ValueError(f"{d.capitalize()} {fmt_m(m)}: a move {d} must be {fmt_m(lo)} to {fmt_m(hi)}.")
    return {"dir": d, "m": round(m, 1)}


def step_label(s):
    return f"{s['dir'].capitalize()} {fmt_m(s['m'])}"


# ---------------------------------------------------------------- the swarm

class Member:
    def __init__(self, index, name, link):
        self.i, self.name, self.link = index, name, link
        self.last_cancel = -100.0
        self.saw_mission = False
        self.climb = None  # per-move climb state

    @property
    def tel(self):
        return self.link.tel

    @property
    def flight(self):
        return self.link.flight

    def pos(self):
        """(lat, lon) when the drone has a live GPS position, else None."""
        d = self.tel.d
        if self.tel.fresh() and d["hasFix"]:
            return d["lat"], d["lon"]
        return None


class Swarm:
    def __init__(self, links, names, log, cfg=None, save=None, draft=None):
        self.members = [Member(i, n, ln) for i, (ln, n) in enumerate(zip(links, names))]
        self.log = log
        self.cfg = dict(DEFAULTS)
        self.cfg.update({k: v for k, v in (cfg or {}).items() if k in DEFAULTS})
        self.save = save  # save({"swarm": ...}) keeps the settings and the moves for next time
        self.draft = []   # the moves being written in the window
        for st in draft or []:
            try:
                self.draft.append(check_step(st))
            except (ValueError, TypeError, AttributeError):
                pass
        self.lock = threading.RLock()
        self.prog = None      # the running program
        self.last = None      # the last program, for the window after it ends
        self.status = {"state": "idle", "msg": "", "step": -1, "total": 0}
        self.alert = {"seq": 0, "text": "", "kind": ""}
        threading.Thread(target=self._run, name="swarm", daemon=True).start()

    # ---------- small helpers ----------
    def say(self, text, kind="warn"):
        self.alert = {"seq": self.alert["seq"] + 1, "text": text, "kind": kind}
        self.log(text)

    def heading(self):
        if self.cfg["heading_mode"] == "compass":
            return float(self.cfg["heading"]) % 360
        return float(self.members[0].tel.d["yaw"]) % 360

    def set_config(self, changes):
        """Checks and applies the pilot's settings; returns None or the reason."""
        c = dict(self.cfg)
        try:
            for k, v in changes.items():
                if k == "speed":
                    c[k] = int(v)
                    if not 1 <= c[k] <= 10:
                        return "Speed must be 1 to 10 m/s."
                elif k == "spacing":
                    c[k] = float(v)
                    if not 3 <= c[k] <= 200:
                        return "The spacing must be 3 to 200 m."
                elif k == "heading":
                    c[k] = float(v) % 360
                elif k == "heading_mode":
                    if v not in ("drone1", "compass"):
                        return "Directions: drone1 or compass."
                    c[k] = v
                elif k == "side":
                    if v not in SIDES:
                        return "Side: right, left, behind or ahead."
                    c[k] = v
        except (TypeError, ValueError):
            return "Bad setting."
        with self.lock:
            if self.prog and (c["speed"] != self.cfg["speed"] or c["heading_mode"] != self.cfg["heading_mode"]
                              or c["heading"] != self.cfg["heading"]):
                return "A program is running: stop it before changing its speed or directions."
            self.cfg = c
        self._keep()
        return None

    def _keep(self):
        if self.save:
            try:
                self.save({"swarm": dict(self.cfg), "swarm_moves": list(self.draft)})
            except OSError:
                pass

    # ---------- the window's calls ----------
    def command(self, cmd, arg=None):
        """One entry point for the cockpit's Swarm view: returns None, or a message for the pilot.

        add {"dir", "m"} | addText "up 10, left 15" | remove INDEX | clear   (the list of moves)
        run (the list) | formUp {"spacing", "side"} | config {...} | takeoff | land | rth | stop"""
        try:
            if cmd in ("add", "addText", "remove", "clear"):
                with self.lock:
                    if self.prog:
                        return "A program is running: stop it, or wait for it to finish."
                    if cmd == "add":
                        new = [check_step(arg)]
                    elif cmd == "addText":
                        new = parse_program(str(arg))
                    else:
                        new = []
                    if cmd == "remove":
                        del self.draft[int(arg)]
                    elif cmd == "clear":
                        self.draft.clear()
                    elif len(self.draft) + len(new) > MAX_STEPS:
                        return f"At most {MAX_STEPS} moves in one program."
                    self.draft.extend(new)
                self._keep()
                return None
            if cmd == "run":
                return self.run(list(self.draft))
            if cmd == "formUp":
                arg = arg or {}
                return self.form_up(arg.get("spacing"), arg.get("side"))
            if cmd == "config":
                return self.set_config(arg or {})
            if cmd in ("takeoff", "land", "rth", "stop"):
                return self.group(cmd)
        except (ValueError, TypeError, IndexError, AttributeError) as e:
            return str(e)
        return f"Unknown swarm command: {cmd}"

    # ---------- planning ----------
    def _alt_cap(self, m):
        lim = m.tel.lim
        cap = P.WAYPOINT_MAX_ALT_M
        if lim and lim["alt"] > 0:
            cap = min(cap, lim["alt"])
        return cap

    def plan(self, steps, strict=True):
        """Targets of every move for both drones from where they are now.

        Returns {"heading", "steps": [{"dir", "m", "label", "kind", "targets": [(lat, lon, alt) x2]}],
        "problems": [...], "secs"}. With strict, the drones must be flying in GPS mode (for running it); without,
        it is a preview (from the ground too)."""
        problems = []
        pos = [m.pos() for m in self.members]
        if None in pos:
            missing = [m.name for m, p in zip(self.members, pos) if p is None]
            return {"problems": [f"No GPS position from {' and '.join(missing)} yet."], "steps": []}
        h = self.heading()
        fwd, right = frame_axes(h)
        ref = pos[0]
        start = [to_en(ref, *p) for p in pos]
        alts = [float(m.tel.d["alt"]) for m in self.members]
        if strict:
            for m in self.members:
                d = m.tel.d
                if d["armed"] != 2:
                    problems.append(f"{m.name} is not flying: take off first.")
                elif d["indoor"] == 1:
                    problems.append(f"{m.name} is in attitude mode: GPS mode is needed (remote's GPS button, 3 s).")
                elif not d["gpsFine"]:
                    problems.append(f"{m.name} has no GPS fix.")
                if d["lowBat"] >= 1:
                    problems.append(f"{m.name} reports low battery.")
        speed = int(self.cfg["speed"])
        out, cum, secs = [], [0.0, 0.0, 0.0], 0.0
        for k, s in enumerate(steps):
            f, r, u = DIRS[s["dir"]]
            cum[0] += f * s["m"]
            cum[1] += r * s["m"]
            cum[2] += u * s["m"]
            de = cum[0] * fwd[0] + cum[1] * right[0]
            dn = cum[0] * fwd[1] + cum[1] * right[1]
            vertical = s["dir"] in ("up", "down")
            targets = []
            for i, m in enumerate(self.members):
                lat, lon = from_en(ref, start[i][0] + de, start[i][1] + dn)
                alt = round(alts[i] + cum[2], 1)
                targets.append((lat, lon, alt))
                low = MIN_WAYPOINT_ALT if not vertical else 3.0
                if alt < low:
                    problems.append(f"Move {k + 1} ({step_label(s)}) would take {m.name} to {alt:.1f} m: "
                                    + ("waypoint moves need at least 5 m. Start with Up." if not vertical
                                       else "the swarm does not go below 3 m. Land instead."))
                if alt > self._alt_cap(m):
                    problems.append(f"Move {k + 1} would take {m.name} to {alt:.0f} m, above its limit of "
                                    f"{self._alt_cap(m)} m.")
                home = m.tel.home or pos[i]
                lim = m.flight.mission_distance_limit()
                far = distance_m(home[0], home[1], lat, lon)
                if far > lim - MISSION_LIMIT_MARGIN_M:
                    problems.append(f"Move {k + 1} would take {m.name} {far:.0f} m from home; its distance limit is "
                                    f"{lim} m (targets must stay {MISSION_LIMIT_MARGIN_M} m inside it).")
            secs += s["m"] / VERT_RATE_GUESS + 3 if vertical else s["m"] / speed + 5
            out.append({"dir": s["dir"], "m": s["m"], "label": step_label(s), "kind": "climb" if vertical else "move",
                        "targets": targets})
        seen, uniq = set(), []
        for p in problems:  # one line per problem, the first move that has it
            key = re.sub(r"^Move \d+ (\([^)]*\) )?", "", p)
            if key not in seen:
                seen.add(key)
                uniq.append(p)
        return {"heading": round(h, 1), "steps": out, "problems": uniq, "secs": round(secs)}

    # ---------- commands from the window ----------
    def run(self, steps):
        """Starts a program of moves (list of {"dir", "m"}); None, or the reason it cannot start."""
        try:
            steps = [check_step(s) for s in steps]
        except (ValueError, TypeError) as e:
            return str(e)
        if not steps:
            return "Add at least one move."
        if len(steps) > MAX_STEPS:
            return f"At most {MAX_STEPS} moves in one program."
        with self.lock:
            if self.prog:
                return "A program is already running."
            why = self._ready_to_fly()
            if why:
                return why
            p = self.plan(steps, strict=True)
            if p["problems"]:
                return " ".join(p["problems"])
            self._start(p, f"{len(steps)} move{'s' if len(steps) > 1 else ''}: "
                           + ", ".join(s["label"] for s in p["steps"]))
        return None

    def form_up(self, spacing=None, side=None):
        """Drone 2 flies to `spacing` metres right / left / behind / ahead of drone 1 (drone 1 holds)."""
        if spacing is not None or side is not None:
            why = self.set_config({k: v for k, v in (("spacing", spacing), ("side", side)) if v is not None})
            if why:
                return why
        spacing, side = float(self.cfg["spacing"]), self.cfg["side"]
        with self.lock:
            if self.prog:
                return "A program is already running."
            why = self._ready_to_fly()
            if why:
                return why
            a, b = self.members
            pa, pb = a.pos(), b.pos()
            h = self.heading()
            fwd, right = frame_axes(h)
            f, r = SIDES[side]
            te, tn = (f * fwd[0] + r * right[0]) * spacing, (f * fwd[1] + r * right[1]) * spacing
            lat, lon = from_en(pa, te, tn)
            alt = round(max(MIN_WAYPOINT_ALT, float(b.tel.d["alt"])), 1)
            bstart = to_en(pa, *pb)
            closest = seg_point_dist(bstart, (te, tn), (0.0, 0.0))
            if closest < FORM_CLEAR_M:
                return (f"On its way {side} of {a.name}, {b.name} would fly over it. Pick the side {b.name} is on now, "
                        "or move it around first.")
            far = distance_m(*(b.tel.home or pb), lat, lon)
            lim = b.flight.mission_distance_limit()
            if far > lim - MISSION_LIMIT_MARGIN_M:
                return f"That place is {far:.0f} m from {b.name}'s home, beyond its distance limit ({lim} m)."
            step = {"dir": "form", "m": spacing, "kind": "form",
                    "label": f"{b.name} to {fmt_m(spacing)} {side} of {a.name}",
                    "targets": [None, (lat, lon, alt)]}
            plan = {"heading": round(h, 1), "steps": [step], "problems": [],
                    "secs": round(math.hypot(*bstart) / int(self.cfg["speed"]) + 5)}
            self._start(plan, step["label"])
        return None

    def group(self, name):
        """takeoff, land, rth or stop for both drones; None, or the reasons (per drone)."""
        if name == "stop":
            return self.stop_all()
        if name not in ("takeoff", "land", "rth"):
            return f"Unknown command: {name}"
        with self.lock:
            if self.prog:
                return "A swarm program is running: Stop it first."
        ms = self.members
        not_ready = [m.name for m in ms if not m.link.connected or not m.tel.fresh()]
        if not_ready:
            return f"No live data from {' and '.join(not_ready)}."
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

    def stop_all(self):
        """Ends any program and stops both drones' automatic flight: both hover."""
        with self.lock:
            had = self.prog is not None
            self._end("stopped", "Stopped by the pilot: both drones hover." if had else "", "warn")
            for m in self.members:
                self._cancel(m, force=True)
        if not had:
            self.say("Stop both: sent. Both drones hover.", "ok")
        return None

    def _ready_to_fly(self):
        for m in self.members:
            if not m.link.connected:
                return f"{m.name}: the remote is not connected."
            if not m.tel.fresh():
                return f"{m.name}: no live data from the drone."
            if not m.flight.enabled:
                return f"{m.name}: flight control from this computer is off."
            if m.flight.mission["state"] in ("uploading", "ready"):
                return f"{m.name} is uploading a mission: wait, or Stop."
            if m.tel.d["flyMode"] in (1, 4):
                return f"{m.name} is {'returning home' if m.tel.d['flyMode'] == 1 else 'flying a mission'}: Stop it first."
        return None

    # ---------- running a program ----------
    def _start(self, plan, what):
        now = time.monotonic()
        plan.update(i=0, phase="start", t0=now, began=now, what=what)
        for s in plan["steps"]:
            s["state"] = "todo"
        self.prog = plan
        self.last = plan
        self.status = {"state": "running", "msg": f"Program: {what}.", "step": 0, "total": len(plan["steps"])}
        self.log(f"Swarm program started ({what}); directions from heading {plan['heading']:.0f}° "
                 f"({compass(plan['heading'])}).")

    def _end(self, state, msg, kind):
        p = self.prog
        self.prog = None
        for m in self.members:
            if m.climb is not None:
                m.flight.set_auto_sticks(0, 0, 0, 0)  # centred at once; the swarm's sticks then end
                m.climb = None
        if p is not None:
            for s in p["steps"]:
                if s["state"] == "active":
                    s["state"] = "stopped"
            self.status = {"state": state, "msg": msg, "step": p["i"], "total": len(p["steps"])}
            if msg:
                self.say(msg, kind)
        elif msg:
            self.say(msg, kind)

    def stop(self, why, kind="bad"):
        """Stops the program and both drones' automatic flight (both hover), with the reason."""
        with self.lock:
            if self.prog is None:
                return
            self._end("stopped" if kind != "bad" else "failed", why, kind)
            for m in self.members:
                if m.flight.mission["state"] in ("uploading", "ready", "running") or m.tel.d["flyMode"] == 4:
                    self._cancel(m)

    def _cancel(self, m, force=False):
        now = time.monotonic()
        if now - m.last_cancel < CANCEL_EVERY_S:
            return  # a second pulse now would join the first into a long press (GPS -> attitude after 3 s)
        if not force and not m.link.connected:
            return
        m.last_cancel = now
        m.flight.command("cancel")

    def _run(self):
        nxt = time.monotonic()
        while True:
            try:
                with self.lock:
                    self._tick(time.monotonic())
            except Exception as e:  # keep the loop alive
                self.log(f"swarm loop: {e}")
            nxt += 0.1
            time.sleep(max(0.0, nxt - time.monotonic()))

    def _tick(self, now):
        p = self.prog
        if p is None:
            return
        why = self._safety()
        if why:
            self.stop(why)
            return
        step = p["steps"][p["i"]]
        if p["phase"] == "start":
            step["state"] = "active"
            self.status.update(step=p["i"], msg=f"Move {p['i'] + 1}/{len(p['steps'])}: {step['label']}.")
            p["phase"], p["t0"] = ("climb" if step["kind"] == "climb" else "upload"), now
            if step["kind"] == "climb":
                for m, t in zip(self.members, step["targets"]):
                    m.climb = {"start": float(m.tel.d["alt"]), "target": t[2], "settled": 0.0, "done": False}
            else:
                for m, t in zip(self.members, step["targets"]):
                    if t is None:
                        continue
                    r = m.flight.start_mission([(t[0], t[1])], t[2], int(self.cfg["speed"]), 0, autostart=False)
                    if r:
                        self.stop(f"Move {p['i'] + 1}, {m.name}: {r}")
                        return
                    m.saw_mission = False
            return
        if p["phase"] == "climb":
            self._climb_tick(p, step, now)
        else:
            self._goto_tick(p, step, now)

    def _next(self, p, now):
        p["steps"][p["i"]]["state"] = "done"
        p["i"] += 1
        if p["i"] >= len(p["steps"]):
            secs = now - p["began"]
            self.prog = None
            self.status = {"state": "done", "msg": f"Program finished in {secs:.0f} s: both drones hover.",
                           "step": p["i"], "total": len(p["steps"])}
            self.say(self.status["msg"], "ok")
            return
        p["phase"] = "start"

    def _goto_tick(self, p, step, now):
        movers = [(m, t) for m, t in zip(self.members, step["targets"]) if t is not None]
        states = [m.flight.mission["state"] for m, _ in movers]
        for (m, _), st in zip(movers, states):
            if st in ("failed", "cancelled"):
                self.stop(f"Move {p['i'] + 1}, {m.name}: {m.flight.mission['msg']}")
                return
        if p["phase"] == "upload":
            if all(st == "ready" for st in states):
                for m, _ in movers:
                    m.flight.go()  # both in the same tick
                longest = max(distance_m(*m.pos(), t[0], t[1]) for m, t in movers)
                p["phase"], p["t0"] = "moving", now
                p["timeout"] = longest / int(self.cfg["speed"]) * 1.8 + 25
            elif now - p["t0"] > 8:
                slow = [m.name for (m, _), st in zip(movers, states) if st != "ready"]
                self.stop(f"Move {p['i'] + 1}: {' and '.join(slow)} did not confirm the waypoint in 8 s.")
            return
        done = []
        for m, t in movers:
            if m.tel.d["flyMode"] == 4:
                m.saw_mission = True
            left = distance_m(*m.pos(), t[0], t[1])
            if m.flight.mission["state"] == "idle":
                done.append(True)  # the drone left waypoint mode after its point: arrived (Flight)
            elif not m.saw_mission and now - p["t0"] > 6:
                if left < 2.5:  # already there: the drone may never switch to waypoint mode for it
                    done.append(True)
                else:
                    self.stop(f"Move {p['i'] + 1}: {m.name} did not start flying to its waypoint.")
                    return
            else:
                done.append(False)
        if all(done):
            for m, _ in movers:
                if m.flight.mission["state"] in ("ready", "running"):
                    m.flight.clear_mission()
                    m.flight.mission = {"state": "idle", "msg": "", "total": 0, "acked": 0}
            self._next(p, now)
        elif now - p["t0"] > p["timeout"]:
            self.stop(f"Move {p['i'] + 1} took too long ({p['timeout']:.0f} s): both drones stopped.")

    def _climb_tick(self, p, step, now):
        ms = self.members
        prog = []
        for m in ms:
            c = m.climb
            total = c["target"] - c["start"]
            prog.append(1.0 if c["done"] or abs(total) < 0.01 else (m.tel.d["alt"] - c["start"]) / total)
        slowest = min(prog)
        for m, pr in zip(ms, prog):
            c = m.climb
            err = c["target"] - float(m.tel.d["alt"])
            thr = 0.0
            if c["done"]:
                pass
            elif abs(err) <= ARRIVE_BAND_M:
                if not c["settled"]:
                    c["settled"] = now
                elif now - c["settled"] >= 1.0:
                    c["done"] = True
            else:
                c["settled"] = 0.0
                thr = math.copysign(min(VERT_STICK, max(0.18, 0.12 * abs(err))), err)
                if pr - slowest > 0.15 and abs(c["target"] - c["start"]) > 2:
                    thr = 0.0  # ahead of the other drone: wait for it
            m.flight.set_auto_sticks(0, thr, 0, 0)
        if all(m.climb["done"] for m in ms):
            for m in ms:
                m.flight.set_auto_sticks(0, 0, 0, 0)
                m.climb = None
            self._next(p, now)
            return
        if now - p["t0"] > 6:
            for m in ms:
                c = m.climb
                if not c["done"] and abs(m.tel.d["alt"] - c["start"]) < 0.5 and abs(c["target"] - c["start"]) > 1:
                    self.stop(f"{m.name} does not {'climb' if c['target'] > c['start'] else 'descend'} with the "
                              "throttle stick. Is it in GPS mode, flying, and are the sticks on in its cockpit?")
                    return
        limit = max(abs(m.climb["target"] - m.climb["start"]) for m in ms) / 0.3 + 20
        if now - p["t0"] > limit:
            self.stop(f"Move {p['i'] + 1} took too long ({limit:.0f} s): both drones stopped.")

    def _safety(self):
        for m in self.members:
            d = m.tel.d
            if not m.link.connected or not m.tel.fresh():
                return f"No live data from {m.name}: program stopped, the other drone hovers."
            if m.pos() is None:
                return f"{m.name} lost its GPS position: program stopped."
            if d["armed"] != 2:
                return f"{m.name} is not flying any more: program stopped."
            if d["flyMode"] == 1:
                return f"{m.name} is returning home (low battery, lost signal or its limit): program stopped."
            if d["lowBat"] >= 2:
                return f"{m.name} reports a critically low battery: program stopped."
            if not m.flight.enabled:
                return f"Flight control from this computer was switched off for {m.name}: program stopped."
            if m.flight.pilot_sticks_active():
                return f"The pilot took {m.name}'s sticks: program stopped, both drones hover."
        return None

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
                "fresh": d["fresh"], "handshake": f.handshake, "armed": d["armed"], "flyMode": d["flyMode"],
                "indoor": d["indoor"], "gpsNum": d["gpsNum"], "gpsFine": d["gpsFine"], "hasFix": d["hasFix"],
                "lat": d["lat"], "lon": d["lon"], "alt": d["alt"], "yaw": d["yaw"], "hs": d["hs"], "vs": d["vs"],
                "batPct": d["batPct"], "batV": d["batV"], "lowBat": d["lowBat"], "dist": d["dist"],
                "home": {"lat": m.tel.home[0], "lon": m.tel.home[1]} if m.tel.home else None,
                "mission": dict(f.mission), "blockers": m.tel.blockers(), "alert": dict(f.alert),
                "pilot": int(f.pilot_sticks_active(1.0)), "enabled": int(f.enabled),
            })
        with self.lock:
            p = self.prog or self.last
            prog = None
            if p is not None:
                prog = {"heading": p["heading"], "what": p.get("what", ""),
                        "steps": [{"label": s["label"], "dir": s["dir"], "m": s["m"], "kind": s["kind"],
                                   "state": s["state"], "targets": s["targets"]} for s in p["steps"]]}
            status = dict(self.status)
            draft = [dict(st, label=step_label(st)) for st in self.draft]
            preview = self.plan(self.draft, strict=False) if self.draft and self.prog is None else None
        return {"drones": out, "heading": self.heading(), "cfg": dict(self.cfg),
                "status": status, "prog": prog, "draft": draft, "plan": preview, "alert": dict(self.alert)}
