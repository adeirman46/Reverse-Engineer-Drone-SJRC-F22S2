"""The ground station's flight log (dgx-spark/pindad_gcs/flightlog.py), a zip or its folder, read into arrays; and the
drone's state at any moment: position (GPS), height (barometer), attitude, gimbal.

Times: every file's t is when the frame or the message arrived at the ground station, in seconds since the log began.
A video frame shows the moment it was CAPTURED, which is earlier: the 5.8 GHz video link adds latency, and the
radio and the bridge add jitter. frame_capture_times() takes the jitter out with the camera's own frame clock
(drone_us) when that clock is sane, and subtracts a constant latency the caller gives (--video-latency).
"""
import csv
import io
import json
import os
import zipfile

import numpy as np

FILES = ("meta.json", "frames.csv", "telemetry.csv", "events.csv")


class FlightPackage:
    def __init__(self, path, workdir):
        path = os.path.abspath(path)
        if os.path.isdir(path):
            self.dir = path
        elif zipfile.is_zipfile(path):
            self.dir = os.path.join(workdir, "flight")
            if not os.path.exists(os.path.join(self.dir, "frames.csv")):
                os.makedirs(self.dir, exist_ok=True)
                with zipfile.ZipFile(path) as z:
                    for name in z.namelist():
                        if "/" in name or name.startswith("."):  # flat, as the ground station writes it
                            continue
                        z.extract(name, self.dir)
        else:
            raise SystemExit(f"{path}: not a flight log (a FLIGHT_*.zip from the ground station, or its folder)")
        self.name = os.path.splitext(os.path.basename(path))[0]
        mp = os.path.join(self.dir, "meta.json")
        self.meta = json.load(open(mp)) if os.path.exists(mp) else {}  # a folder left by a crash has no meta.json
        videos = sorted(f for f in os.listdir(self.dir) if f.startswith("video."))
        if not videos:
            raise SystemExit(f"{path}: no video in the flight log (video.h265 / video.h264)")
        self.video_path = os.path.join(self.dir, videos[0])
        self.codec = videos[0].split(".", 1)[1]
        self.frames = _columns(os.path.join(self.dir, "frames.csv"),
                               {"index": int, "t": float, "offset": int, "size": int, "key": int, "drone_us": int})
        if not len(self.frames["index"]):
            raise SystemExit(f"{path}: the video has no frames")
        self.tel = _rows(os.path.join(self.dir, "telemetry.csv"))
        self.events = _rows(os.path.join(self.dir, "events.csv"))
        self._tracks()

    # ---------- telemetry tracks ----------
    def _tracks(self):
        def col(rows, name, kind=float):
            out = []
            for r in rows:
                v = r.get(name, "")
                out.append(kind(v) if v not in ("", None) else np.nan)
            return np.array(out, dtype=np.float64)

        pos = [r for r in self.tel if r["msg"] == "9D"]
        att = [r for r in self.tel if r["msg"] == "8B"]
        gim = [r for r in self.tel if r["msg"] == "9E"]
        t9 = col(pos, "t")
        lat, lon, alt = col(pos, "lat"), col(pos, "lon"), col(pos, "alt")
        fix = (col(pos, "hasFix") == 1) & (np.abs(lat) > 1e-6) & (np.abs(lon) > 1e-6)
        self.has_gps = int(fix.sum()) >= 2
        tp, (la, lo) = _change_points(t9[fix], lat[fix], lon[fix])
        self.t_gps, self.lat, self.lon = tp, la, lo
        ta, (al,) = _change_points(t9, alt)
        self.t_alt, self.alt = ta, al
        self.has_alt = len(ta) >= 2 and np.nanmax(np.abs(al)) > 0.5
        self.t_att = col(att, "t")
        self.roll, self.pitch = col(att, "roll"), col(att, "pitch")
        self.yaw = np.degrees(np.unwrap(np.radians(col(att, "yaw")))) if len(att) else np.zeros(0)
        self.t_arm, self.armed = self.t_att, col(att, "armed")
        self.t_gim, self.gimbal = col(gim, "t"), col(gim, "gimbalPos")
        self.gps_num = col(pos, "gpsNum")

    def state_at(self, t):
        """The drone's state at times t (seconds, the log's clock): dict of arrays. lat/lon NaN without GPS."""
        t = np.asarray(t, dtype=np.float64)
        nan = np.full(t.shape, np.nan)
        s = {"t": t}
        s["lat"] = np.interp(t, self.t_gps, self.lat) if self.has_gps else nan
        s["lon"] = np.interp(t, self.t_gps, self.lon) if self.has_gps else nan
        s["alt"] = np.interp(t, self.t_alt, self.alt) if len(self.t_alt) else nan
        for k in ("roll", "pitch", "yaw"):
            v = getattr(self, k)
            s[k] = np.interp(t, self.t_att, v) if len(v) else nan
        s["yaw"] = np.mod(s["yaw"], 360.0) if len(self.yaw) else nan
        s["gimbal"] = _step(t, self.t_gim, self.gimbal)
        s["armed"] = _step(t, self.t_arm, self.armed)
        return s

    def frame_capture_times(self, latency):
        """Seconds (log clock) at which each video frame was captured, and how they were found."""
        t = self.frames["t"]
        us = self.frames["drone_us"].astype(np.int64)
        d = np.diff(us)
        d[d < -(1 << 31)] += 1 << 32  # the camera clock is 32-bit microseconds: it wraps after 71 minutes
        cam = np.concatenate([[0], np.cumsum(d)]) / 1e6 if len(us) > 1 else np.zeros(1)
        how = "arrival"
        est = t.copy()
        if len(t) >= 60 and np.all(np.diff(cam) >= 0) and cam[-1] > 1.0:
            # The least-delayed frames show the link's true latency: fit arrival = c + r * camera through the
            # fastest frame of every 2 s, then every frame gets that line (the jitter goes, the latency stays).
            win = np.floor(t / 2.0).astype(int)
            fastest = [np.argmin(np.where(win == w, t - cam, np.inf)) for w in np.unique(win)]
            if len(fastest) >= 3:
                r, c = np.polyfit(cam[fastest], t[fastest], 1)
                if 0.97 < r < 1.03:
                    est = c + r * cam
                    how = f"camera clock (rate {r:.4f}, arrival jitter {np.median(t - est) * 1000:.0f} ms median)"
        return est - latency, how

    def summary(self):
        f = self.frames
        dur = float(f["t"][-1] - f["t"][0]) if len(f["t"]) > 1 else 0.0
        return {"name": self.name, "frames": int(len(f["index"])), "video_s": round(dur, 1), "codec": self.codec,
                "gps": bool(self.has_gps), "gps_points": int(len(self.t_gps)),
                "telemetry_rows": len(self.tel), "max_alt_m": float(np.nanmax(self.alt)) if len(self.alt) else None}


def _rows(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def _columns(path, kinds):
    rows = _rows(path)
    return {k: np.array([kind(r[k]) if r.get(k, "") != "" else 0 for r in rows],
                        dtype=np.float64 if kind is float else np.int64) for k, kind in kinds.items()}


def _change_points(t, *values):
    """The samples where a value changed (the GPS repeats its last fix between updates), plus the end of every
    run longer than 0.5 s, so a hover interpolates as a hover and steady flight as a line."""
    t = np.asarray(t, dtype=np.float64)
    vals = [np.asarray(v, dtype=np.float64) for v in values]
    n = len(t)
    if n == 0:
        return t, vals
    keep = np.zeros(n, dtype=bool)
    keep[0] = keep[-1] = True
    change = np.zeros(n, dtype=bool)
    for v in vals:
        change[1:] |= v[1:] != v[:-1]
    keep |= change
    starts = np.flatnonzero(keep)
    for a, b in zip(starts[:-1], starts[1:]):
        if b - 1 > a and t[b - 1] - t[a] > 0.5:
            keep[b - 1] = True
    idx = np.flatnonzero(keep)
    return t[idx], [v[idx] for v in vals]


def _step(t, ts, vs):
    """The last value at or before each t (NaN before the first sample)."""
    if len(ts) == 0:
        return np.full(np.shape(t), np.nan)
    i = np.searchsorted(ts, t, side="right") - 1
    out = np.asarray(vs)[np.clip(i, 0, len(vs) - 1)].astype(np.float64)
    out[i < 0] = np.nan
    return out


def open_text(path):
    return io.open(path, "r", encoding="utf-8")
