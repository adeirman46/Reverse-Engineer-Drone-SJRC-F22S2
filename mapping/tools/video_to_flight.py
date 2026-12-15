#!/usr/bin/env python3
"""A drone video (+ the DJI .SRT telemetry beside it) -> a flight log zip in the ground station's format.

    python3 video_to_flight.py DJI_0317.MP4 FLIGHT_dji0317.zip                 # DJI_0317.SRT is found beside it
    python3 video_to_flight.py clip.mp4 FLIGHT_clip.zip --srt clip.srt --fps 30 --kbps 3500

For testing the pipeline with footage from other drones, and for DJI footage itself. The video is re-encoded the
way the SJRC drone streams it (H.265, no B-frames, parameter sets at every keyframe, keyframe every second; by default
30 fps at 3.5 Mbit/s, the live stream's rate), so the test sees the same compression as a real flight log. Each
frame's time is its time in the video; the SRT's position and height (per frame) become 9D telemetry at 10 Hz,
heading from the direction of travel at 20 Hz (8B). Without an SRT the log has no GPS: the map is then not in metres.

SRT formats read: [latitude: ..] [longitude: ..] [altitude: ..] or [rel_alt: .. abs_alt: ..] (DJI Mini / Air /
Mavic 3), and GPS(lon, lat, alt) / HOME(..) lines (older DJI). The SRT's altitude is used as height above take-off;
abs_alt only when there is no relative one.
"""
import argparse
import csv
import json
import math
import os
import re
import sys
import time
import zipfile
from fractions import Fraction

import numpy as np

TIME = re.compile(r"(\d+):(\d+):(\d+)[,.](\d+)\s*-->")
FIELD = re.compile(r"\[?\b(latitude|longitude|rel_alt|abs_alt|altitude|altitude_rel)\s*[:=]\s*(-?[\d.]+)", re.I)
GPS_OLD = re.compile(r"GPS\s*\(\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)")
BAROM = re.compile(r"\bH\s*[:=]?\s*(-?[\d.]+)\s*m", re.I)


def parse_srt(path):
    """-> arrays t (s), lat, lon, alt (height above take-off when the SRT gives it)."""
    text = open(path, encoding="utf-8", errors="replace").read()
    out = []
    for block in re.split(r"\n\s*\n", text):
        m = TIME.search(block)
        if not m:
            continue
        h, mi, s, ms = m.groups()
        t = int(h) * 3600 + int(mi) * 60 + int(s) + int(ms) / 10 ** len(ms)
        f = {k.lower(): float(v) for k, v in FIELD.findall(block)}
        lat, lon = f.get("latitude"), f.get("longitude")
        alt = f.get("rel_alt", f.get("altitude_rel", f.get("altitude", f.get("abs_alt"))))
        g = GPS_OLD.search(block)
        if lat is None and g:
            lon, lat, alt = float(g.group(1)), float(g.group(2)), float(g.group(3))
            b = BAROM.search(block)
            if b:
                alt = float(b.group(1))
        if lat is not None and lon is not None and abs(lat) + abs(lon) > 1e-6:
            out.append((t, lat, lon, alt if alt is not None else np.nan))
    if not out:
        return None
    a = np.array(out, dtype=np.float64)
    return a[:, 0], a[:, 1], a[:, 2], a[:, 3]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("video")
    ap.add_argument("out")
    ap.add_argument("--srt", help="the telemetry (default: the video's name with .SRT / .srt)")
    ap.add_argument("--fps", type=float, default=30.0, help="frames per second to keep (the SJRC streams 30)")
    ap.add_argument("--kbps", type=int, default=3500, help="H.265 bitrate (the SJRC's live stream: ~3500)")
    ap.add_argument("--width", type=int, default=0, help="resize to this width (0: keep the video's own)")
    ap.add_argument("--start", type=float, default=0.0, help="seconds into the video to start")
    ap.add_argument("--duration", type=float, default=0.0, help="seconds to keep (0: all)")
    a = ap.parse_args()

    import av
    srt = a.srt
    if not srt:
        base = os.path.splitext(a.video)[0]
        srt = next((base + e for e in (".SRT", ".srt") if os.path.exists(base + e)), None)
    tel = parse_srt(srt) if srt else None
    print(f"telemetry: {srt or 'none'}" + (f", {len(tel[0])} fixes" if tel else " (no GPS: the map will not be in metres)"))

    src = av.open(a.video)
    vs = src.streams.video[0]
    vs.thread_type = "AUTO"
    w0, h0 = vs.codec_context.width, vs.codec_context.height
    w = a.width or w0
    w -= w % 2
    h = round(h0 * w / w0)
    h -= h % 2
    work = a.out + ".d"
    os.makedirs(work, exist_ok=True)
    enc = av.CodecContext.create("libx265", "w")
    enc.width, enc.height, enc.pix_fmt = w, h, "yuv420p"
    fps = Fraction(a.fps).limit_denominator(1001)
    enc.time_base, enc.framerate = 1 / fps, fps
    keyint = max(1, round(a.fps))
    enc.options = {"x265-params": f"bframes=0:repeat-headers=1:keyint={keyint}:min-keyint={keyint}:"
                                  f"bitrate={a.kbps}:vbv-maxrate={a.kbps}:vbv-bufsize={a.kbps}:log-level=error",
                   "preset": "medium"}
    frames, offset, n_in, next_t = [], 0, 0, a.start
    times = []
    with open(os.path.join(work, "video.h265"), "wb") as vf:
        def write(packets):
            nonlocal offset
            for p in packets:
                b = bytes(p)
                i = len(frames)
                t = times[i]
                vf.write(b)
                frames.append((i, f"{t - a.start:.4f}", offset, len(b), int(p.is_keyframe), int(round(t * 1e6))))
                offset += len(b)
        for fr in src.decode(vs):
            t = float(fr.pts * vs.time_base) if fr.pts is not None else n_in / float(vs.average_rate)
            n_in += 1
            if t + 1e-6 < next_t:
                continue
            if a.duration and t > a.start + a.duration:
                break
            next_t = max(next_t + 1 / a.fps, t)  # keep one frame per 1/fps
            if (fr.width, fr.height) != (w, h):
                fr = fr.reformat(width=w, height=h)
            fr = fr.reformat(format="yuv420p")
            fr.pts = len(times)
            times.append(t)
            write(enc.encode(fr))
        write(enc.encode(None))
    if not frames:
        sys.exit("no frames")
    t_end = float(frames[-1][1]) + 0.5

    cols = ["t", "msg", "lat", "lon", "alt", "hs", "vs", "dist", "roll", "pitch", "yaw", "gimbal", "gimbalPos",
            "terrain", "gpsNum", "gpsFine", "hasFix", "armed", "flyMode", "modeGps", "indoor"]
    rows = []
    home = None
    if tel:
        ts, la, lo, al = tel
        ts = ts - a.start
        al = np.where(np.isfinite(al), al, 0.0)
        k = math.cos(math.radians(float(la[0]))) * 6371008.8
        east, north = np.radians(lo - lo[0]) * k, np.radians(la - la[0]) * 6371008.8
        for t in np.arange(0.0, t_end, 0.05):
            x, y = np.interp(t, ts, east), np.interp(t, ts, north)
            x2, y2 = np.interp(t + 1.0, ts, east), np.interp(t + 1.0, ts, north)
            sp = math.hypot(x2 - x, y2 - y)
            yaw = math.degrees(math.atan2(x2 - x, y2 - y)) % 360 if sp > 0.3 else ""
            base = dict(t=f"{t:.4f}", lat=f"{np.interp(t, ts, la):.7f}", lon=f"{np.interp(t, ts, lo):.7f}",
                        alt=f"{np.interp(t, ts, al):.1f}", hs=f"{sp:.1f}", vs="0.0", dist=0, roll="", pitch="",
                        yaw=f"{yaw:.2f}" if yaw != "" else "", gimbal="", gimbalPos="", terrain=65535, gpsNum=15,
                        gpsFine=1, hasFix=1, armed=2, flyMode=4, modeGps=1, indoor=0)
            rows.append(dict(base, msg="8B"))
            if round(t / 0.05) % 2 == 0:
                rows.append(dict(base, msg="9D"))
                rows.append(dict(base, msg="9E"))
        home = {"lat": float(la[0]), "lon": float(lo[0])}
    with open(os.path.join(work, "telemetry.csv"), "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=cols)
        wr.writeheader()
        wr.writerows(rows)
    with open(os.path.join(work, "frames.csv"), "w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["index", "t", "offset", "size", "key", "drone_us"])
        wr.writerows(frames)
    with open(os.path.join(work, "events.csv"), "w", newline="") as fh:
        fh.write(f"t,event,value\n0.0000,record_start,\n{t_end:.4f},record_stop,\n")
    meta = {"format": "pindad-flight-log", "version": 1, "t0_unix": time.time(), "duration_s": round(t_end, 2),
            "video_latency_s": 0.0,  # each frame's telemetry is its own SRT entry: no delay between them
            "clock": f"made by video_to_flight.py from {os.path.basename(a.video)}",
            "drone": {"link": f"video: {os.path.basename(a.video)}", "flight_controller": "",
                      "camera": f"{w0}x{h0} source"},
            "home": home,
            "video": {"file": "video.h265", "codec": "h265", "width": w, "height": h, "frames": len(frames),
                      "fps": a.fps, "bytes": offset},
            "telemetry": {"file": "telemetry.csv", "rows": len(rows), "columns": cols},
            "ground_station": {"app": "video_to_flight.py"}}
    with open(os.path.join(work, "meta.json"), "w") as fh:
        json.dump(meta, fh, indent=1)
    with zipfile.ZipFile(a.out, "w") as z:
        for n in sorted(os.listdir(work)):
            z.write(os.path.join(work, n), n,
                    compress_type=zipfile.ZIP_STORED if n.startswith("video.") else zipfile.ZIP_DEFLATED)
    for n in os.listdir(work):
        os.remove(os.path.join(work, n))
    os.rmdir(work)
    print(f"{a.out}: {len(frames)} frames {w}x{h} at {a.fps:g} fps, {offset * 8 / max(t_end, 1) / 1000:.0f} kbit/s, "
          f"{len(rows)} telemetry rows")


if __name__ == "__main__":
    main()
