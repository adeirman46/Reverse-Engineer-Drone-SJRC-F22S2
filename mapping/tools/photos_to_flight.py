#!/usr/bin/env python3
"""Geotagged photos (GPS in their EXIF) -> a flight log zip in the ground station's format, for mapping/map.sh.

    python3 photos_to_flight.py PHOTO_FOLDER OUT.zip [--width 1280 --height 720 --crf 30 --ground-alt 0]

Two uses:
  - a test without flying: OpenDroneMap's public sample flights (e.g. github.com/OpenDroneMap/odm_data_aukerman,
    CC0) become a flight log that goes through the whole pipeline, decoder and all;
  - photos from a drone's SD card, when its camera writes the GPS into them.

Each photo becomes one frame of an H.265 stream (cropped to the --width x --height shape, encoded with x265 as the
drone's stream is: no B-frames, the parameter sets repeated at every keyframe), two frames per second; the
telemetry moves from photo to photo at the drone's message rates (9D 10 Hz, 8B 20 Hz, 9E 10 Hz). The photos' GPS
altitude minus --ground-alt (metres above sea level of the take-off point; default: the lowest photo minus 40 m)
becomes the barometric height above take-off.
"""
import argparse
import csv
import json
import math
import os
import sys
import time
import zipfile
from fractions import Fraction

import numpy as np
from PIL import Image, ImageOps

FRAME_DT = 0.5


def exif_gps(path):
    ex = Image.open(path).getexif()
    gps = ex.get_ifd(0x8825)
    if not gps or 2 not in gps or 4 not in gps:
        return None

    def dms(v):
        return float(v[0]) + float(v[1]) / 60 + float(v[2]) / 3600
    lat = dms(gps[2]) * (-1 if gps.get(1, "N") in ("S", b"S") else 1)
    lon = dms(gps[4]) * (-1 if gps.get(3, "E") in ("W", b"W") else 1)
    alt = float(gps.get(6, 0.0))
    when = ex.get_ifd(0x8769).get(36867) or ex.get(306) or ""
    return lat, lon, alt, str(when)


def crop_to(img, w, h):
    img = ImageOps.exif_transpose(img).convert("RGB")
    W, H = img.size
    if W / H > w / h:
        nw = round(H * w / h)
        img = img.crop(((W - nw) // 2, 0, (W - nw) // 2 + nw, H))
    else:
        nh = round(W * h / w)
        img = img.crop((0, (H - nh) // 2, W, (H - nh) // 2 + nh))
    return img.resize((w, h), Image.LANCZOS)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("photos")
    ap.add_argument("out")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--crf", type=int, default=30, help="x265 quality: 30 is close to the drone's live stream")
    ap.add_argument("--ground-alt", type=float, default=None)
    ap.add_argument("--gimbal", type=int, default=90, help="gimbal position to log (90 = pointing down)")
    a = ap.parse_args()

    import av
    names = sorted(f for f in os.listdir(a.photos) if f.lower().endswith((".jpg", ".jpeg")))
    shots = []
    for n in names:
        g = exif_gps(os.path.join(a.photos, n))
        if g:
            shots.append((g[3], n, g[0], g[1], g[2]))
    if len(shots) < 3:
        sys.exit("fewer than 3 photos with GPS in their EXIF")
    shots.sort()
    lat = np.array([s[2] for s in shots])
    lon = np.array([s[3] for s in shots])
    alt_msl = np.array([s[4] for s in shots])
    ground = a.ground_alt if a.ground_alt is not None else float(alt_msl.min()) - 40.0
    alt = alt_msl - ground
    print(f"{len(shots)} photos with GPS; heights {alt.min():.1f}-{alt.max():.1f} m above the take-off point")

    work = a.out + ".d"
    os.makedirs(work, exist_ok=True)
    ctx = av.CodecContext.create("libx265", "w")
    ctx.width, ctx.height, ctx.pix_fmt = a.width, a.height, "yuv420p"
    ctx.time_base = Fraction(1, 2)
    ctx.framerate = 2
    ctx.options = {"crf": str(a.crf), "preset": "medium",
                   "x265-params": "bframes=0:repeat-headers=1:keyint=4:min-keyint=4:log-level=error"}
    t0 = 0.2
    frames, offset = [], 0
    with open(os.path.join(work, "video.h265"), "wb") as vf:
        def write(packets):
            nonlocal offset
            for p in packets:
                b = bytes(p)
                i = len(frames)
                vf.write(b)
                frames.append((i, f"{t0 + i * FRAME_DT:.4f}", offset, len(b), int(p.is_keyframe), i * 500000))
                offset += len(b)
        for k, s in enumerate(shots):
            img = crop_to(Image.open(os.path.join(a.photos, s[1])), a.width, a.height)
            fr = av.VideoFrame.from_image(img).reformat(format="yuv420p")
            fr.pts = k
            write(ctx.encode(fr))
        write(ctx.encode(None))
    if len(frames) != len(shots):
        sys.exit(f"the encoder gave {len(frames)} packets for {len(shots)} photos")

    # Telemetry: at photo k's frame time the drone is where photo k was taken; between photos it moves straight.
    tk = t0 + np.arange(len(shots)) * FRAME_DT
    rows = []
    heading = np.degrees(np.arctan2(np.gradient(lon) * math.cos(math.radians(lat.mean())), np.gradient(lat))) % 360
    t_end = tk[-1] + 1.0
    for t in np.arange(0.0, t_end, 0.05):
        la, lo, al = np.interp(t, tk, lat), np.interp(t, tk, lon), np.interp(t, tk, alt)
        yaw = np.interp(t, tk, np.degrees(np.unwrap(np.radians(heading)))) % 360
        tick = round(t / 0.05)
        base = dict(t=f"{t:.4f}", lat=f"{la:.7f}", lon=f"{lo:.7f}", alt=f"{al:.1f}", hs="5.0", vs="0.0", dist=0,
                    roll="0.00", pitch="0.00", yaw=f"{yaw:.2f}", gimbal=0, gimbalPos=a.gimbal, terrain=65535,
                    gpsNum=15, gpsFine=1, hasFix=1, armed=2, flyMode=4, modeGps=1, indoor=0)
        rows.append(dict(base, msg="8B"))
        if tick % 2 == 0:
            rows.append(dict(base, msg="9D"))
            rows.append(dict(base, msg="9E"))
    cols = ["t", "msg", "lat", "lon", "alt", "hs", "vs", "dist", "roll", "pitch", "yaw", "gimbal", "gimbalPos",
            "terrain", "gpsNum", "gpsFine", "hasFix", "armed", "flyMode", "modeGps", "indoor"]
    with open(os.path.join(work, "telemetry.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(work, "frames.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["index", "t", "offset", "size", "key", "drone_us"])
        w.writerows(frames)
    with open(os.path.join(work, "events.csv"), "w", newline="") as fh:
        fh.write(f"t,event,value\n0.0000,record_start,\n{t_end:.4f},record_stop,\n")
    meta = {"format": "pindad-flight-log", "version": 1, "t0_unix": time.time(), "duration_s": round(t_end, 2),
            "video_latency_s": 0.0,  # each photo's position is its own EXIF GPS
            "clock": "made by photos_to_flight.py from geotagged photos",
            "drone": {"link": f"photos: {os.path.abspath(a.photos)}", "flight_controller": "",
                      "camera": "geotagged photos"},
            "home": {"lat": float(lat[0]), "lon": float(lon[0])},
            "video": {"file": "video.h265", "codec": "h265", "width": a.width, "height": a.height,
                      "frames": len(frames), "fps": 1 / FRAME_DT, "bytes": offset},
            "telemetry": {"file": "telemetry.csv", "rows": len(rows), "columns": cols},
            "ground_station": {"app": "photos_to_flight.py"}}
    with open(os.path.join(work, "meta.json"), "w") as fh:
        json.dump(meta, fh, indent=1)
    with zipfile.ZipFile(a.out, "w") as z:
        for n in sorted(os.listdir(work)):
            z.write(os.path.join(work, n), n,
                    compress_type=zipfile.ZIP_STORED if n.startswith("video.") else zipfile.ZIP_DEFLATED)
    for n in os.listdir(work):
        os.remove(os.path.join(work, n))
    os.rmdir(work)
    print(f"{a.out}: {len(frames)} frames, {offset / len(frames) / 1000:.0f} KB per frame, {len(rows)} telemetry rows")


if __name__ == "__main__":
    main()
