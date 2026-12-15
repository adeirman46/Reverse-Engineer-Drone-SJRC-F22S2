"""The video's frames for the map: the sharpest frame of every 1/fps seconds while the drone flies, each saved as a JPEG
with the drone's position, height and attitude at the moment it was captured (images.csv).

The video is the drone's raw H.265 (or H.264), decoded packet by packet with PyAV: frames.csv says where each frame
starts, every packet carries its frame index as its timestamp, and every decoded picture comes back with it. So the
link between a picture and its time cannot slip, even when the radio damaged a frame and the decoder dropped it.
"""
import csv
import os

import cv2
import numpy as np

from .geo import Enu


def sharpness(gray):
    """Variance of the Laplacian on a 480-px-wide copy: motion blur and compression smear score low."""
    h, w = gray.shape[:2]
    if w > 480:
        gray = cv2.resize(gray, (480, round(h * 480 / w)), interpolation=cv2.INTER_AREA)
    return float(cv2.Laplacian(gray, cv2.CV_32F).var())


def decode(pkg, wanted, on_frame):
    """Decode the flight log's video; on_frame(index, av.VideoFrame) for each frame index in `wanted` (a set)."""
    import av
    ctx = av.CodecContext.create({"h265": "hevc", "h264": "h264"}[pkg.codec], "r")
    ctx.thread_type = "AUTO"
    idx, off, size = pkg.frames["index"], pkg.frames["offset"], pkg.frames["size"]
    damaged = 0
    with open(pkg.video_path, "rb") as fh:
        data = fh.read()
    started = False
    for i in range(len(idx)):
        chunk = data[off[i]:off[i] + size[i]]
        if len(chunk) != size[i]:
            break  # a log cut short by a crash: the last frame is incomplete
        if not started and not pkg.frames["key"][i]:
            continue
        started = True
        pkt = av.Packet(chunk)
        pkt.pts = pkt.dts = int(idx[i])
        try:
            for frame in ctx.decode(pkt):
                if frame.pts in wanted:
                    on_frame(int(frame.pts), frame)
        except av.error.FFmpegError:
            damaged += 1  # the decoder recovers at the next keyframe; this frame's index is simply missing
    try:
        for frame in ctx.decode(None):  # drain the decoder's queue
            if frame.pts in wanted:
                on_frame(int(frame.pts), frame)
    except av.error.FFmpegError:
        pass
    return damaged


def extract(pkg, out_dir, enu, fps=2.0, max_frames=600, min_alt=5.0, latency=0.2, min_move=0.5, log=print):
    """-> list of dicts (one per saved image), also written to <out_dir>/../images.csv."""
    os.makedirs(out_dir, exist_ok=True)
    t_cap, how = pkg.frame_capture_times(latency)
    st = pkg.state_at(t_cap)
    n = len(t_cap)
    log(f"  {n} video frames, {t_cap[-1] - t_cap[0]:.0f} s; frame times from the {how}, minus {latency:.2f} s latency")
    eligible = np.ones(n, dtype=bool)
    if pkg.has_alt:
        eligible &= st["alt"] >= min_alt
        log(f"  {eligible.sum()} frames at or above {min_alt:g} m (the barometer's height above take-off)")
    elif pkg.has_gps:
        log("  no height in the log: every frame is used")
    if not pkg.has_gps:
        log("  NO GPS FIX in this log: the map will have no scale or position (fly outdoors with a GPS fix)")
    if not eligible.any():
        raise SystemExit(f"no frame with the drone at {min_alt:g} m or higher: lower --min-alt")

    # The sharpest frame of each time slot of 1/fps seconds, written as soon as its slot is over (frames come in
    # time order), so a long flight never holds more than one picture in memory.
    slot = np.floor((t_cap - t_cap[0]) * fps).astype(np.int64)
    picks = []          # (score, index), one per slot
    cur = {}            # the open slot: "slot", "score", "index", "frame"
    size = [0, 0]

    def close_slot():
        if cur:
            img = cur["frame"].to_ndarray(format="bgr24")
            size[:] = img.shape[1], img.shape[0]
            cv2.imwrite(os.path.join(out_dir, f"f{cur['index']:06d}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
            picks.append((cur["score"], cur["index"]))
            cur.clear()

    def on_frame(i, frame):
        score = sharpness(frame.to_ndarray(format="gray"))
        if cur and slot[i] != cur["slot"]:
            close_slot()
        if not cur or score > cur["score"]:
            cur.update(slot=slot[i], score=score, index=i, frame=frame)

    wanted = set(int(i) for i in np.flatnonzero(eligible))
    damaged = decode(pkg, wanted, on_frame)
    close_slot()
    if damaged:
        log(f"  {damaged} damaged video frames skipped")

    # Hovering: the same view again and again adds nothing but matching time.
    x, y = (enu.to_xy(st["lat"], st["lon"]) if pkg.has_gps else (np.zeros(n), np.zeros(n)))
    z = st["alt"] if pkg.has_alt else np.zeros(n)
    kept, last = [], None
    for score, i in picks:
        if last is not None and pkg.has_gps:
            moved = np.hypot(x[i] - x[last], y[i] - y[last])
            turned = abs((st["yaw"][i] - st["yaw"][last] + 180) % 360 - 180) if np.isfinite(st["yaw"][i]) else 0
            g0, g1 = st["gimbal"][last], st["gimbal"][i]
            same_gimbal = g0 == g1 or (np.isnan(g0) and np.isnan(g1))
            if moved < min_move and abs(z[i] - z[last]) < 0.3 and turned < 5 and same_gimbal:
                continue
        kept.append((score, i))
        last = i
    if len(kept) > max_frames:  # evenly thinned, so the whole flight stays covered
        sel = np.unique(np.round(np.linspace(0, len(kept) - 1, max_frames)).astype(int))
        kept = [kept[k] for k in sel]
    keep_names = {f"f{i:06d}.jpg" for _, i in kept}
    for name in os.listdir(out_dir):
        if name.endswith(".jpg") and name not in keep_names:
            os.remove(os.path.join(out_dir, name))

    rows = []
    for score, i in kept:
        name = f"f{i:06d}.jpg"
        rows.append({"name": name, "index": int(i), "t": round(float(t_cap[i]), 4),
                     "lat": float(st["lat"][i]), "lon": float(st["lon"][i]), "alt": float(z[i]),
                     "x": float(x[i]), "y": float(y[i]), "z": float(z[i]),
                     "roll": float(st["roll"][i]), "pitch": float(st["pitch"][i]), "yaw": float(st["yaw"][i]),
                     "gimbal": float(st["gimbal"][i]), "sharpness": round(score, 1)})
    if not rows:
        raise SystemExit("no usable frames")
    with open(os.path.join(os.path.dirname(out_dir), "images.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    log(f"  {len(rows)} images saved ({size[0]}x{size[1]}), from {len(picks)} time slots of {1 / fps:.2f} s")
    return rows


def read_images_csv(path):
    with open(path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    for r in rows:
        for k, v in r.items():
            if k != "name":
                r[k] = float(v)
    return rows


def datum_for(pkg):
    """The map's datum: home (the take-off point) when the log has it, else the first GPS fix."""
    home = (pkg.meta or {}).get("home")
    if home and abs(home.get("lat", 0)) > 1e-6:
        return Enu(home["lat"], home["lon"]), "home (take-off point)"
    if pkg.has_gps:
        return Enu(pkg.lat[0], pkg.lon[0]), "first GPS fix of the log"
    return Enu(0.0, 0.0), "none (no GPS in the log)"
