"""Flight log for the map: while a video records, the drone's position, height, attitude and gimbal are written down
on the same clock as the video frames. When the recording stops, it all goes into one zip for mapping/map.sh:

    <media folder>/Flights/FLIGHT_20261215_101500.zip
        video.h265      the drone's stream as it arrived, frame after frame, nothing re-encoded (raw Annex-B; .h264
                        on drones that send H.264). frames.csv says where each frame starts.
        frames.csv      one row per frame of video.h265: index, t, offset, size, key, drone_us
        telemetry.csv   one row per position (9D, 10 Hz), attitude (8B, 20 Hz) and gimbal (9E, 10 Hz) message
        events.csv      recording start and stop, photos (on the drone's SD card), gimbal moves
        meta.json       the drone, the start time, home, the video's codec and size, the format's version
        README.txt      what each file and column is

t is seconds since the log started, on this computer's monotonic clock, for frames and telemetry alike: when the
frame or the message ARRIVED here. The video arrives a little later than the telemetry (it is encoded and sent over
the 5.8 GHz link); mapping/map.sh corrects for that (--video-latency).

While recording, the files are written to Flights/FLIGHT_.../ and flushed every second, so a crash or a power cut
keeps what was logged until then; mapping/map.sh reads that folder as well as a zip.
"""
import csv
import json
import os
import platform
import shutil
import threading
import time
import zipfile

FORMAT, VERSION = "pindad-flight-log", 1
MSG_NAMES = {0x8B: "8B", 0x9D: "9D", 0x9E: "9E"}  # attitude, position, gimbal: what a map needs
TEL_COLUMNS = ("t", "msg", "lat", "lon", "alt", "hs", "vs", "dist", "roll", "pitch", "yaw", "gimbal", "gimbalPos",
               "terrain", "gpsNum", "gpsFine", "hasFix", "armed", "flyMode", "modeGps", "indoor")
FRAME_COLUMNS = ("index", "t", "offset", "size", "key", "drone_us")
EVENT_COLUMNS = ("t", "event", "value")

README = """Pindad UGV - UAV flight log (format {fmt} {ver}): a video and the drone's telemetry on one clock.
Make a map from it on the DGX Spark:  mapping/map.sh {zip}

t (every file): seconds since the log started, when the frame or message arrived at the ground station
(its monotonic clock). The video arrives about 0.1-0.3 s after the telemetry of the same moment.

video.{codec}    the drone's {codec_name} stream as it arrived, nothing re-encoded (raw Annex-B). VLC plays it.
frames.csv       index (0 = first frame of the video), t, offset and size (bytes in the video file), key (1 =
                 keyframe), drone_us (the camera's own frame clock, microseconds, wraps after 71 minutes)
telemetry.csv    one row per message, with the drone's whole state right after it:
                   msg       9D position (10 Hz), 8B attitude (20 Hz), 9E gimbal (10 Hz)
                   lat, lon  degrees (WGS84), from the drone's GPS; 0 before the first fix (hasFix = 0)
                   alt       metres above the take-off point (barometer, 0.1 m steps)
                   hs, vs    horizontal and vertical speed, m/s
                   dist      metres from home
                   roll, pitch, yaw   degrees (yaw = heading)
                   gimbal    the gimbal angle the drone reports (9E, raw)
                   gimbalPos the gimbal tilt position from the remote: 0 = level, steps of 9 up to 90
                   terrain   distance to the ground below, decimetres (65535 = none)
                   gpsNum, gpsFine, hasFix   satellites, the drone's "GPS good" flag, any fix
                   armed     0 motors off, 1 motors on, 2 flying
                   flyMode, modeGps, indoor  the drone's modes (indoor 1 = attitude mode)
events.csv       record_start, record_stop, photo (value = the photo's number, saved on the drone's SD card),
                 gimbal (value = the tilt position asked for)
meta.json        the drone, when the log started (t0_unix), home, the video's size and frame count
"""


def _f(v, nd):
    return f"{v:.{nd}f}" if isinstance(v, (int, float)) else ""


class FlightLog:
    """Owned by the Link: the telemetry calls on_telemetry() for each message, the VideoHub push() for each frame.
    start() and stop() come from the record button (Flight.command("record"))."""

    def __init__(self, folder, log, source=None):
        self.folder = folder        # the media folder (~/Pindad UGV-UAV, or its "Drone N" folder); None = never log
        self.log = log
        self.source = source        # the link's backend: its name (the bridge found) goes into meta.json
        self.enabled = True
        self.tel = None
        self.lock = threading.Lock()
        self.active = False
        self.dir = ""
        self.last_zip = ""
        self.on_saved = None        # callable(path) when a zip is ready (the window's "saved" chip)
        self._files = {}
        self._writers = {}

    def attach(self, tel):
        self.tel = tel
        tel.listener = self.on_telemetry

    # ---------- recording ----------
    def start(self):
        if not self.enabled or not self.folder:
            return
        with self.lock:
            if self.active:
                return
            stamp = time.strftime("%Y%m%d_%H%M%S")
            base = os.path.join(self.folder, "Flights", f"FLIGHT_{stamp}")
            self.dir, n = base, 1
            while os.path.exists(self.dir) or os.path.exists(self.dir + ".zip"):  # two in one second: the last
                n += 1                                                         # may still be zipping
                self.dir = f"{base}_{n}"
            try:
                os.makedirs(self.dir)
                for name, cols in (("telemetry", TEL_COLUMNS), ("frames", FRAME_COLUMNS), ("events", EVENT_COLUMNS)):
                    fh = open(os.path.join(self.dir, name + ".csv"), "w", newline="", encoding="utf-8")
                    self._files[name] = fh
                    self._writers[name] = csv.writer(fh)
                    self._writers[name].writerow(cols)
            except OSError as e:
                self._close_files()
                self.log(f"Flight log off: cannot write {self.dir} ({e})")
                return
            self.t0, self.t0_unix = time.monotonic(), time.time()
            self.video = None
            self.codec, self.size = None, (0, 0)
            self.frames = self.offset = self.rows = 0
            self.last_flush = self.t0
            self.active = True
            self._event("record_start")
        self.log(f"Flight log: recording position, height and attitude with the video ({self.dir})")

    def stop(self):
        if not self.active:
            return
        # Read the telemetry BEFORE taking our lock: the link's thread holds the telemetry's lock while it decodes,
        # then takes ours (on_telemetry); taking them the other way round here could deadlock the two.
        snap = self.tel.snapshot() if self.tel else {}
        home = self.tel.home if self.tel else None
        with self.lock:
            if not self.active:
                return
            self._event("record_stop")
            self.active = False
            duration = time.monotonic() - self.t0
            self._close_files()
            meta = self._meta(duration, snap, home)
            work = self.dir
            try:
                with open(os.path.join(work, "meta.json"), "w", encoding="utf-8") as fh:
                    json.dump(meta, fh, indent=1)
                codec = self.codec or "h265"
                with open(os.path.join(work, "README.txt"), "w", encoding="utf-8") as fh:
                    fh.write(README.format(fmt=FORMAT, ver=VERSION, zip=os.path.basename(work) + ".zip",
                                           codec=codec, codec_name=codec.upper().replace("H", "H.")))
            except OSError as e:
                self.log(f"Flight log: could not finish {work} ({e})")
                return
        self.packing = threading.Thread(target=self._pack, args=(work, meta), name="flightlog-zip", daemon=True)
        self.packing.start()

    def wait(self, timeout=30.0):
        """Until the last zip is made (the program is closing: the zip thread would die with it)."""
        t = getattr(self, "packing", None)
        if t is not None:
            t.join(timeout)

    def _pack(self, work, meta):
        """Everything into FLIGHT_....zip next to the folder, then the folder goes (it is all in the zip)."""
        path = work + ".zip"
        tmp = path + ".part"
        try:
            with zipfile.ZipFile(tmp, "w") as z:
                for name in sorted(os.listdir(work)):
                    # The video is already compressed: stored as it is, which also keeps the zip fast to make.
                    kind = zipfile.ZIP_STORED if name.startswith("video.") else zipfile.ZIP_DEFLATED
                    z.write(os.path.join(work, name), name, compress_type=kind)
            os.replace(tmp, path)
            shutil.rmtree(work, ignore_errors=True)
        except OSError as e:
            self.log(f"Flight log: could not make the zip ({e}); everything is still in {work}")
            try:
                os.remove(tmp)
            except OSError:
                pass
            return
        self.last_zip = path
        v = meta["video"]
        self.log(f"Flight log saved: {path} ({v['frames']} video frames, {meta['telemetry']['rows']} telemetry rows,"
                 f" {meta['duration_s']:.0f} s). Make the map on the DGX: mapping/map.sh \"{path}\"")
        if self.on_saved:
            try:
                self.on_saved(path)
            except Exception as e:  # the window's notice is not worth the log
                self.log(f"flight log notice: {e}")

    # ---------- input (the link's thread) ----------
    def push(self, f, codec):
        """A VideoHub consumer: each video frame, from the first keyframe on, into video.<codec> and frames.csv."""
        if not self.active:
            return
        with self.lock:
            if not self.active:
                return
            if self.video is None:
                if not f.key:  # a decoder can only start at a keyframe (it carries the parameter sets)
                    return
                try:
                    self.video = open(os.path.join(self.dir, "video." + codec), "wb")
                    self._files["video"] = self.video
                except OSError as e:
                    self.log(f"Flight log: no video ({e})")
                    self.active = False
                    self._close_files()
                    return
                self.codec, self.size = codec, (f.w, f.h)
            if codec != self.codec:  # the drone switched codec mid-flight: keep the file decodable
                return
            t = time.monotonic() - self.t0
            self.video.write(f.data)
            self._writers["frames"].writerow((self.frames, f"{t:.4f}", self.offset, len(f.data), int(f.key), f.pts))
            self.frames += 1
            self.offset += len(f.data)
            self._flush_now_and_then()

    def on_telemetry(self, mid, now, d):
        """Called by Telemetry after each decoded message, with its arrival time and the state after it."""
        name = MSG_NAMES.get(mid)
        if name is None or not self.active:
            return
        with self.lock:
            if not self.active:
                return
            self._writers["telemetry"].writerow((
                f"{now - self.t0:.4f}", name, _f(d["lat"], 7), _f(d["lon"], 7), _f(d["alt"], 1), _f(d["hs"], 1),
                _f(d["vs"], 1), d["dist"], _f(d["roll"], 2), _f(d["pitch"], 2), _f(d["yaw"], 2), d["gimbal"],
                d["gimbalPos"], d["terrain"], d["gpsNum"], d["gpsFine"], d["hasFix"], d["armed"], d["flyMode"],
                d["modeGps"], d["indoor"]))
            self.rows += 1
            self._flush_now_and_then()

    def event(self, name, value=""):
        """Something the pilot did (photo, gimbal), with the time it was sent."""
        if not self.active:
            return
        with self.lock:
            if self.active:
                self._event(name, value)

    # ---------- helpers (the lock is held) ----------
    def _event(self, name, value=""):
        self._writers["events"].writerow((f"{time.monotonic() - self.t0:.4f}", name, value))

    def _flush_now_and_then(self):
        now = time.monotonic()
        if now - self.last_flush >= 1.0:
            self.last_flush = now
            for fh in self._files.values():
                fh.flush()

    def _close_files(self):
        for fh in self._files.values():
            try:
                fh.close()
            except OSError:
                pass
        self._files.clear()
        self._writers.clear()
        self.video = None

    def _meta(self, duration, d, home):
        from . import __version__
        fps = round(self.frames / duration, 2) if duration > 0 else 0
        return {
            "format": FORMAT, "version": VERSION,
            "t0_unix": round(self.t0_unix, 3),
            "t0_local": time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(self.t0_unix)),
            "duration_s": round(duration, 2),
            "clock": "t = seconds since the log started, when a frame or message arrived at the ground station",
            "drone": {"link": getattr(self.source, "name", ""), "flight_controller": d.get("fc", ""),
                      "camera": "SJRC F22 S2 PRO+ (HiSi), live stream"},
            "home": {"lat": home[0], "lon": home[1]} if home else None,
            "video": {"file": f"video.{self.codec}" if self.codec else None, "codec": self.codec,
                      "width": self.size[0], "height": self.size[1], "frames": self.frames, "fps": fps,
                      "bytes": self.offset},
            "telemetry": {"file": "telemetry.csv", "rows": self.rows, "columns": list(TEL_COLUMNS)},
            "ground_station": {"app": "pindad_gcs", "version": __version__,
                               "platform": f"{platform.system()} {platform.machine()}"},
        }
