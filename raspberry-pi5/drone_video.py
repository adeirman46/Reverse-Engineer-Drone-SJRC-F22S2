#!/usr/bin/env python3
"""Decode a drone's live video from a bridge board (Raspberry Pi 5, or any Linux computer). One file, no other
part of this repository needed.

    python3 drone_video.py teensy             drone 2 (Teensy 4.1 bridge, 192.168.50.3): the video in a window
    python3 drone_video.py esp32p4            drone 1 (ESP32-P4 bridge, 192.168.50.2)
    python3 drone_video.py 192.168.50.3 --frames               also hands every decoded frame to on_frame() below
    python3 drone_video.py teensy --no-window --frames         frames only, no window (e.g. for image processing)

Raspberry Pi OS (Bookworm, 64-bit), once:
    sudo apt install python3-gi gir1.2-gstreamer-1.0 gstreamer1.0-plugins-good gstreamer1.0-plugins-bad \\
        gstreamer1.0-libav python3-numpy
    sudo nmcli con add type ethernet ifname eth0 con-name pindad-drones ipv4.method manual \\
        ipv4.addresses 192.168.50.10/24 ipv4.never-default yes          (the Pi's address on the drones' switch)

How it works: the bridge relays the remote's FF 56 53 frames on TCP port 9000. This program asks for video once a
second (packet type 3), keeps the video frames (type 3), cuts each H.265 frame out of the remote's 44-byte video
header and decodes it with GStreamer: the Pi's hardware decoder when GStreamer picks one and it works, otherwise
the software decoder (720p30 is light work for a Pi 5). It sends nothing else: no flight or camera commands.

A bridge serves one ground station at a time: while this program is connected, the ground-station window for the
same drone cannot connect, and the other way round.
"""
import argparse
import signal
import socket
import struct
import sys
import threading
import time

try:
    import gi
    gi.require_version("Gst", "1.0")
    from gi.repository import GLib, Gst
except (ImportError, ValueError):
    sys.exit("GStreamer for Python is missing: sudo apt install python3-gi gir1.2-gstreamer-1.0")

BRIDGES = {"teensy": "192.168.50.3", "esp32p4": "192.168.50.2"}
PORT = 9000
HB_VIDEO = bytes(range(10)) + b"\x28\x28"  # the remote's video request (sent as packet type 3)
VIDEO_HEADER = 44
SOFTWARE_DECODERS = {"h265": ("avdec_h265", "libde265dec"), "h264": ("avdec_h264", "openh264dec")}
HARDWARE_DECODERS = {"h265": ("v4l2slh265dec",), "h264": ("v4l2h264dec", "v4l2slh264dec")}


def on_frame(frame):
    """With --frames: called for every decoded frame, a numpy array of height x width x 3 bytes, BGR (OpenCV's
    order), for example 720 x 1280 x 3. Put your own processing here. It runs in GStreamer's thread, so keep it
    quick, or hand the frame to a queue; frames that arrive while it is busy are skipped, never queued up."""
    pass


def log(msg):
    print(time.strftime("%H:%M:%S  ") + msg, flush=True)


# ---------------------------------------------------------------- the bridge's stream

class UsbFrames:
    """Splits the bridge's byte stream into the remote's frames: FF 56 53, length LE16 at 5, type LE16 at 7,
    payload after the 11-byte header."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        b = self.buf
        b += data
        out, p = [], 0
        while True:
            m = b.find(b"\xff\x56\x53", p)
            if m < 0:
                p = max(p, len(b) - 2)
                break
            if len(b) - m < 11:
                p = m
                break
            n = b[m + 5] | b[m + 6] << 8
            if len(b) - m < 11 + n:
                p = m
                break
            out.append((b[m + 7] | b[m + 8] << 8, bytes(b[m + 11:m + 11 + n])))
            p = m + 11 + n
        del b[:p]
        return out


class VideoFrames:
    """Cuts the compressed frames out of the video payloads (frame type 3). Each starts with a 44-byte header:
    00 00 01 A0 (A1 = keyframe), payload length LE32 at 16, height LE16 at 24, width LE16 at 26; then the frame
    itself, Annex-B NAL units."""

    def __init__(self):
        self.buf = bytearray()

    def _marker(self, start):
        b = self.buf
        while True:
            i = b.find(b"\x00\x00\x01", start)
            if i < 0 or i + 3 >= len(b):
                return -1
            if b[i + 3] in (0xA0, 0xA1):
                return i
            start = i + 1

    def feed(self, payload):
        b = self.buf
        b += payload
        if len(b) > (4 << 20):
            b.clear()
        out, p = [], 0
        while True:
            m = self._marker(p)
            if m < 0:
                p = max(p, len(b) - 3)
                break
            if len(b) - m < VIDEO_HEADER:
                p = m
                break
            size = struct.unpack_from("<i", b, m + 16)[0]
            if size <= 0 or size > (4 << 20) - VIDEO_HEADER:
                p = m + 4
                continue
            if len(b) - m < VIDEO_HEADER + size:
                p = m
                break
            h, w = struct.unpack_from("<HH", b, m + 24)
            out.append((b[m + 3] == 0xA1, w, h, bytes(b[m + VIDEO_HEADER:m + VIDEO_HEADER + size])))
            p = m + VIDEO_HEADER + size
        del b[:p]
        return out


def detect_codec(frame):
    """h265 or h264, from the parameter sets at the start of a keyframe."""
    for start in range(len(frame) - 4):
        if frame[start:start + 3] == b"\x00\x00\x01":
            h = frame[start + 3]
            if not h & 0x81 and 32 <= (h >> 1) & 0x3F <= 34:
                return "h265"
            if not h & 0x80 and h & 0x1F in (7, 8):
                return "h264"
    return None


# ---------------------------------------------------------------- decoding

def find_element(names):
    return next((n for n in names if Gst.ElementFactory.find(n)), None)


class Decoder:
    def __init__(self, loop, window, frames, choice, sink):
        self.loop, self.window, self.frames, self.choice, self.sink = loop, window, frames, choice, sink
        self.lock = threading.Lock()
        self.pipeline = self.src = None
        self.codec = None
        self.software = choice == "software"
        self.failures = 0
        self.decoded = 0
        self.np = None
        if frames:
            try:
                import numpy
                self.np = numpy
            except ImportError:
                sys.exit("--frames needs numpy: sudo apt install python3-numpy")

    def _decoder_element(self, codec):
        if not self.software:
            if self.choice == "hardware":
                name = find_element(HARDWARE_DECODERS[codec])
                if name:
                    return name
                log("No hardware decoder in GStreamer here: using the software decoder.")
                self.software = True
            else:
                return "decodebin name=dec"  # GStreamer picks the best one it has
        name = find_element(SOFTWARE_DECODERS[codec])
        if not name:
            raise RuntimeError(f"no {codec.upper()} decoder: sudo apt install gstreamer1.0-libav")
        return name

    def _build(self, codec):
        dec = self._decoder_element(codec)
        head = (f"appsrc name=src is-live=true format=time do-timestamp=true "
                f"caps=video/x-{codec},stream-format=byte-stream,alignment=au ! {codec}parse ! {dec}")
        show = f"videoconvert ! {self.sink} sync=false"
        grab = ("videoconvert ! video/x-raw,format=BGR "
                "! appsink name=grab emit-signals=true max-buffers=1 drop=true sync=false")
        if self.window and self.frames:
            q = "queue leaky=downstream max-size-buffers=3"
            desc = f"{head} ! tee name=t  t. ! {q} ! {show}  t. ! {q} ! {grab}"
        else:
            desc = f"{head} ! {show if self.window else grab}"
        pipeline = Gst.parse_launch(desc)
        if "decodebin" in dec:
            pipeline.get_by_name("dec").connect("element-added", self._element_added)
        else:
            log(f"Decoder: {dec}")
        if self.frames:
            pipeline.get_by_name("grab").connect("new-sample", self._sample)
        bus = pipeline.get_bus()
        bus.add_signal_watch()
        bus.connect("message", self._message)
        pipeline.set_state(Gst.State.PLAYING)
        self.pipeline, self.src, self.codec = pipeline, pipeline.get_by_name("src"), codec

    def _element_added(self, _bin, element):
        factory = element.get_factory()
        if factory and "Decoder" in (factory.get_metadata("klass") or ""):
            log(f"Decoder: {factory.get_name()}")

    def push(self, key, codec, data):
        """From the network thread: one compressed frame."""
        with self.lock:
            if self.pipeline is None or codec != self.codec:
                if not key:
                    return  # (re)start on a keyframe
                if self.pipeline is not None:
                    self.pipeline.set_state(Gst.State.NULL)
                    self.pipeline = None
                try:
                    self._build(codec)
                except (GLib.Error, RuntimeError) as e:
                    log(f"Cannot build the decoder: {e}")
                    GLib.idle_add(self.loop.quit)
                    return
            self.src.emit("push-buffer", Gst.Buffer.new_wrapped(data))

    def _message(self, _bus, msg):
        if msg.type != Gst.MessageType.ERROR:
            return
        err, _debug = msg.parse_error()
        text = err.message
        if "window" in text.lower() and "closed" in text.lower():
            log("Window closed.")
            self.loop.quit()
            return
        with self.lock:
            if self.pipeline is not None:
                self.pipeline.set_state(Gst.State.NULL)
                self.pipeline = None  # rebuilt at the next keyframe
            self.failures += 1
            if not self.software and find_element(SOFTWARE_DECODERS.get(self.codec, ())):
                self.software = True
                log(f"Video error ({text}): switching to the software decoder.")
            elif self.failures >= 5:
                log(f"Video error ({text}): giving up.")
                self.loop.quit()
            else:
                log(f"Video error ({text}): starting again at the next keyframe.")

    def _sample(self, sink):
        sample = sink.emit("pull-sample")
        if sample is None:
            return Gst.FlowReturn.OK
        s = sample.get_caps().get_structure(0)
        w, h = s.get_value("width"), s.get_value("height")
        buf = sample.get_buffer()
        ok, info = buf.map(Gst.MapFlags.READ)
        if ok:
            try:
                a = self.np.frombuffer(info.data, dtype=self.np.uint8)
                stride = len(a) // h  # rows may be padded to 4 bytes
                frame = a[:stride * h].reshape(h, stride)[:, :w * 3].reshape(h, w, 3).copy()
            finally:
                buf.unmap(info)
            self.decoded += 1
            try:
                on_frame(frame)
            except Exception as e:  # a bug in on_frame must not stop the video
                log(f"on_frame: {e!r}")
        return Gst.FlowReturn.OK

    def stop(self):
        with self.lock:
            if self.pipeline is not None:
                self.pipeline.set_state(Gst.State.NULL)
                self.pipeline = None


# ---------------------------------------------------------------- network

class Stats:
    def __init__(self):
        self.bytes = self.frames = 0
        self.w = self.h = 0
        self.codec = None


def receive(host, port, decoder, stats, stop):
    """Connects to the bridge, asks for video every second, feeds the frames to the decoder; reconnects."""
    while not stop.is_set():
        try:
            s = socket.create_connection((host, port), timeout=5)
        except OSError as e:
            log(f"No connection to the bridge at {host}:{port} ({e}); retrying in 3 s.")
            stop.wait(3)
            continue
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(1.0)
        log(f"Connected to the bridge at {host}:{port}; asking for video.")
        usb, video = UsbFrames(), VideoFrames()
        last_request = 0.0
        last_data = time.monotonic()
        got_any = False
        try:
            while not stop.is_set():
                now = time.monotonic()
                if now - last_request >= 1.0:
                    s.sendall(struct.pack("<HH", 3, len(HB_VIDEO)) + HB_VIDEO)
                    last_request = now
                try:
                    data = s.recv(65536)
                except socket.timeout:
                    data = None
                if data == b"":
                    raise ConnectionError("the bridge closed the connection")
                if not data:
                    if time.monotonic() - last_data > 10:
                        raise TimeoutError("nothing from the bridge for 10 s")
                    continue
                got_any = True
                last_data = time.monotonic()
                stats.bytes += len(data)
                for ftype, payload in usb.feed(data):
                    if ftype != 3:
                        continue  # telemetry and status: not used here
                    for key, w, h, frame in video.feed(payload):
                        codec = detect_codec(frame) if key else stats.codec
                        if codec is None:
                            continue  # wait for the first keyframe
                        if codec != stats.codec:
                            log(f"Video: {codec.upper()} {w}x{h}")
                        stats.codec, stats.w, stats.h = codec, w, h
                        stats.frames += 1
                        decoder.push(key, codec, frame)
        except OSError as e:
            # A bridge that already serves a ground station closes new connections at once.
            hint = "" if got_any else " Is another ground station (window or program) connected to it?"
            log(f"Link to the bridge lost ({e}).{hint} Reconnecting in 3 s.")
        finally:
            s.close()
        stop.wait(3)


def report(stats, decoder, stop):
    last = (0, 0, 0, time.monotonic())
    while not stop.wait(5):
        now = time.monotonic()
        b, f, d, t = last
        dt = now - t
        if stats.frames == f:
            log(f"No video yet ({(stats.bytes - b) / 1024 / dt:.0f} KB/s from the bridge). Are the remote and the "
                f"drone switched on?")
        else:
            extra = f", {(decoder.decoded - d) / dt:.0f} frames/s to on_frame()" if decoder.frames else ""
            log(f"Video {stats.codec.upper()} {stats.w}x{stats.h}: {(stats.frames - f) / dt:.0f} frames/s, "
                f"{(stats.bytes - b) / 1024 / dt:.0f} KB/s{extra}")
        last = (stats.bytes, stats.frames, decoder.decoded, now)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bridge", nargs="?", default="teensy",
                    help="teensy (192.168.50.3), esp32p4 (192.168.50.2) or an address; default teensy")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--frames", action="store_true", help="hand every decoded frame to on_frame() (numpy, BGR)")
    ap.add_argument("--no-window", action="store_true", help="no video window")
    ap.add_argument("--decoder", choices=("auto", "software", "hardware"), default="auto",
                    help="auto: GStreamer picks, software if that fails (default)")
    ap.add_argument("--sink", default="autovideosink", help=argparse.SUPPRESS)  # e.g. fakesink for tests
    args = ap.parse_args()
    if args.no_window and not args.frames:
        ap.error("--no-window needs --frames (otherwise nothing would use the video)")
    host = BRIDGES.get(args.bridge, args.bridge)

    Gst.init(None)
    loop = GLib.MainLoop()
    decoder = Decoder(loop, not args.no_window, args.frames, args.decoder, args.sink)
    stats, stop = Stats(), threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, sig, loop.quit)
    threading.Thread(target=receive, args=(host, args.port, decoder, stats, stop), daemon=True).start()
    threading.Thread(target=report, args=(stats, decoder, stop), daemon=True).start()
    try:
        loop.run()
    finally:
        stop.set()
        decoder.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
