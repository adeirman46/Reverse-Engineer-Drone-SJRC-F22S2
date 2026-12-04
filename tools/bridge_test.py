#!/usr/bin/env python3
"""
bridge_test.py - test a USB bridge board (ESP32-P4, Teensy 4.1 or Raspberry Pi) without the remote and without
the drone.

This computer plays both ends: the remote, through a USB cable to the board's device port (the board must show
up as 18d1:2d00, "Android Accessory"), and the ground station, over the network on TCP port 9000. Checks:

  1. the accessory handshake the remote may send (GET_PROTOCOL, SEND_STRING, START) and the reconnection,
  2. the bridge's own heartbeats (frame types 1 and 5 every second; type 3, the video request, only while a
     ground station asks for video),
  3. ground station -> remote: packets arrive as correct FF 56 53 frames, types 18 and 20 never arrive,
  4. remote -> ground station: a stream like the remote's video (about 450 KB/s) arrives byte for byte,
  5. the highest rate the USB link carries.

Needs pyusb (pip install pyusb) and permission for the USB device (Ubuntu's android rules give it to the
logged-in user). Nothing here reaches a real remote or drone.

Usage: python3 tools/bridge_test.py [--host BRIDGE_IP] [--seconds 10] [--rate 450] [--usb-only]
"""
import argparse
import os
import random
import socket
import struct
import sys
import threading
import time

try:
    import usb.core
    import usb.util
except ImportError:
    sys.exit("pyusb is missing: pip install pyusb")

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "dgx-spark"))
from pindad_gcs import protocol as P  # noqa: E402
from pindad_gcs.link import find_bridge  # noqa: E402

AOA_VID, AOA_PID = 0x18D1, 0x2D00
EP_IN, EP_OUT = 0x81, 0x02


def frame(ftype, payload, seq):
    """Like P.usb_frame, without the block on types 18/20 (the test checks that the bridge refuses them)."""
    x = 0
    for b in payload:
        x ^= b
    return b"\xff\x56\x53" + struct.pack("<HHH", seq & 0xFFFF, len(payload), ftype) + bytes([x, 0]) + payload


def parse_frames(buf):
    """Split FF 56 53 frames; returns (frames, rest). frames: (seq, type, payload, xor_ok)."""
    out = []
    while True:
        i = buf.find(b"\xff\x56\x53")
        if i < 0 or len(buf) - i < 11:
            return out, buf[i:] if i >= 0 else b""
        seq, n, ftype = struct.unpack_from("<HHH", buf, i + 3)
        if len(buf) - i < 11 + n:
            return out, buf[i:]
        payload = bytes(buf[i + 11:i + 11 + n])
        x = 0
        for b in payload:
            x ^= b
        out.append((seq, ftype, payload, x == buf[i + 9]))
        buf = buf[i + 11 + n:]


class Results:
    def __init__(self):
        self.failed = 0

    def check(self, ok, text):
        print(("  ok    " if ok else "  FAIL  ") + text, flush=True)
        if not ok:
            self.failed += 1
        return ok


def find_board(wait):
    end = time.time() + wait
    while time.time() < end:
        dev = usb.core.find(idVendor=AOA_VID, idProduct=AOA_PID)
        if dev is not None:
            return dev
        time.sleep(0.2)
    return None


def open_board(dev):
    dev.set_configuration()
    usb.util.claim_interface(dev, 0)
    return dev


def handshake(dev, res):
    """What a remote that does not check the product id first would send."""
    ver = dev.ctrl_transfer(0xC0, 51, 0, 0, 2, timeout=1000)
    res.check(bytes(ver) == b"\x02\x00", f"GET_PROTOCOL answered {bytes(ver).hex()} (expected 0200, version 2)")
    for idx, s in enumerate(["vison", "", "", "0.1", "", ""]):
        dev.ctrl_transfer(0x40, 52, 0, idx, s.encode() + b"\0", timeout=1000)
    dev.ctrl_transfer(0x40, 53, 0, 0, None, timeout=1000)
    usb.util.dispose_resources(dev)
    time.sleep(0.3)
    gone = usb.core.find(idVendor=AOA_VID, idProduct=AOA_PID) is None
    back = find_board(5)
    res.check(back is not None, "board reconnected as an accessory after START"
              + ("" if gone else " (reconnection was quicker than 0.3 s)"))
    return back


def read_usb(dev, seconds):
    buf, end = bytearray(), time.time() + seconds
    while time.time() < end:
        try:
            buf += bytes(dev.read(EP_IN, 16384, timeout=200))
        except usb.core.USBTimeoutError:
            pass
    return bytes(buf)


def test_heartbeats(dev, res):
    frames, _ = parse_frames(read_usb(dev, 3.5))
    types = [t for _, t, _, _ in frames]
    res.check(all(ok for *_, ok in frames), f"{len(frames)} frames from the bridge, all with a correct XOR")
    res.check(types.count(1) >= 3 and types.count(5) >= 3,
              f"heartbeats in 3.5 s: type 1 x{types.count(1)}, type 5 x{types.count(5)} (type 3 x{types.count(3)}: "
              "the video request comes only while a ground station asks for video)")
    want = {1: P.HB_TYPE1, 5: P.HB_TYPE5, 3: P.HB_VIDEO}
    res.check(all(p == want[t] for _, t, p, _ in frames if t in want), "heartbeat payloads as in protocol.py")
    seqs = [s for s, *_ in frames]
    res.check(all((b - a) & 0xFFFF == 1 for a, b in zip(seqs, seqs[1:])), "frame numbers count up by one")


def test_downlink(dev, sock, res):
    rnd = random.Random(1)
    sent = [(6, bytes(rnd.randrange(256) for _ in range(n))) for n in (20, 53, 117, 300, 1000, 4096)]
    blocked = [(18, b"\x01\x02"), (20, b"\x03\x04")]
    for ftype, payload in blocked[:1] + sent[:3] + blocked[1:] + sent[3:]:
        sock.sendall(struct.pack("<HH", ftype, len(payload)) + payload)
    frames, _ = parse_frames(read_usb(dev, 2.5))
    got = [(t, p) for _, t, p, ok in frames if t not in (1, 3, 5) and ok]
    res.check(got == sent, f"ground station -> remote: {len(got)} of {len(sent)} packets arrived intact and in order"
              " (sizes 20 to 4096, one ending exactly on a USB packet)")
    res.check(not any(t in (18, 20) for _, t, _, _ in frames), "frame types 18 and 20 were refused")


class TcpReader(threading.Thread):
    def __init__(self, sock):
        super().__init__(daemon=True)
        self.sock, self.buf, self.stop = sock, bytearray(), False

    def run(self):
        self.sock.settimeout(0.5)
        while not self.stop:
            try:
                data = self.sock.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            self.buf += data


def remote_stream(n, seed):
    """Bytes shaped like the remote's: video frames of 1-6 KB plus telemetry, as FF 56 53 frames."""
    rnd, out, seq = random.Random(seed), bytearray(), 0
    while len(out) < n:
        seq += 1
        if seq % 4:
            out += frame(6, bytes(rnd.randrange(256) for _ in range(rnd.randrange(12, 40))), seq)
        else:
            out += frame(2, rnd.randbytes(rnd.randrange(1000, 6000)), seq)
    return bytes(out[:n])


def push(dev, data, rate_kbs):
    """Write to the remote->board endpoint in 4 KB transfers, at rate_kbs (0 = as fast as possible)."""
    t0, sent = time.time(), 0
    for i in range(0, len(data), 4096):
        sent += dev.write(EP_OUT, data[i:i + 4096], timeout=2000)
        if rate_kbs:
            ahead = sent / (rate_kbs * 1024) - (time.time() - t0)
            if ahead > 0:
                time.sleep(ahead)
    return sent / max(time.time() - t0, 1e-6) / 1024


def test_usb_rate(dev, res, seconds):
    """Without a ground station the bridge drops what the remote sends, but its USB side must still keep up."""
    data = remote_stream(1000 * 1024 * seconds, seconds)
    got_rate = push(dev, data, 0)
    res.check(got_rate > 450, f"remote -> bridge over USB, as fast as possible: {got_rate:.0f} KB/s "
              "(the video needs about 450)")
    frames, _ = parse_frames(read_usb(dev, 2.5))
    types = [t for _, t, _, _ in frames]
    res.check(types.count(1) >= 2 and types.count(5) >= 2, "heartbeats still coming after the stream")


def test_uplink(dev, host, res, seconds, rate):
    for label, kbs in ((f"{rate} KB/s, about the remote's video rate", rate), ("as fast as possible", 0)):
        sock = socket.create_connection((host, 9000), timeout=5)
        reader = TcpReader(sock)
        reader.start()
        time.sleep(0.5)  # the bridge empties its buffer for a new ground station
        data = remote_stream(int((kbs or 1000) * 1024 * seconds), seconds + kbs)
        got_rate = push(dev, data, kbs)
        end = time.time() + 5
        while len(reader.buf) < len(data) and time.time() < end:
            time.sleep(0.1)
        reader.stop = True
        sock.close()
        got = bytes(reader.buf)
        same = got == data
        where = ""
        if not same:
            n = min(len(got), len(data))
            where = f", first difference at byte {next((i for i in range(n) if got[i] != data[i]), n)}"
        res.check(same, f"remote -> ground station, {label}: USB took {got_rate:.0f} KB/s, "
                  f"{len(got) // 1024} of {len(data) // 1024} KB arrived over TCP{where}")
        if kbs and not same:
            break


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="auto", help="bridge address (default: search the local network)")
    ap.add_argument("--seconds", type=int, default=10, help="length of each stream test")
    ap.add_argument("--rate", type=int, default=450, help="stream rate in KB/s like the remote's video (450)")
    ap.add_argument("--no-handshake", action="store_true", help="skip the accessory handshake")
    ap.add_argument("--usb-only", action="store_true", help="only the USB checks (no network needed)")
    args = ap.parse_args()
    res = Results()

    print("USB (this computer plays the remote):")
    dev = find_board(3)
    if not res.check(dev is not None, "board found as 18d1:2d00 (Android accessory)"):
        sys.exit("Plug the board's USB device port into this computer (ESP32-P4: the bottom-left USB-A with jumper H3 "
                 "off, through the OTG adapter; Teensy 4.1: its micro-USB).")
    if not args.no_handshake:
        dev = handshake(dev, res)
        if dev is None:
            sys.exit(1)
    open_board(dev)
    test_heartbeats(dev, res)
    if args.usb_only:
        test_usb_rate(dev, res, 3)
        usb.util.release_interface(dev, 0)
        usb.util.dispose_resources(dev)
        print(f"\n{'All USB checks passed.' if not res.failed else f'{res.failed} check(s) failed.'}")
        sys.exit(1 if res.failed else 0)

    print("Network (this computer plays the ground station):")
    host = args.host
    if host == "auto":
        print("  searching the local network for port 9000...", flush=True)
        host = find_bridge(9000)
        if not res.check(host is not None, "bridge found on the network"):
            sys.exit("Check the board's Ethernet cable and its log for the address, then use --host.")
    sock = socket.create_connection((host, 9000), timeout=5)
    res.check(True, f"connected to {host}:9000")
    test_downlink(dev, sock, res)
    sock.close()
    test_uplink(dev, host, res, args.seconds, args.rate)

    usb.util.release_interface(dev, 0)
    usb.util.dispose_resources(dev)
    print(f"\n{'All checks passed.' if not res.failed else f'{res.failed} check(s) failed.'}")
    sys.exit(1 if res.failed else 0)


if __name__ == "__main__":
    main()
