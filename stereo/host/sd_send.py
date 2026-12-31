#!/usr/bin/env python3
"""Send rectified stereo pairs to the Nexys A7 stereo depth camera (stereo/board/nexys_a7_sd_top.sv)
over Ethernet.

    python3 sd_send.py --left im2.png --right im6.png        # one pair, sent once (or --loop)
    python3 sd_send.py --sbs clip.mp4 --fps 30 --loop        # side-by-side stereo video
    python3 sd_send.py --cams 0 1 --calib stereo_calib.npz   # two webcams, rectified with OpenCV
    python3 sd_send.py --stats                               # just print the board's counters

The board needs rectified pairs: the two cameras side by side, same height, rows lined up (a point
appears on the same row in both pictures, further left in the right picture). Middlebury and KITTI
pictures are already rectified. Two loose webcams need a calibration first (OpenCV's
stereoCalibrate + stereoRectify, saved as an .npz with map1x, map1y, map2x, map2y from
initUndistortRectifyMap). Each picture is made grey (ITU-R 601), scaled to cover 320 x 240 with
the same scale for both (area filter) and centre-cropped, or with --pad shrunk to fit and padded
(KITTI's wide pictures). Disparities over 63 pixels (after the scaling) are out of the board's
range: shrink more (--scale) for close scenes.

Protocol (stereo/README.md): UDP 28500, one datagram per row: 'S' 'D' flags row frame_hi frame_lo,
then the left row (320 bytes) and the right row (320 bytes). flags bit 0: a new stream.
Each run flags its first datagram as a new stream and numbers its frames from a random start. If
that one datagram is lost, the board would drop the new frames as late while they are at most 64
numbers behind the last run's; with a random start that happens about once in a thousand runs
(and then only until the count passes the old one), not whenever a short run is followed by another.
UDP 28501: 'Q' -> 'S' 'D' 'R' + 18 big-endian 32-bit counters.
"""
import argparse
import random
import socket
import struct
import subprocess
import sys
import time

import numpy as np

PORT, CPORT = 28500, 28501
W, H = 320, 240
STATS = ("frames", "rows_lost", "rows_late", "processed", "shown", "given_up", "dropped", "cycles",
         "datagrams", "bad_datagrams", "late_datagrams", "switches", "fps", "r13", "r14", "r15", "r16", "r17")


def datagrams(left, right, frame_no, new_stream=False):
    """a pair (240 x 320 uint8 each) -> 240 payloads"""
    out = []
    for r in range(H):
        flags = 1 if (new_stream and r == 0) else 0
        out.append(b"SD" + struct.pack(">BBH", flags, r, frame_no & 0xFFFF) + left[r].tobytes() + right[r].tobytes())
    return out


def parse_stats(pl):
    assert pl[:3] == b"SDR" and len(pl) == 3 + 4 * len(STATS), pl[:8]
    v = dict(zip(STATS, struct.unpack(">%dI" % len(STATS), pl[3:])))
    v["fps_processed"], v["fps_shown"] = v["fps"] >> 16, v["fps"] & 0xFFFF
    return v


def grey(a):
    """RGB (h, w, 3) or grey -> grey uint8, ITU-R 601 weights"""
    a = np.asarray(a)
    if a.ndim == 2:
        return a.astype(np.uint8)
    f = a[..., :3].astype(np.float64)
    return np.clip(np.round(0.299 * f[..., 0] + 0.587 * f[..., 1] + 0.114 * f[..., 2]), 0, 255).astype(np.uint8)


def fit(left, right, scale=None, pad=False):
    """both pictures to 320 x 240 the same way: scaled to cover (or to fit with pad) and centred"""
    from PIL import Image
    h, w = left.shape
    s = scale or (min if pad else max)(W / w, H / h)
    nw, nh = max(1, round(w * s)), max(1, round(h * s))
    out = []
    for a in (left, right):
        im = np.asarray(Image.fromarray(a).resize((nw, nh), Image.BOX))
        canvas = np.zeros((max(H, nh), max(W, nw)), np.uint8)
        y0, x0 = (canvas.shape[0] - nh) // 2, (canvas.shape[1] - nw) // 2
        canvas[y0:y0 + nh, x0:x0 + nw] = im
        cy, cx = (canvas.shape[0] - H) // 2, (canvas.shape[1] - W) // 2
        out.append(np.ascontiguousarray(canvas[cy:cy + H, cx:cx + W]))
    return out


def pairs_from_sbs(path, fps):
    """a side-by-side stereo video (left half | right half), decoded by ffmpeg"""
    probe = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                            "stream=width,height", "-of", "csv=p=0", path], capture_output=True, text=True)
    w, h = [int(v) for v in probe.stdout.strip().split(",")[:2]]
    cmd = ["ffmpeg", "-v", "error", "-i", path, "-an", "-vf", "fps=%g,format=gray" % fps,
           "-f", "rawvideo", "-pix_fmt", "gray", "-"]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    while True:
        b = p.stdout.read(w * h)
        if len(b) < w * h:
            break
        f = np.frombuffer(b, np.uint8).reshape(h, w)
        yield f[:, :w // 2], f[:, w // 2:]


def pairs_from_cams(i0, i1, calib):
    import cv2
    c0, c1 = cv2.VideoCapture(i0), cv2.VideoCapture(i1)
    maps = np.load(calib) if calib else None
    while True:
        ok0, f0 = c0.read()
        ok1, f1 = c1.read()
        if not (ok0 and ok1):
            break
        g0, g1 = cv2.cvtColor(f0, cv2.COLOR_BGR2GRAY), cv2.cvtColor(f1, cv2.COLOR_BGR2GRAY)
        if maps is not None:
            g0 = cv2.remap(g0, maps["map1x"], maps["map1y"], cv2.INTER_LINEAR)
            g1 = cv2.remap(g1, maps["map2x"], maps["map2y"], cv2.INTER_LINEAR)
        yield g0, g1


def query(sock, addr, timeout=1.0):
    sock.sendto(b"Q", (addr, CPORT))
    sock.settimeout(timeout)
    try:
        while True:
            pl, src = sock.recvfrom(2048)
            if src[1] == CPORT and pl[:3] == b"SDR":
                return parse_stats(pl)
    except socket.timeout:
        return None


def send_pair(sock, ip, left, right, fno, first, period):
    """the pair's rows spread over 80 % of the frame period. A sleep can't be shorter than about
    1 ms (15.6 ms on older Windows Pythons), so the rows go out on a schedule and the sender only
    sleeps when it is 2 ms or more ahead of it: a sleep after every row would cap the frame rate
    at a few frames a second. The board keeps up with rows at the full 100 Mbit/s line rate."""
    dg = datagrams(left, right, fno, new_stream=first)
    gap = period / len(dg) * 0.8 if period else 0.0
    t0 = time.monotonic()
    for i, d in enumerate(dg):
        ahead = t0 + i * gap - time.monotonic()
        if ahead >= 0.002:
            time.sleep(ahead)
        sock.sendto(d, (ip, PORT))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--left")
    ap.add_argument("--right")
    ap.add_argument("--sbs", help="side-by-side stereo video")
    ap.add_argument("--cams", nargs=2, type=int, help="two camera indices (left, right)")
    ap.add_argument("--calib", help=".npz with map1x, map1y, map2x, map2y (rectification maps)")
    ap.add_argument("--ip", default="192.168.7.10")
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--scale", type=float, help="scale factor (default: cover 320 x 240)")
    ap.add_argument("--pad", action="store_true", help="shrink to fit and pad instead of cropping")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--stats", action="store_true")
    a = ap.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("", 0))
    if a.stats:
        st = query(sock, a.ip)
        if st is None:
            sys.exit("no answer from %s (cable, address, firewall?)" % a.ip)
        for k in STATS[:12] + ("fps_processed", "fps_shown"):
            print("%-16s %s" % (k, st[k]))
        return
    period = 1.0 / a.fps
    fno = random.randrange(1 << 16)
    if a.left and a.right:
        from PIL import Image
        L, R = fit(grey(Image.open(a.left).convert("RGB")), grey(Image.open(a.right).convert("RGB")), a.scale, a.pad)
        first = True
        while True:
            t0 = time.monotonic()
            send_pair(sock, a.ip, L, R, fno, first, period)
            first = False
            fno += 1
            if not a.loop:
                break
            time.sleep(max(0.0, t0 + period - time.monotonic()))
    elif a.sbs or a.cams:
        first = True
        while True:
            t0 = time.monotonic()
            k = 0
            src = pairs_from_sbs(a.sbs, a.fps) if a.sbs else pairs_from_cams(a.cams[0], a.cams[1], a.calib)
            for l, r in src:
                L, R = fit(l, r, a.scale, a.pad)
                send_pair(sock, a.ip, L, R, fno, first, period)
                first = False
                fno += 1
                k += 1
                time.sleep(max(0.0, t0 + k * period - time.monotonic()))
            if not a.loop or a.cams:
                break
            first = True
    else:
        ap.error("--left/--right, --sbs, --cams or --stats")
    st = query(sock, a.ip)
    if st:
        print("frames %d processed %d shown %d given up %d rows lost %d, %d frames/s" % (
            st["frames"], st["processed"], st["shown"], st["given_up"], st["rows_lost"], st["fps_processed"]))
    else:
        print("no answer to the statistics question")


if __name__ == "__main__":
    main()
