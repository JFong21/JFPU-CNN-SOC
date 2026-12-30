#!/usr/bin/env python3
"""Send low-resolution video to the Nexys A7 neural-network upscaler (sr/board/nexys_a7_sr_top.sv)
over Ethernet.

    python3 sr_send.py video.mp4                # anything ffmpeg reads, scaled/cropped to 160x120
    python3 sr_send.py --loop --fps 25 video.mp4
    python3 sr_send.py --image photo.png        # one picture (shrunk to 160x120), sent once
    python3 sr_send.py --stats                  # just print the board's counters

The PC does no enlarging: it shrinks each frame to 160x120 (ffmpeg's area filter, like a cheap
camera or a low-bitrate stream), converts it to YCbCr 4:2:0 and sends it as 60 datagrams, one
line pair each (sr/README.md "Protocol"), at the video's frame rate. The board enlarges it 2x
with its network and shows it on VGA, next to bicubic if the switches say so.
"""
import argparse
import socket
import struct
import subprocess
import sys
import time

import numpy as np

PORT, CPORT = 28400, 28401
W, H = 160, 120
STATS = ("frames", "frames_dropped", "pairs_lost", "processed", "shown", "skipped", "cycles",
         "datagrams", "bad_datagrams", "late_datagrams", "switches", "divider", "fps", "r13", "r14",
         "r15", "r16", "r17")


def rgb_to_ycc420(rgb):
    """JFIF (full-range) YCbCr: Y (120 x 160) and the 2x2-averaged (Cb, Cr) (60 x 80 x 2), uint8"""
    f = rgb.astype(np.float64)
    y = 0.299 * f[..., 0] + 0.587 * f[..., 1] + 0.114 * f[..., 2]
    cb = 128 - 0.168736 * f[..., 0] - 0.331264 * f[..., 1] + 0.5 * f[..., 2]
    cr = 128 + 0.5 * f[..., 0] - 0.418688 * f[..., 1] - 0.081312 * f[..., 2]
    c = np.stack([cb, cr], -1)
    c = (c[0::2, 0::2] + c[1::2, 0::2] + c[0::2, 1::2] + c[1::2, 1::2]) / 4
    return np.clip(np.round(y), 0, 255).astype(np.uint8), np.clip(np.round(c), 0, 255).astype(np.uint8)


def datagrams(Y, C, frame_no, new_stream=False):
    """frame (Y 120x160, C 60x80x2 uint8) -> 60 payloads: 'S' 'R', flags (bit 0 = a new stream,
    on the first pair only), pair, frame number (16 bits), then the pair's 480 bytes"""
    out = []
    for p in range(H // 2):
        flags = 1 if (new_stream and p == 0) else 0
        body = Y[2 * p].tobytes() + Y[2 * p + 1].tobytes() + C[p].reshape(-1).tobytes()
        out.append(b"SR" + struct.pack(">BBH", flags, p, frame_no & 0xFFFF) + body)
    return out


def parse_stats(pl):
    """the board's 'S' 'R' 'R' answer -> dict"""
    assert pl[:3] == b"SRR" and len(pl) == 3 + 4 * len(STATS), pl[:8]
    v = dict(zip(STATS, struct.unpack(">%dI" % len(STATS), pl[3:])))
    v["fps_processed"], v["fps_shown"] = v["fps"] >> 16, v["fps"] & 0xFFFF
    return v


def frames_from_video(path, fps):
    """decode any video with ffmpeg into 160x120 frames (scaled to cover with the area filter,
    centre-cropped)"""
    cmd = ["ffmpeg", "-v", "error", "-i", path, "-an", "-vf",
           "scale=w=%d:h=%d:force_original_aspect_ratio=increase:flags=area,crop=%d:%d,fps=%g" % (W, H, W, H, fps),
           "-f", "rawvideo", "-pix_fmt", "rgb24", "-"]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    n = W * H * 3
    while True:
        b = p.stdout.read(n)
        if len(b) < n:
            break
        yield rgb_to_ycc420(np.frombuffer(b, np.uint8).reshape(H, W, 3))


def frame_from_image(path):
    from PIL import Image
    im = Image.open(path).convert("RGB")
    s = max(W / im.size[0], H / im.size[1])
    im = im.resize((max(W, round(im.size[0] * s)), max(H, round(im.size[1] * s))), Image.BOX)
    x0, y0 = (im.size[0] - W) // 2, (im.size[1] - H) // 2
    return rgb_to_ycc420(np.asarray(im.crop((x0, y0, x0 + W, y0 + H))))


def query(sock, addr, timeout=1.0):
    sock.sendto(b"Q", (addr, CPORT))
    sock.settimeout(timeout)
    try:
        while True:
            pl, src = sock.recvfrom(2048)
            if src[1] == CPORT and pl[:3] == b"SRR":
                return parse_stats(pl)
    except socket.timeout:
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("video", nargs="?")
    ap.add_argument("--image", help="send one picture")
    ap.add_argument("--ip", default="192.168.7.10")
    ap.add_argument("--fps", type=float, default=30.0)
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
    if a.image:
        Y, C = frame_from_image(a.image)
        for d in datagrams(Y, C, 0, new_stream=True):
            sock.sendto(d, (a.ip, PORT))
            time.sleep(0.0002)
        return
    if not a.video:
        ap.error("a video file, --image or --stats")
    fno, first, period = 0, True, 1.0 / a.fps
    while True:
        t0 = time.monotonic()
        k = 0
        for Y, C in frames_from_video(a.video, a.fps):
            dg = datagrams(Y, C, fno, new_stream=first)
            first = False
            gap = period / len(dg) * 0.8
            for d in dg:
                sock.sendto(d, (a.ip, PORT))
                time.sleep(gap)
            fno += 1
            k += 1
            wait = t0 + k * period - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        if not a.loop:
            break
        first = True
    st = query(sock, a.ip)
    if st:
        print("frames %d processed %d shown %d dropped %d pairs lost %d, %d frames/s" % (
            st["frames"], st["processed"], st["shown"], st["frames_dropped"], st["pairs_lost"], st["fps_processed"]))
    else:
        print("no answer to the statistics question")


if __name__ == "__main__":
    main()
