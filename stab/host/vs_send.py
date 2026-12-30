#!/usr/bin/env python3
"""Send shaky video to the Nexys A7 video stabilizer (stab/board/nexys_a7_vs_top.sv) over Ethernet.

    python3 vs_send.py shaky.mp4                 # anything ffmpeg reads, scaled/cropped to 320x240
    python3 vs_send.py --clip rough              # a test clip with known shake (stab/model/clips.py)
    python3 vs_send.py --loop --fps 25 shaky.mp4
    python3 vs_send.py --stats                   # just print the board's counters
    python3 vs_send.py --clip rough --log run.csv  # also record the board's per-frame motion

The PC does no image processing: it sends each 320x240 frame as 120 datagrams, one line pair
each (stab/README.md "Protocol"), at the video's frame rate. The board finds the motion, smooths
it and shows the corrected frames on VGA. With --log, the PC asks the board for its counters
after every frame and writes the motion and correction it found (one line a processed frame).
"""
import argparse
import os
import socket
import struct
import subprocess
import sys
import time

PORT, CPORT = 28300, 28301
W, H = 320, 240
STATS = ("frames", "frames_dropped", "pairs_lost", "processed", "shown", "skipped", "no_fit",
         "datagrams", "bad_datagrams", "late_datagrams", "motion_txty", "motion_rz", "corr_txty",
         "corr_rz", "match_inl_feat", "cycles", "shown_id", "switches")


def datagrams(Y, C, frame_no, new_stream=False):
    """frame (Y 240x320, C 120x160x2 uint8) -> 120 payloads: 'V' 'S', flags (bit 0 = a new stream,
    on the first pair only), pair, frame number (16 bits), then the pair's 960 bytes"""
    out = []
    for p in range(H // 2):
        flags = 1 if (new_stream and p == 0) else 0
        body = Y[2 * p].tobytes() + Y[2 * p + 1].tobytes() + C[p].reshape(-1).tobytes()
        out.append(b"VS" + struct.pack(">BBH", flags, p, frame_no & 0xFFFF) + body)
    return out


def s16(v):
    return v - 65536 if v & 0x8000 else v


def parse_stats(pl):
    """the board's 'V' 'S' 'R' answer -> dict; the packed fields split into signed halves"""
    assert pl[:3] == b"VSR" and len(pl) == 3 + 4 * len(STATS), pl[:8]
    v = dict(zip(STATS, struct.unpack(">%dI" % len(STATS), pl[3:])))
    for k, (a, b) in (("motion_txty", ("motion_tx", "motion_ty")), ("motion_rz", ("motion_r", "motion_z")),
                      ("corr_txty", ("corr_tx", "corr_ty")), ("corr_rz", ("corr_r", "corr_z"))):
        v[a] = s16(v[k] >> 16)
        v[b] = s16(v[k] & 0xFFFF)
    m = v["match_inl_feat"]
    v["matches"], v["inliers"], v["features"] = (m >> 24) & 63, (m >> 16) & 63, (m >> 8) & 63
    return v


def frames_from_video(path, fps):
    """decode any video with ffmpeg into 320x240 frames (scaled to cover, centre-cropped)"""
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "model"))
    import numpy as np
    from clips import rgb_to_ycc420
    cmd = ["ffmpeg", "-v", "error", "-i", path, "-an", "-vf",
           "scale=w=%d:h=%d:force_original_aspect_ratio=increase,crop=%d:%d,fps=%g" % (W, H, W, H, fps),
           "-f", "rawvideo", "-pix_fmt", "rgb24", "-"]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    n = W * H * 3
    while True:
        b = p.stdout.read(n)
        if len(b) < n:
            break
        yield rgb_to_ycc420(np.frombuffer(b, np.uint8).reshape(H, W, 3))


def frames_from_clip(name):
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "model"))
    import clips
    c = clips.clip(name)
    return list(zip(c["Y"], c["C"]))


def query(sock, addr, timeout=1.0):
    sock.sendto(b"Q", (addr, CPORT))
    sock.settimeout(timeout)
    try:
        while True:
            pl, src = sock.recvfrom(2048)
            if src[1] == CPORT and pl[:3] == b"VSR":
                return parse_stats(pl)
    except socket.timeout:
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("video", nargs="?")
    ap.add_argument("--clip", help="a test clip from stab/model/clips.py (still, pan, movers, rough, dark)")
    ap.add_argument("--ip", default="192.168.7.10")
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--stats", action="store_true")
    ap.add_argument("--log", help="write the board's per-frame motion here (CSV)")
    a = ap.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("", 0))
    if a.stats:
        st = query(sock, a.ip)
        if st is None:
            sys.exit("no answer from %s (cable, address, firewall?)" % a.ip)
        for k in STATS + ("motion_tx", "motion_ty", "motion_r", "motion_z", "corr_tx", "corr_ty", "corr_r",
                          "corr_z", "matches", "inliers", "features"):
            print("%-16s %s" % (k, st[k]))
        return
    if not a.video and not a.clip:
        ap.error("a video file or --clip")
    log = open(a.log, "w") if a.log else None
    if log:
        log.write("frame,processed,no_fit_total,matches,inliers,features,motion_tx16,motion_ty16,motion_r,motion_z,"
                  "corr_tx16,corr_ty16,corr_r,corr_z,cycles\n")
    fno = 0
    first = True
    period = 1.0 / a.fps
    while True:
        src = frames_from_clip(a.clip) if a.clip else frames_from_video(a.video, a.fps)
        t0 = time.monotonic()
        k = 0
        last_proc = None
        for Y, C in src:
            dg = datagrams(Y, C, fno, new_stream=first)
            first = False
            gap = period / len(dg) * 0.8
            for d in dg:
                sock.sendto(d, (a.ip, PORT))
                time.sleep(gap)
            fno += 1
            k += 1
            if log:
                st = query(sock, a.ip, 0.2)
                if st and st["processed"] != last_proc:
                    last_proc = st["processed"]
                    log.write("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n" % (
                        fno - 1, st["processed"], int(st["no_fit"]), st["matches"], st["inliers"], st["features"],
                        st["motion_tx"], st["motion_ty"], st["motion_r"], st["motion_z"],
                        st["corr_tx"], st["corr_ty"], st["corr_r"], st["corr_z"], st["cycles"]))
            wait = t0 + k * period - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        if not a.loop:
            break
        first = True
    st = query(sock, a.ip)
    if st:
        print("frames %d processed %d shown %d dropped %d pairs lost %d no motion found %d" % (
            st["frames"], st["processed"], st["shown"], st["frames_dropped"], st["pairs_lost"], st["no_fit"]))
    else:
        print("no answer to the statistics question")


if __name__ == "__main__":
    main()
