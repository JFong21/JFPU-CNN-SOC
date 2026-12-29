#!/usr/bin/env python3
"""Play an MPEG-1 video on the Nexys A7 player (mpeg/board/nexys_a7_mpeg_top.sv) over Ethernet.

    python3 mp_send.py video.m1v                  # an MPEG-1 video elementary stream
    python3 mp_send.py --convert holiday.mp4      # anything ffmpeg reads: converted first
    python3 mp_send.py --loop video.m1v           # again and again (a new stream each time)
    python3 mp_send.py --stats                    # just print the board's counters

The board decodes up to 320x240 (bigger pictures are refused: --convert scales to fit). The PC
side does no decoding: it cuts the file into datagrams (mpeg/README.md "Protocol") and keeps the
board's 16 KiB stream FIFO from overflowing, by asking for the board's counters ('Q') and
sending only while what it has sent and the board hasn't yet taken fits. The board plays at
the stream's own frame rate, so the file goes at the speed the board eats it. At the end an 'E'
tells the board the stream is over (the last picture is shown; it would also notice after half a
second without data).
"""
import argparse
import os
import socket
import struct
import subprocess
import sys
import tempfile
import time

PORT, CPORT = 28200, 28201
CHUNK = 1024                      # stream bytes a datagram (+ 8 header bytes)
FIFO = 16384                      # the board's FIFO entries
MARGIN = 1024                     # kept free (gap marks, end-of-stream entries, rounding)
STATS = ("seen_bytes", "accepted_bytes", "decoder_bytes", "datagrams", "datagrams_lost",
         "datagrams_dropped", "datagrams_late", "bad_datagrams", "stream_ends", "pictures",
         "shown", "errors", "skipped", "concealed", "size", "fifo_used")


def datagrams(data, chunk=CHUNK, first_seq=0, new_stream=True):
    """the stream cut into datagram payloads: 'M' 'V', flags (bit 0 on the first one if
    new_stream), sequence number, then up to chunk stream bytes"""
    out = []
    for k, i in enumerate(range(0, len(data), chunk)):
        flags = 1 if (k == 0 and new_stream) else 0
        out.append(b"MV" + struct.pack(">HI", flags, (first_seq + k) & 0xFFFFFFFF) + data[i:i + chunk])
    return out


def parse_stats(pl):
    """the board's 'M' 'S' answer -> dict (size = (width, height) of the last sequence header)"""
    assert pl[:2] == b"MS" and len(pl) == 2 + 4 * len(STATS), pl[:8]
    v = dict(zip(STATS, struct.unpack(">%dI" % len(STATS), pl[2:])))
    v["size"] = ((v["size"] >> 16) & 0x1FF, v["size"] & 0xFF)
    return v


class Flow:
    """How much may be sent now. The board's FIFO holds fifo_used entries; datagrams sent but not
    yet seen by the board (sent - seen_bytes) are still on the way and will need room too."""

    def __init__(self):
        self.sent = 0                 # stream bytes sent (datagram payloads minus headers)
        self.st = None

    def update(self, st):
        self.st = st

    def room(self):
        if self.st is None:
            return 0
        on_way = self.sent - self.st["seen_bytes"]
        return FIFO - MARGIN - self.st["fifo_used"] - on_way

    def sent_one(self, dgram):
        self.sent += len(dgram) - 8


def convert(path):
    """any video -> an MPEG-1 elementary stream the board can play (<= 320x240, 2 B pictures)"""
    out = os.path.join(tempfile.mkdtemp(), "video.m1v")
    subprocess.run(["ffmpeg", "-v", "error", "-i", path, "-an",
                    "-vf", "scale=w=320:h=240:force_original_aspect_ratio=decrease:force_divisible_by=2",
                    "-c:v", "mpeg1video", "-b:v", "1000k", "-bf", "2", "-g", "15", "-r", "30",
                    "-f", "mpeg1video", out], check=True)
    return out


class Board:
    def __init__(self, ip):
        self.ip = ip
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("", 0))

    def query(self, timeout=0.2, tries=10):
        for _ in range(tries):
            self.s.sendto(b"Q", (self.ip, CPORT))
            self.s.settimeout(timeout)
            try:
                while True:
                    pl, _ = self.s.recvfrom(2048)
                    if pl[:2] == b"MS":
                        return parse_stats(pl)
            except socket.timeout:
                continue
        raise SystemExit("no answer from the board at %s" % self.ip)

    def play(self, data, seq, verbose=True):
        flow = Flow()
        flow.update(self.query())
        dg = datagrams(data, first_seq=seq)
        k = 0
        last = time.monotonic()
        while k < len(dg):
            if flow.room() >= len(dg[k]) - 8:
                self.s.sendto(dg[k], (self.ip, PORT))
                flow.sent_one(dg[k])
                k += 1
                continue
            time.sleep(0.004)
            st = self.query()
            flow.update(st)
            if verbose and time.monotonic() - last > 1.0:
                last = time.monotonic()
                print("%5.1f%%  pictures %d shown %d  errors %d concealed %d  lost %d dropped %d" % (
                    100.0 * k / len(dg), st["pictures"], st["shown"], st["errors"], st["concealed"],
                    st["datagrams_lost"], st["datagrams_dropped"]))
        self.s.sendto(b"E", (self.ip, CPORT))
        return seq + len(dg)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", nargs="?")
    ap.add_argument("--ip", default="192.168.7.10")
    ap.add_argument("--convert", action="store_true", help="convert with ffmpeg first")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--stats", action="store_true")
    a = ap.parse_args()
    b = Board(a.ip)
    if a.stats or not a.file:
        for k, v in b.query().items():
            print("%-18s %s" % (k, v))
        return
    path = convert(a.file) if a.convert else a.file
    data = open(path, "rb").read()
    if data[:4] != b"\x00\x00\x01\xb3":
        sys.exit("%s doesn't start with an MPEG-1 sequence header (try --convert)" % path)
    w, h = (data[4] << 4) | (data[5] >> 4), ((data[5] & 15) << 8) | data[6]
    if w > 320 or h > 240:
        sys.exit("%dx%d is bigger than the board's 320x240 (try --convert)" % (w, h))
    seq = 0
    while True:
        seq = b.play(data, seq)
        if not a.loop:
            break
    time.sleep(1.0)
    st = b.query()
    print("done: pictures %d shown %d errors %d concealed %d lost %d dropped %d" % (
        st["pictures"], st["shown"], st["errors"], st["concealed"], st["datagrams_lost"], st["datagrams_dropped"]))


if __name__ == "__main__":
    main()
