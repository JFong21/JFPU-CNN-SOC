"""Whole-board simulation of the JPEG streamer (jpeg/board/nexys_a7_jpeg_top.sv): the netstack
UDP/IP stack, the encoder, the packetizer, the control port, the test picture and an OV7670
model, with a PC on the RMII pins.

  python3 -m pytest -q jpeg/dv/test_board.py        (make -C jpeg board, ~3 min)

What it checks: the PC subscribes with a "JS" datagram (after an ARP so the board knows its
MAC), the board streams RTP/JPEG to it; every datagram's headers are right (RTP version, type
26, sequence, marker, the 90 kHz stamp, the JPEG offset, type, Q, size), each frame's scan is
the model's encoding of the very pixels the encoder took (bit exact), libjpeg and ffmpeg decode
it, and ffmpeg's own RTP/JPEG receiver (fed the datagrams over a real UDP socket, with
host/jpeg.sdp) decodes the stream into the same pictures.
"""
import os
import socket
import subprocess
import sys
import tempfile
import time
import zlib

import numpy as np
import pytest
from scapy.all import ARP, IP, UDP, Ether, raw

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
sys.path.insert(0, HERE)
import jpeg_model as M      # noqa: E402
from test_jpeg import BUILD, build, decode      # noqa: E402

NET = [os.path.join(REPO, "netstack", "rtl", f) for f in
       ("net_pkg.sv", "rmii_rx.sv", "rmii_tx.sv", "net_rx.sv", "net_engine.sv", "net_ram.sv", "net_stack.sv")]
RTL = [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "jpeg.f")) if l.strip()]
VCOV = os.environ.get("JPEG_VCOV") == "1"
SRCS = NET + RTL + [os.path.join(ROOT, "board", "nexys_a7_jpeg_top.sv"),
                    os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                    os.path.join(REPO, "dv", "tb", "ov7670_model.sv"),
                    os.path.join(HERE, "tb", "jpeg_board_tb.sv")]

PC_MAC, PC_IP, BOARD_IP = "02:00:00:00:00:01", "192.168.7.1", "192.168.7.10"
BOARD_MAC = "02:4a:46:50:00:0a"
PORT = 5004


def fcs(frame):
    return frame + zlib.crc32(frame).to_bytes(4, "little")


def pad(frame):
    return frame + bytes(max(0, 60 - len(frame)))


def arp_req():
    return fcs(pad(raw(Ether(src=PC_MAC, dst="ff:ff:ff:ff:ff:ff") /
                       ARP(op=1, hwsrc=PC_MAC, psrc=PC_IP, pdst=BOARD_IP))))


def ctl(payload, sport=40000, dport=PORT):
    return fcs(pad(raw(Ether(src=PC_MAC, dst=BOARD_MAC) / IP(src=PC_IP, dst=BOARD_IP) /
                       UDP(sport=sport, dport=dport) / payload)))


def subscribe(q=50, src=2, port=PORT):
    return ctl(b"JS" + port.to_bytes(2, "big") + bytes([q, src]))


def run_board(name, rx, cycles, sw=0, frame_cycles=200_000, world=None, sub_timeout=None, fifo=None):
    params, tag = {"FRAME_CYCLES": frame_cycles}, "f%d" % frame_cycles
    if sub_timeout:
        params["SUB_TIMEOUT"] = sub_timeout
        tag += "_t%d" % sub_timeout
    if fifo:
        params["FIFO_DEPTH"] = fifo
        tag += "_d%d" % fifo
    os.makedirs(BUILD, exist_ok=True)
    frx, ftx, fpx = (os.path.join(BUILD, "%s.%s" % (name, e)) for e in ("rx", "tx", "px"))
    exe = build("jpeg_board_tb", SRCS, params, tag)
    with open(frx, "w") as f:
        for at, fr in rx:          # a frame, or an int: the switches from then on
            f.write("%d %s\n" % (at, "sw=%04x" % fr if isinstance(fr, int) else fr.hex()))
    args = [exe, "+rx=" + frx, "+tx=" + ftx, "+px=" + fpx, "+cycles=%d" % cycles, "+sw=%04x" % sw]
    if world:
        args.append("+WORLD=" + world)
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    subprocess.run(args, check=True, stdout=subprocess.DEVNULL, cwd=BUILD)
    frames, counters = [], None
    for line in open(ftx):
        t = line.split()
        if t[0] == "N":
            counters = [int(v) for v in t[1:]]
        else:
            b = bytes.fromhex(t[1])
            assert zlib.crc32(b[:-4]).to_bytes(4, "little") == b[-4:], "bad FCS"
            frames.append((int(t[0]), Ether(b[:-4])))
    return frames, counters, read_px(fpx)


def read_px(path):
    """The encoder's input -> list of frames (RGB565 rows); a frame starts at each sof."""
    frames, cur = [], None
    for line in open(path):
        v, fl = line.split()
        v, fl = int(v, 16), int(fl)
        if fl & 1:
            cur = []
            frames.append(cur)
        if cur is None:
            continue
        if fl & 2:
            cur.append([])
        cur[-1].append(v)
    return frames


def rtp_of(frames, dst_ip, dport):
    """The RTP datagrams in the board's frames to dst_ip:dport, with checks on their headers."""
    out = []
    for _, e in frames:
        if UDP in e and e[UDP].dport == dport and e[IP].dst == dst_ip:
            assert e[IP].src == BOARD_IP and e[UDP].sport == PORT
            out.append(bytes(e[UDP].payload))
    return out


def check_stream(pkts, px_frames, q, w, h, n_stale=0):
    """Header rules, then each complete frame bit exact against the model of its pixels. The
    first datagrams may belong to a frame begun with the settings from before the subscription
    (sent from where the stream was when it started): those are left out."""
    assert pkts, "no RTP datagrams"
    seqs = [M.parse_rtp(p)["seq"] for p in pkts]
    assert all((b - a) & 0xFFFF == 1 for a, b in zip(seqs, seqs[1:])), "sequence gap"
    k = next(i for i, p in enumerate(pkts) if M.parse_rtp(p)["off"] == 0 and M.parse_rtp(p)["q"] == q
             and M.parse_rtp(p)["w"] == w)
    pkts = pkts[k:]
    seqs = [M.parse_rtp(p)["seq"] for p in pkts]
    assert all((b - a) & 0xFFFF == 1 for a, b in zip(seqs, seqs[1:])), "sequence gap"
    ssrc = {M.parse_rtp(p)["ssrc"] for p in pkts}
    assert len(ssrc) == 1
    for p in pkts:
        d = M.parse_rtp(p)
        assert d["v"] == 2 and d["pt"] == 26 and d["type"] == 1 and d["tspec"] == 0
        assert (d["q"], d["w"], d["h"]) == (q, w, h)
        assert 1 <= len(d["data"]) <= 1400
    frames = M.depacketize(pkts)
    assert frames
    # the frames sent are the encoder's frames in order: match each to the pixels it took (a
    # frame encoded before the subscription isn't sent, so line them up by the time stamps)
    full = [np.array(f, dtype=np.uint16) for f in px_frames if len(f) == h and all(len(r) == w for r in f)]
    refs = {M.encode(img, q): img for img in full}
    # a frame finished from stale strips (the source switched under it, or the encoder fell
    # behind) isn't any input frame: those may only come first, at most n_stale of them, and
    # must still decode
    stamps, exact = [], []
    for hdr, scan in frames:
        dec = decode(scan, w, h, q)
        if scan not in refs:
            assert not exact, "a frame that isn't the model's encoding of its input"
            continue
        exact.append((hdr, scan))
        assert M.psnr(M.luma(dec), M.luma(M.to_rgb888(refs[scan]))) > 25
        stamps.append(hdr["ts"])
    assert len(frames) - len(exact) <= n_stale
    frames = exact
    assert all(b > a for a, b in zip(stamps, stamps[1:]))
    return frames, refs, pkts


def ffmpeg_rtp(pkts, w, h, n_frames):
    """Send the datagrams to ffmpeg's RTP/JPEG receiver over a UDP socket on localhost; return
    the pictures it decodes (rgb24)."""
    sdp = open(os.path.join(ROOT, "host", "jpeg.sdp")).read().replace("c=IN IP4 0.0.0.0", "c=IN IP4 127.0.0.1")
    port = 25004
    sdp = sdp.replace("m=video %d" % PORT, "m=video %d" % port)
    with tempfile.TemporaryDirectory() as d:
        open(d + "/s.sdp", "w").write(sdp)
        p = subprocess.Popen(["ffmpeg", "-v", "error", "-protocol_whitelist", "file,udp,rtp",
                              "-i", d + "/s.sdp", "-fps_mode", "passthrough", "-frames:v", str(n_frames), "-f", "rawvideo",
                              "-pix_fmt", "rgb24", d + "/out.rgb"], stdout=subprocess.DEVNULL)
        time.sleep(1.5)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for pk in pkts:
            s.sendto(pk, ("127.0.0.1", port))
            time.sleep(0.001)
        try:
            p.wait(timeout=20)
        except subprocess.TimeoutExpired:
            p.kill()
        raw_out = open(d + "/out.rgb", "rb").read() if os.path.exists(d + "/out.rgb") else b""
    n = len(raw_out) // (w * h * 3)
    return [np.frombuffer(raw_out[i * w * h * 3:(i + 1) * w * h * 3], np.uint8).reshape(h, w, 3) for i in range(n)]


def test_pattern_qvga_subscribed():
    """Subscribe (Q 60, test picture 320x240): RTP/JPEG to the PC, bit exact, and ffmpeg's RTP
    receiver shows the same pictures."""
    rx = [(2000, arp_req()), (3000, subscribe(q=60, src=2))]
    frames, cnt, px = run_board("pat_qvga", rx, cycles=1_200_000)
    # the board answered the ARP
    assert any(ARP in e and e[ARP].op == 2 and e[ARP].pdst == PC_IP for _, e in frames)
    pkts = rtp_of(frames, PC_IP, PORT)
    # (the 640x480 frame begun at reset is cut short by the switch to 320x240 and finished from
    # stale strips, which takes long enough that a frame or two after it falls behind too: in
    # this test a frame comes every 4 ms, not every 33 ms)
    got, refs, pkts = check_stream(pkts, px, 60, 320, 240, n_stale=cnt[2])
    assert len(got) >= 2
    every = M.depacketize(pkts)
    pics = ffmpeg_rtp(pkts, 320, 240, len(every))
    assert len(pics) >= len(every) - 1
    for pic, (_, scan) in zip(pics, every[len(every) - len(pics):]):
        assert M.psnr(M.luma(pic), M.luma(decode(scan, 320, 240, 60))) > 40


def test_broadcast_vga_no_subscription():
    """SW15 up: 640x480 test picture to 255.255.255.255:5004 with nobody subscribed, Q 50."""
    frames, cnt, px = run_board("bcast_vga", [], cycles=2_200_000, sw=0x8000, frame_cycles=700_000)
    pkts = []
    for _, e in frames:
        if UDP in e:
            assert e.dst == "ff:ff:ff:ff:ff:ff" and e[IP].dst == "255.255.255.255"
            pkts.append(bytes(e[UDP].payload))
    got, _, _ = check_stream(pkts, px, 50, 640, 480, n_stale=cnt[2])
    assert len(got) >= 2


def test_camera_and_stop():
    """Camera (src 3): the board set the OV7670 up over SCCB, its QVGA frames are encoded bit
    exact and look like the camera's picture; a stop ("JX") ends the stream."""
    rng = np.random.default_rng(3)
    world = M.test_image(640, 480, "mix", seed=5)
    wpath = os.path.join(BUILD, "world.hex")
    os.makedirs(BUILD, exist_ok=True)
    with open(wpath, "w") as f:
        f.write("\n".join("%04x" % v for v in world.flatten()))
    stop_at = 5_600_000
    rx = [(2000, arp_req()), (3000, subscribe(q=75, src=3)), (stop_at, ctl(b"JX"))]
    frames, cnt, px = run_board("camera", rx, cycles=6_200_000, world=wpath)
    assert cnt[1] == 0
    assert cnt[6] == 29                           # SCCB writes: the register reset and 28 settings
    pkts = rtp_of(frames, PC_IP, PORT)
    got, refs, _ = check_stream(pkts, px, 75, 320, 240, n_stale=cnt[2])
    assert len(got) >= 2
    shrunk = world[0::2, 0::2]                    # the model's QVGA is every other pixel
    for _, scan in got:
        assert M.psnr(M.luma(decode(scan, 320, 240, 75)), M.luma(M.to_rgb888(shrunk))) > 25
    # nothing after the stop (but the datagram being sent)
    late = [t for t, e in frames if UDP in e and t > stop_at + 20_000]
    assert not late
    del rng


def test_control_rules():
    """The control port's rules: datagrams that aren't "J" commands to port 5004, unknown and
    short commands do nothing; port 0 means the sender's port; q and src out of range keep the
    old values (Q 50, the switches pick the source); a subscription runs out unless renewed and
    a new one starts the stream again. The 7-segment view switches move meanwhile."""
    t_out = 400_000
    rx = [(2000, arp_req()),
          (3000, ctl(b"XS\x00\x00\x10\x02")),               # not 'J'
          (3500, ctl(b"JS\x00\x00\x10\x02", dport=5005)),   # not the control port
          (4000, ctl(b"JZ\x00\x00\x10\x02")),               # unknown command
          (4500, ctl(b"JS\x00\x00\x10")),                    # too short
          (5000, ctl(b"JS\x00\x00\x00\x00", sport=40000)),  # port 0, q 0, src 0
          (300_000, 0x2800), (500_000, 0x3000),
          (650_000, ctl(b"JS\x13\x8c\x78\x07", sport=40001)),  # port 5004, q 120, src 7
          (800_000, 0x3800)]
    frames, cnt, px = run_board("ctl_rules", rx, cycles=1_100_000, sw=0x2000, sub_timeout=t_out)
    first = rtp_of(frames, PC_IP, 40000)
    second = rtp_of(frames, PC_IP, PORT)
    # the junk changed nothing: the first stream (to the sender's port) is Q 50, 320x240
    got, _, _ = check_stream(first, px, 50, 320, 240, n_stale=cnt[2])
    assert len(got) >= 1
    # it stopped when the subscription ran out (the datagram in flight may still go)
    t_first = [t for t, e in frames if UDP in e and e[UDP].dport == 40000]
    assert max(t_first) < 5000 + t_out + 20_000
    assert not [t for t, e in frames if UDP in e and 5000 + t_out + 20_000 < t < 650_000]
    # the renewed one: to port 5004, still Q 50 and the switches' 320x240
    assert min(t for t, e in frames if UDP in e and e[UDP].dport == PORT) > 650_000
    got, _, _ = check_stream(second, px, 50, 320, 240, n_stale=cnt[2])
    assert len(got) >= 1


def test_network_slower_than_encoder():
    """A noisy camera picture at Q 95 makes more bytes than 100 Mbit/s carries in the time the
    encoder takes, and the packetizer's FIFO is cut to 2 KiB: it fills, the encoder waits on it
    (back-pressure through the packer, Huffman coder, quantizer and DCT to the strip buffer),
    the camera runs ahead and frames are skipped or finished stale, and every frame that is
    sent is still the model's encoding of its pixels."""
    world = M.test_image(640, 480, "noise", seed=9)
    wpath = os.path.join(BUILD, "world_noise.hex")
    os.makedirs(BUILD, exist_ok=True)
    with open(wpath, "w") as f:
        f.write("\n".join("%04x" % v for v in world.flatten()))
    rx = [(2000, arp_req()), (3000, subscribe(q=95, src=3))]
    frames, cnt, px = run_board("slow_net", rx, cycles=6_000_000, world=wpath, fifo=2048)
    pkts = rtp_of(frames, PC_IP, PORT)
    got, _, _ = check_stream(pkts, px, 95, 320, 240, n_stale=cnt[2])
    assert len(got) >= 1
    assert cnt[1] + cnt[2] > 0                    # the camera got ahead: skipped or stale
