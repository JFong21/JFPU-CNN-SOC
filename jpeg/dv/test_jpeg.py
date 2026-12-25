"""Block tests of the JPEG encoder (jpeg/rtl/jpeg_enc.sv), byte exact against jpeg/model.

  python3 -m pytest -q jpeg/dv/test_jpeg.py          (make -C jpeg test)

dv/tb/jpeg_enc_tb.sv drives the encoder from a command file written here and logs every byte
and frame info it puts out; the checks are here: each frame's scan equals jpeg_model.encode()
byte for byte, and Pillow (libjpeg) decodes it. JPEG_VCOV=1 builds with line/toggle coverage.
"""
import io
import os
import random
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
import jpeg_model as M      # noqa: E402

BUILD = os.path.join(HERE, "build")
RTL = ([os.path.join(REPO, "netstack", "rtl", "net_pkg.sv")] +
       [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "jpeg.f")) if l.strip()])
VCOV = os.environ.get("JPEG_VCOV") == "1"
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")


def build(top, srcs, params, tag):
    name = "%s_%s%s" % (top, tag, "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-TIMESCALEMOD", "-Wno-INITIALDLY", "--top-module", top, "--Mdir", obj, "-o", "V" + top]
           + ["-G%s=%d" % kv for kv in params.items()] + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def run_enc(cmds, name, max_w=640, max_h=480, pxgap=1, stall=0, idle=30000):
    tb = os.path.join(HERE, "tb", "jpeg_enc_tb.sv")
    exe = build("jpeg_enc_tb", RTL + [tb], {"MAX_W": max_w, "MAX_H": max_h, "PXGAP": pxgap,
                                            "STALL_PCT": stall, "IDLE": idle},
                "w%d_h%d_g%d_s%d" % (max_w, max_h, pxgap, stall))
    os.makedirs(BUILD, exist_ok=True)
    fin, fout = os.path.join(BUILD, name + ".cmd"), os.path.join(BUILD, name + ".out")
    with open(fin, "w") as f:
        f.write("\n".join(cmds) + "\n")
    args = [exe, "+in=" + fin, "+out=" + fout]
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    subprocess.run(args, check=True, stdout=subprocess.DEVNULL, cwd=BUILD)
    return parse_out(fout)


def parse_out(path):
    frames, infos, cur, counters = [], [], bytearray(), None
    for line in open(path):
        t = line.split()
        if t[0] == "I":
            infos.append(tuple(int(v) for v in t[1:]))
        elif t[0] == "B":
            cur.append(int(t[1], 16))
            if len(t) > 2:
                frames.append(bytes(cur))
                cur = bytearray()
        elif t[0] == "N":
            counters = tuple(int(v) for v in t[1:])
    assert not cur, "bytes after the last frame's end"
    return frames, infos, counters


def frame_cmds(img, q, gap_lines=0, line_gap=0, cfg=True):
    h, w = img.shape
    out = ["C %d %d %d" % (w // 16, h // 16, q)] if cfg else []
    for y in range(h):
        for x in range(w):
            flags = (1 if (x == 0 and y == 0) else 0) | (2 if x == 0 else 0)
            out.append("P %04x %d" % (img[y, x], flags))
        if line_gap:
            out.append("G %d" % line_gap)
    if gap_lines:
        out.append("G %d" % gap_lines)
    return out


def decode(scan, w, h, q):
    from PIL import Image
    return np.asarray(Image.open(io.BytesIO(M.jfif(scan, w, h, q))).convert("RGB"))


def check_frame(scan, img, q):
    h, w = img.shape
    ref = M.encode(img, q)
    if scan != ref:
        n = next((i for i in range(min(len(scan), len(ref))) if scan[i] != ref[i]), min(len(scan), len(ref)))
        raise AssertionError("scan differs from the model at byte %d of %d (rtl %d bytes)" % (n, len(ref), len(scan)))
    dec = decode(scan, w, h, q)
    assert M.psnr(M.luma(dec), M.luma(M.to_rgb888(img))) > 20


def test_one_small_frame():
    img = M.test_image(64, 48, "mix")
    frames, infos, cnt = run_enc(frame_cmds(img, 50), "small")
    assert len(frames) == 1 and cnt == (1, 0, 0)
    assert infos[0][1:] == (50, 4, 3)
    check_frame(frames[0], img, 50)


@pytest.mark.parametrize("w,h,kind,q,stall", [
    (320, 240, "mix", 75, 0),
    (320, 240, "noise", 90, 30),
    (160, 128, "noise", 99, 0),
    (32, 16, "flat", 1, 0),
    (32, 16, "mix", 2, 0),
    (32, 16, "mix", 3, 0),
    (48, 32, "mix", 10, 60),
    (640, 480, "bars", 50, 10),
])
def test_frame_exact(w, h, kind, q, stall):
    """One frame, each bit exact with the model and decodable; output stalled at random."""
    img = M.test_image(w, h, kind, seed=w + q)
    frames, infos, cnt = run_enc(frame_cmds(img, q), "f_%d_%d_%s_%d" % (w, h, kind, q), stall=stall,
                                 pxgap=1 if kind != "noise" else 3)
    assert cnt == (1, 0, 0) and len(frames) == 1
    assert infos[0][1:] == (q, w // 16, h // 16)
    check_frame(frames[0], img, q)


def test_frames_and_q_changes():
    """Back-to-back frames of different sizes and qualities (each table built ahead or on
    demand, the DC predictions start over each frame), time stamps rising."""
    seq = [(64, 48, "mix", 50), (64, 48, "bars", 50), (96, 32, "mix", 20), (96, 32, "noise", 85),
           (64, 48, "mix", 50), (32, 32, "mix", 99)]
    cmds, imgs = [], []
    for i, (w, h, kind, q) in enumerate(seq):
        img = M.test_image(w, h, kind, seed=i)
        imgs.append((img, q))
        cmds += frame_cmds(img, q, gap_lines=200 if i % 2 else 0)
    frames, infos, cnt = run_enc(cmds, "seq", pxgap=3)
    assert cnt == (len(seq), 0, 0) and len(frames) == len(seq)
    for (img, q), f, inf in zip(imgs, frames, infos):
        assert inf[1:] == (q, img.shape[1] // 16, img.shape[0] // 16)
        check_frame(f, img, q)
    assert all(a[0] < b[0] for a, b in zip(infos, infos[1:]))


def test_cfg_change_mid_frame():
    """A setting changed during a frame applies from the next frame's start."""
    a, b = M.test_image(64, 32, "mix", seed=3), M.test_image(64, 32, "mix", seed=4)
    ca = frame_cmds(a, 40)
    # (the first G lets Q40's table get built; the second lets frame a drain, else b is skipped)
    cmds = ca[:1] + ["G 6000"] + ca[1:500] + ["C 2 1 70"] + ca[500:] + ["G 15000"] + frame_cmds(b, 70, cfg=False)
    frames, infos, cnt = run_enc(cmds, "midcfg", pxgap=2)
    assert len(frames) == 2 and infos[0][1:] == (40, 4, 2) and infos[1][1:] == (70, 2, 1)
    check_frame(frames[0], a, 40)
    check_frame(frames[1], b[:16, :32], 70)


def test_ragged_input():
    """Pixels before the first frame start, lines longer than the frame (dropped), extra lines
    after its last (dropped), idle gaps inside lines: still exact."""
    img = M.test_image(48, 32, "mix", seed=9)
    rng = random.Random(1)
    cmds = ["C 3 2 60"] + ["P %04x 2" % rng.randrange(65536) for _ in range(50)]
    for y in range(32):
        for x in range(48):
            cmds.append("P %04x %d" % (img[y, x], (1 if x == 0 and y == 0 else 0) | (2 if x == 0 else 0)))
            if rng.random() < 0.05:
                cmds.append("G %d" % rng.randrange(1, 40))
        cmds += ["P %04x 0" % rng.randrange(65536) for _ in range(rng.randrange(0, 9))]
    for y in range(5):                                     # lines past the frame
        cmds += ["P %04x %d" % (rng.randrange(65536), 2 if x == 0 else 0) for x in range(48)]
    frames, infos, cnt = run_enc(cmds, "ragged", pxgap=1)
    assert cnt == (1, 0, 0) and len(frames) == 1
    check_frame(frames[0], img, 60)


def test_short_line_ends_strip():
    """A strip's line 15 shorter than the frame: the strip is queued when the next line starts
    (the missing pixels are whatever the slot held), and the frame still completes."""
    img = M.test_image(32, 32, "mix", seed=2)
    cmds = frame_cmds(img, 50)
    # drop the last 4 pixels of line 15 (the "C" line comes first)
    drop = set(range(1 + 15 * 32 + 28, 1 + 15 * 32 + 32))
    cmds = [c for i, c in enumerate(cmds) if i not in drop]
    frames, infos, cnt = run_enc(cmds, "shortline", pxgap=1)
    assert cnt == (1, 0, 0) and len(frames) == 1
    dec = decode(frames[0], 32, 32, 50)
    assert M.psnr(M.luma(dec[16:]), M.luma(M.to_rgb888(img[16:]))) > 25


def test_overrun_and_short_frames():
    """Pixels faster than the encoder (one a clock, ~1.5 clocks a pixel needed) with the output
    stalled: frames that fall behind are finished from stale strips, frames that can't start are
    skipped, a frame cut short by the next start is finished stale. Every frame that comes out
    decodes and has the right size; the counters add up."""
    imgs = [M.test_image(320, 64, "noise", seed=s) for s in range(4)]
    cmds = []
    for i, img in enumerate(imgs):
        c = frame_cmds(img, 90)
        if i == 2:
            c = c[:len(c) // 2]                            # cut short: the next frame starts early
        cmds += c
    frames, infos, cnt = run_enc(cmds, "overrun", pxgap=0, stall=50)
    taken, skipped, stale = cnt
    assert taken + skipped == 4 and stale >= 1 and len(frames) == taken
    for f, inf in zip(frames, infos):
        assert inf[2:] == (20, 4)
        assert decode(f, 320, 64, 90).shape == (64, 320, 3)


def test_skip_when_queue_full():
    """With the output stopped, strips can't drain: later frames are skipped whole, and once it
    runs again every taken frame is complete."""
    img = M.test_image(32, 16, "noise", seed=7)
    cmds = []
    for _ in range(8):
        cmds += frame_cmds(img, 95, gap_lines=5)
    frames, infos, cnt = run_enc(cmds, "skip", pxgap=0, stall=97)
    taken, skipped, stale = cnt
    assert skipped >= 1 and taken + skipped == 8 and len(frames) == taken
    for f in frames:
        assert decode(f, 32, 16, 95).shape == (16, 32, 3)


def test_frame_info_backs_up():
    """The packetizer stops taking frame info (as when its FIFO is full): the info FIFO fills to
    its 8 entries, the reader waits before starting a frame, the strips back up and later frames
    are skipped; once it takes info again every frame taken comes out whole, its info in order."""
    imgs = [M.test_image(16, 16, "noise", seed=60 + i) for i in range(14)]
    cmds = ["H 1"]
    for img in imgs:
        cmds += frame_cmds(img, 70, gap_lines=3000)
    cmds += ["G 20000", "H 0"]
    frames, infos, cnt = run_enc(cmds, "info_full", pxgap=0)
    taken, skipped, stale = cnt
    assert taken >= 8 and skipped >= 1 and stale == 0 and taken + skipped == len(imgs)
    assert len(frames) == taken and len(infos) == taken
    order = [M.encode(img, 70) for img in imgs]
    idx = [order.index(f) for f in frames]       # each a picture that went in, in order
    assert idx == sorted(set(idx))


def test_last_byte_stuffed():
    """A scan whose padded last byte is 0xFF: the stuffed 0x00 after it is the frame's last
    byte (found by searching the model: this picture at Q99 ends ff 00)."""
    img = M.test_image(16, 16, "noise", seed=53)
    assert M.encode(img, 99).endswith(b"\xff\x00")
    frames, infos, cnt = run_enc(frame_cmds(img, 99), "stuffed_end", pxgap=3)
    assert len(frames) == 1
    check_frame(frames[0], img, 99)


def test_dc_clamp_and_colour_clamp():
    """Black at Q99 (quantizer 1): the DC is -1024, which rounds to 1024 and is held to 1023 as
    in the model; pure blue and red push Cb and Cr to 256, held to 255."""
    img = np.zeros((32, 32), np.uint16)
    img[:, 16:] = 0x001F                                   # blue
    img[16:, :16] = 0xF800                                 # red
    frames, infos, cnt = run_enc(frame_cmds(img, 99), "clamps", pxgap=1)
    check_frame(frames[0], img, 99)


def test_short_last_line_of_frame():
    """The frame's last line is short: its strip is queued when a line past the frame starts,
    and the frame completes."""
    img = M.test_image(32, 32, "mix", seed=8)
    cmds = frame_cmds(img, 50)
    cmds = cmds[:1 + 31 * 32 + 20]                        # line 31 has 20 of its 32 pixels
    cmds += ["P %04x %d" % (0x1234, 2 if x == 0 else 0) for x in range(32)]   # a line past the frame
    frames, infos, cnt = run_enc(cmds, "shortlast", pxgap=1)
    assert cnt == (1, 0, 0) and len(frames) == 1
    dec = decode(frames[0], 32, 32, 50)
    assert M.psnr(M.luma(dec[:16]), M.luma(M.to_rgb888(img[:16]))) > 25


def test_short_line_then_overrun():
    """A short line 15 when the next strip's slot is still busy: the strip and the rest of the
    frame are finished stale (one queue entry), and the frame still decodes."""
    img = M.test_image(640, 64, "noise", seed=11)
    cmds = frame_cmds(img, 90)
    k = 1 + 15 * 640 + 600                                  # line 15 short by 20 pixels (slot 1 free)
    cmds = cmds[:k] + cmds[k + 20:]
    k2 = 1 + 31 * 640 + 580                                 # and line 31 (slot 0 still encoding)
    cmds = cmds[:k2] + cmds[k2 + 40:]
    frames, infos, cnt = run_enc(cmds, "shortover", pxgap=0, stall=90)
    assert cnt[0] == 1 and cnt[2] == 1 and len(frames) == 1
    dec = decode(frames[0], 640, 64, 90)
    ref = decode(M.encode(img, 90), 640, 64, 90)
    # the first strip went out whole, the rest of the frame is stale
    assert M.psnr(M.luma(dec[:14]), M.luma(ref[:14])) > 40     # (rows 14, 15: chroma upsampling)
