"""Shared pieces of the mpeg/ tests: Verilator builds, test streams, ffmpeg / libmpeg2 reference
decodes, comparisons."""
import os
import shutil
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
STREAMS = os.path.join(BUILD, "streams")
sys.path.insert(0, os.path.join(ROOT, "model"))
import mp_model as M      # noqa: E402

RTL = os.path.join(ROOT, "rtl")
TB = os.path.join(HERE, "tb")
VCOV = bool(os.environ.get("MP_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
FB_BYTES = 320 * 240 * 3 // 2
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]


def core_srcs():
    """the decoder core's files (mpeg.f without the network side)"""
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "mpeg.f"))
            if l.strip() and l.strip() != "mp_udp.sv"]


def build(top, srcs, params=None, tag=""):
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    deps = srcs + [os.path.join(RTL, "mp_vlc.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-TIMESCALEMOD", "--timescale", "1ns/1ps",
           "--x-initial", "unique", "--x-assign", "unique",
           "-I" + RTL, "--top-module", top, "--Mdir", obj, "-o", "V" + top]
           + ["-G%s=%d" % kv for kv in params.items()] + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def core_exe():
    return build("mp_core_tb", core_srcs() + [os.path.join(TB, "mp_core_tb.sv")])


def run(exe, name, args, timeout=3600):
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    extra = []
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        extra.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    subprocess.run([exe] + args + extra + ["+verilator+rand+reset+2"], check=True, cwd=d, timeout=timeout,
                   stdout=open(os.path.join(d, "sim.log"), "w"), stderr=subprocess.STDOUT)
    return d


# ---- streams -----------------------------------------------------------------------------------
def ffmpeg(*args):
    subprocess.run(["ffmpeg", "-v", "error", "-y"] + list(args), check=True)


def encode(name, src, opts, frames=20, size="320x240", rate=30):
    """A test stream from one of ffmpeg's generated sources (lavfi), encoded by ffmpeg's MPEG-1
    encoder with opts. Cached in build/streams."""
    os.makedirs(STREAMS, exist_ok=True)
    path = os.path.join(STREAMS, name + ".m1v")
    if not os.path.exists(path):
        ffmpeg("-f", "lavfi", "-i", "%s=size=%s:rate=%d" % (src, size, rate) if "=" not in src.split(",")[0]
               else src, "-frames:v", str(frames), "-c:v", "mpeg1video", *opts, path)
    return path


def ffmpeg_decode(path, idct="simple"):
    """ffmpeg's decode (C code only: -cpuflags 0), display order, cropped yuv420p frames."""
    out = path + "." + idct + ".yuv"
    if not os.path.exists(out) or os.path.getmtime(out) < os.path.getmtime(path):
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-threads", "1", "-cpuflags", "0", "-idct", idct, "-i", path,
                        "-fps_mode", "passthrough", "-f", "rawvideo", "-pix_fmt", "yuv420p", out], check=True)
    return np.fromfile(out, np.uint8)


def libmpeg2_decode(path, w, h):
    """libmpeg2's decode (mpeg2dec -c: C code, its own IDCT), as (Y, Cb, Cr) per frame."""
    d = path + ".l2"
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(d)
    subprocess.run(["mpeg2dec", "-c", "-o", "pgm", os.path.abspath(path)], cwd=d, check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    frames = []
    k = 0
    while os.path.exists(os.path.join(d, "%d.pgm" % k)):
        raw = open(os.path.join(d, "%d.pgm" % k), "rb").read()
        # P5\n<w> <h>\n255\n then (h * 3 / 2) rows of w: Y, then Cb | Cr side by side
        parts = raw.split(b"\n", 3)
        pw, ph = (int(x) for x in parts[1].split())
        img = np.frombuffer(parts[3], np.uint8).reshape(ph, pw)
        cw, ch = (w + 1) // 2, (h + 1) // 2
        hy = ph * 2 // 3
        frames.append((img[:h, :w], img[hy:hy + ch, :cw], img[hy:hy + ch, pw // 2:pw // 2 + cw]))
        k += 1
    return frames


def frames_of(raw, w, h):
    cw, ch = (w + 1) // 2, (h + 1) // 2
    fs = w * h + 2 * cw * ch
    out = []
    for k in range(len(raw) // fs):
        f = raw[k * fs:(k + 1) * fs]
        out.append((f[:w * h].reshape(h, w), f[w * h:w * h + cw * ch].reshape(ch, cw),
                    f[w * h + cw * ch:].reshape(ch, cw)))
    return out


def write_entries(path, items):
    """items: list of bytes / M.GAP -> the testbench's input file."""
    out = bytearray()
    for it in items:
        if it is M.GAP:
            out += b"\x01\x00"
        else:
            a = np.frombuffer(bytes(it), np.uint8)
            e = np.zeros(2 * len(a), np.uint8)
            e[1::2] = a
            out += e.tobytes()
    open(path, "wb").write(bytes(out))


class CoreRun:
    """The core testbench's results: pictures in decode order, events, counters."""

    def __init__(self, d, prefix="out"):
        self.done = []        # (picture no, buffer, clock)
        self.push = []
        self.show = []
        self.cnt = None
        self.timeout = False
        for line in open(os.path.join(d, prefix + ".log")):
            p = line.split()
            if p[0] == "D":
                self.done.append((int(p[1]), int(p[2]), int(p[3])))
            elif p[0] == "P":
                self.push.append(int(p[1]))
            elif p[0] == "S":
                self.show.append(int(p[1]))
            elif p[0] == "CNT":
                self.cnt = dict(zip(("pics", "shown", "err", "skip", "conc", "bytes", "clocks"), map(int, p[1:])))
            elif p[0] == "TIMEOUT":
                self.timeout = True
        raw = np.fromfile(os.path.join(d, prefix + ".yuv"), np.uint8)
        self.pics = {}
        for k, (no, _, _) in enumerate(self.done):
            f = raw[k * FB_BYTES:(k + 1) * FB_BYTES]
            self.pics[no] = (f[:76800].reshape(240, 320), f[76800:96000].reshape(120, 160),
                             f[96000:].reshape(120, 160))


def run_core(name, items, stall=0, tick=1000, eos=True, extra=()):
    """Run the core testbench on a list of bytes / gaps. Returns CoreRun."""
    exe = core_exe()
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    items = list(items) + (list(M.EOS) if eos else [])
    write_entries(os.path.join(d, "in.bin"), items)
    run(exe, name, ["+in=in.bin", "+out=out", "+stall=%d" % stall, "+tick=%d" % tick] + list(extra))
    return CoreRun(d)


def compare_core_model(r, dec):
    """Every picture the RTL completed equals the model's (whole 320x240 buffers' coded area),
    the display order and the counters agree. Returns a list of problems (empty = pass)."""
    bad = []
    if r.timeout:
        bad.append("timeout")
    mp = {p.id: p for p in dec.done}
    if [n for n, _, _ in r.done] != [p.id for p in dec.done]:
        bad.append("decode order %s vs model %s" % ([n for n, _, _ in r.done][:20], [p.id for p in dec.done][:20]))
    for p in dec.done:
        if p.id not in r.pics:
            continue
        cw, ch = p.mbw * 16, p.mbh * 16
        for pl, (a, b) in enumerate(zip(r.pics[p.id], p.planes())):
            s = 1 if pl == 0 else 2
            ra, mb = a[:ch // s, :cw // s], b[:ch // s, :cw // s]
            if not np.array_equal(ra, mb):
                dd = np.argwhere(ra != mb)[0]
                bad.append("picture %d (%s) plane %d differs: %d pixels, first at %s (rtl %d model %d)" % (
                    p.id, p.type, pl, int(np.count_nonzero(ra != mb)), tuple(dd), ra[tuple(dd)], mb[tuple(dd)]))
                break
    if r.push != dec.shown:
        bad.append("display order %s vs model %s" % (r.push[:20], dec.shown[:20]))
    want = dict(pics=len(dec.done), err=dec.errors, skip=dec.skipped, conc=dec.concealed)
    for k, v in want.items():
        if r.cnt[k] != v:
            bad.append("counter %s: rtl %d model %d" % (k, r.cnt[k], v))
    return bad


# ---- the test streams ------------------------------------------------------------------------
# (name, lavfi source, ffmpeg MPEG-1 encoder options, frames, size): each one leans on different
# parts of the syntax and of the decoder
INTRA_M = ",".join(str(8 + (k * 7) % 90) for k in range(64))
INTER_M = ",".join(str(16 + (k * 5) % 60) for k in range(64))
STREAM_SET = [
    ("testsrc", "testsrc2", ["-bf", "2", "-g", "12", "-q:v", "3"], 30, "320x240"),
    ("mandel", "mandelbrot", ["-bf", "3", "-g", "15", "-q:v", "2"], 20, "320x240"),
    ("scroll", "testsrc=size=176x120:rate=30,scroll=h=0.01:v=0.007", ["-bf", "1", "-b:v", "300k"], 20, "176x120"),
    ("life_rd", "life=size=320x240:mold=10:rate=30:ratio=0.1:death_color=#C83232:life_color=#00ff00",
     ["-q:v", "1", "-mbd", "rd", "-trellis", "1", "-bf", "2"], 20, "320x240"),
    ("matrices", "testsrc2=size=200x100:rate=30,rotate=a=0.05*t*30",
     ["-bf", "0", "-g", "8", "-q:v", "5", "-intra_matrix", INTRA_M, "-inter_matrix", INTER_M], 20, "200x100"),
    ("lowrate", "testsrc2=size=320x240:rate=30,scroll=h=0.02", ["-bf", "2", "-b:v", "150k", "-me_range", "64"],
     20, "320x240"),
    ("odd_size", "smptehdbars=size=232x136:rate=24", ["-bf", "2", "-g", "6", "-q:v", "8", "-slices", "4"], 12,
     "232x136"),
]


def stream_set(name):
    for n, src, opts, frames, size in STREAM_SET:
        if n == name:
            return encode(n, src, opts, frames=frames, size=size)
    raise KeyError(name)


def mpeg2enc_stream():
    """an MPEG-1 stream from a second, unrelated encoder (mjpegtools mpeg2enc -f 0), or None"""
    if not shutil.which("mpeg2enc"):
        return None
    path = os.path.join(STREAMS, "mpeg2enc.m1v")
    if not os.path.exists(path):
        os.makedirs(STREAMS, exist_ok=True)
        y4m = subprocess.run(["ffmpeg", "-v", "error", "-f", "lavfi", "-i", "testsrc2=size=320x240:rate=25",
                              "-frames:v", "30", "-pix_fmt", "yuv420p", "-f", "yuv4mpegpipe", "-"],
                             check=True, capture_output=True).stdout
        subprocess.run(["mpeg2enc", "-f", "0", "-v", "0", "-o", path], input=y4m, check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return path


def model_vs_ffmpeg(data, path=None):
    """decode with the model and with ffmpeg (C code, its "simple" integer IDCT, one thread):
    returns (model decoder, list of frame numbers that differ)"""
    if path is None:
        path = os.path.join(STREAMS, "tmp_%d.m1v" % os.getpid())
        os.makedirs(STREAMS, exist_ok=True)
        open(path, "wb").write(data)
    dec = M.decode([data])
    fr = M.display_frames(dec)
    ff = frames_of(ffmpeg_decode(path), dec.w, dec.h)
    bad = [k for k, (f, g) in enumerate(zip(fr, ff)) if not all(np.array_equal(a, c) for a, c in zip(f.crop(), g))]
    if len(fr) != len(ff):
        bad.append("count %d vs %d" % (len(fr), len(ff)))
    return dec, bad
