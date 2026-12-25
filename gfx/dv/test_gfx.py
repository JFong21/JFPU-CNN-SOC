"""RTL tests for the 3D graphics unit, bit exact against gfx/model/gfxmodel.py.

  python3 -m pytest -q gfx/dv/test_gfx.py          (make -C gfx test)

Simulator: Verilator (--binary --timing). dv/tb/gfx_tb.sv runs gfx_unit with the DDR2 bridge
and the MIG model from a command file written here; the checks are here: every framebuffer word
in DDR2, the unit's counters, and whole VGA frames grabbed off the pins, against the model.
GFX_VCOV=1 builds with line/toggle coverage (build/cov/*.dat).
"""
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
import gfxmodel as M      # noqa: E402
sys.path.insert(0, HERE)

BUILD = os.path.join(HERE, "build")
RTL = [os.path.join(ROOT, l.strip()) for l in open(os.path.join(ROOT, "rtl", "gfx.f")) if l.strip()]
DDR = [os.path.join(REPO, "rtl", "ddr", f) for f in ("async_fifo.sv", "ddr_bridge.sv", "mig_ui_model.sv")]
VCOV = os.environ.get("GFX_VCOV") == "1"
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")

FB0, FB1 = 0x00000, 0x40000            # DDR2 byte addresses of the two framebuffers
FB_WORDS = M.W * M.H * 2 // 16

# register offsets
CTRL, CONFIG, FB_BASE, SCAN_BASE, BG, TRIS, FRAMES, DROPPED = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x1C
PIX_IN, PIX_WR, R_CYCLES, S_CYCLES, UNDERFLOW, PUSH = 0x20, 0x24, 0x28, 0x2C, 0x30, 0x40
ST_BUSY, ST_SETUP, ST_SWAP, ST_OVF, ST_ROOM = 1, 2, 4, 8, 16


def build(stall=0, mem_aw=16):
    name = "gfx_s%d%s%s" % (stall, "_m%d" % mem_aw if mem_aw != 16 else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "Vgfx_tb")
    srcs = RTL + DDR + [os.path.join(HERE, "tb", "gfx_tb.sv")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=Vgfx_tb -DVTOP_H=Vgfx_tb.h",
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-TIMESCALEMOD", "--top-module", "gfx_tb", "--Mdir", obj, "-o", "Vgfx_tb",
           "-GSTALL_PCT=%d" % stall, "-GMEM_AW=%d" % mem_aw] + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


class Cmds:
    def __init__(self):
        self.lines = []

    def w(self, a, d, sel=0xF):
        self.lines.append("W %x %x %x" % (a, d & 0xFFFFFFFF, sel))

    def poll(self, a, m, v):
        self.lines.append("P %x %x %x" % (a, m, v))

    def log(self, a):
        self.lines.append("L %x" % a)

    def frames(self, n):
        self.lines.append("F %d" % n)

    def wait(self, n):
        self.lines.append("C %d" % n)

    def dump(self, word, n):
        self.lines.append("D %x %d" % (word, n))

    def push_tris(self, words):
        for i in range(0, len(words), 9):
            self.poll(CTRL, ST_ROOM, ST_ROOM)
            for w in words[i:i + 9]:
                self.w(PUSH, w)

    def render(self):
        self.w(CTRL, 1)
        self.poll(CTRL, ST_BUSY, 0)
        for r in (TRIS, DROPPED, PIX_IN, PIX_WR, R_CYCLES, S_CYCLES):
            self.log(r)


def run(name, cmds, stall=0, mem_aw=16):
    exe = build(stall, mem_aw)
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        os.remove(os.path.join(out, f))
    cmds.lines.append("Q")
    cf = os.path.join(out, "cmd.txt")
    open(cf, "w").write("\n".join(cmds.lines) + "\n")
    args = [exe, "+cmd=" + cf, "+out=" + out]
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    subprocess.run(args, check=True, cwd=out, stdout=subprocess.DEVNULL)
    log = {}
    sync_err = None
    for l in open(os.path.join(out, "log.txt")):
        p = l.split()
        if p[0] == "L":
            log.setdefault(int(p[1], 16), []).append(int(p[2], 16))
        elif p[0] == "SYNC_ERR":
            sync_err = int(p[1])
    assert sync_err == 0, "VGA sync/blanking errors: %d" % sync_err
    return out, log


def read_frame(path):
    rows = [l.strip() for l in open(path) if l.strip()]
    assert len(rows) == 480
    a = np.array([[int(r[i:i + 3], 16) for i in range(0, 1920, 3)] for r in rows], np.int32)
    f = np.empty((480, 640, 3), np.uint8)
    f[..., 0], f[..., 1], f[..., 2] = a >> 8, (a >> 4) & 15, a & 15
    return f


def read_ddr(path):
    return [int(l, 16) for l in open(path) if l.strip()]


def fb_from_ddr(words):
    fb = np.zeros(M.W * M.H, np.uint16)
    for i, w in enumerate(words):
        for k in range(8):
            fb[8 * i + k] = (w >> (16 * k)) & 0xFFFF
    return fb.reshape(M.H, M.W)


def diff_report(got, exp):
    bad = np.argwhere(got != exp)
    if len(bad) == 0:
        return ""
    y, x = bad[0][:2]
    return "%d pixels differ, first at (x %d, y %d): got %s want %s" % (
        len(bad), x, y, got[y, x], exp[y, x])


# ---- random triangles ----------------------------------------------------------------------------
def rand_tri(rng, kind):
    if kind == "small":
        cx, cy = rng.randint(-200, 5300), rng.randint(-200, 4000)
        pts = [(cx + rng.randint(-120, 120), cy + rng.randint(-120, 120)) for _ in range(3)]
    elif kind == "big":
        pts = [(rng.randint(-3000, 8000), rng.randint(-3000, 7000)) for _ in range(3)]
    elif kind == "sliver":
        x0, y0 = rng.randint(0, 5000), rng.randint(0, 3800)
        dx, dy = rng.randint(-3000, 3000), rng.randint(-3000, 3000)
        pts = [(x0, y0), (x0 + dx, y0 + dy), (x0 + dx + rng.randint(-6, 6), y0 + dy + rng.randint(-6, 6))]
    elif kind == "guard":           # some vertex near or past the guard band
        pts = [(rng.randint(-16500, 16500), rng.randint(-16500, 16500)) for _ in range(3)]
    else:                           # axis-aligned edges, exactly on pixel centres (fill rule)
        x0, y0 = 16 * rng.randint(0, 300) + 8, 16 * rng.randint(0, 220) + 8
        w, h = 16 * rng.randint(1, 20), 16 * rng.randint(1, 20)
        pts = [(x0, y0), (x0 + w, y0), (x0, y0 + h)]
        rng.shuffle(pts)
    words = []
    for x, y in pts:
        x = max(-32768, min(32767, x))
        y = max(-32768, min(32767, y))
        words += M.pack_vertex(x, y, rng.randint(0, 0xFFFE),
                               (rng.randint(0, 255), rng.randint(0, 255), rng.randint(0, 255)))
    return words


def rand_scene(rng, n):
    kinds = ["small"] * 5 + ["big"] * 2 + ["sliver", "guard", "axis"]
    words = []
    for _ in range(n):
        words += rand_tri(rng, rng.choice(kinds))
    return words


def check_render(name, words, cull=True, bg=0x0841, stall=0, frames=1, fb=FB0, mem_aw=16, settle=0):
    c = Cmds()
    c.w(CONFIG, (2 if frames else 0) | (1 if cull else 0))
    c.w(FB_BASE, fb)
    c.w(BG, bg)
    c.w(CTRL, 2)
    c.push_tris(words)
    c.render()
    if frames:
        c.w(SCAN_BASE, fb)
        c.poll(CTRL, ST_SWAP, 0)
        c.frames(frames)
    if settle:
        c.wait(settle)
    c.dump(fb // 16, FB_WORDS)
    out, log = run(name, c, stall, mem_aw)

    counts = {}
    tris = M.setup_all(words, cull, counts=counts)
    stats = {"pix_in": 0, "pix_wr": 0}
    efb, _ = M.render(tris, bg, stats)
    got = fb_from_ddr(read_ddr(os.path.join(out, "ddr.txt")))
    assert not diff_report(got, efb), diff_report(got, efb)
    assert log[TRIS][-1] == len(tris)
    assert log[DROPPED][-1] == len(words) // 9 - counts.get(M.OK, 0)
    assert log[PIX_IN][-1] == stats["pix_in"]
    assert log[PIX_WR][-1] == stats["pix_wr"]
    if frames:
        exp = M.scanout(efb)
        for k in range(frames):
            f = read_frame(os.path.join(out, "frame%d.txt" % k))
            assert not diff_report(f, exp), "frame %d: %s" % (k, diff_report(f, exp))
    return log, efb


def test_one_triangle():
    words = M.pack_vertex(800, 600, 1000, (255, 0, 0)) + M.pack_vertex(4000, 1200, 30000, (0, 255, 0)) \
        + M.pack_vertex(1600, 3400, 60000, (0, 0, 255))
    log, _ = check_render("one", words)
    assert log[PIX_IN][-1] > 10000


def test_random_cull():
    check_render("rand_cull", rand_scene(random.Random(1), 60), cull=True)


def test_random_both_sides():
    check_render("rand_nocull", rand_scene(random.Random(2), 60), cull=False, frames=0)


def test_random_ddr_stalls():
    """The MIG model refuses commands 30% of the time: the tile writer and the scanout share
    the port and must both get through, the frame still exact."""
    check_render("rand_stall", rand_scene(random.Random(3), 40), stall=30, frames=2)


def test_long_ddr_stalls():
    """The MIG model refuses 90% of commands: DDR2 takes tile words slower than the tile writer
    makes them, so its queue fills and the writer waits for room (the go/qcnt throttle); the
    framebuffer is still exact. BUSY drops once the last word is in the bridge's command FIFO,
    not yet in DDR2 (anything that reads it later goes through the same strictly ordered path),
    so the memory model is read a few thousand clocks later."""
    check_render("long_stall", rand_scene(random.Random(12), 25), stall=90, frames=0, settle=5000)


def test_render_with_part_pushed_triangle():
    """RENDER with a part-pushed triangle in the FIFO: the render draws every whole triangle and
    finishes (it used to wait for an empty FIFO for ever, with CLEAR ignored as busy); the
    leftover words don't count as SETUP work, and CLEAR drops them."""
    rng = random.Random(11)
    words = rand_scene(rng, 12)
    c = Cmds()
    c.w(FB_BASE, FB1)
    c.w(BG, 0x0841)
    c.w(CTRL, 2)
    c.push_tris(words)
    for w in words[:4]:                 # 4 words of a 13th triangle
        c.w(PUSH, w)
    c.render()
    c.log(CTRL)
    c.w(CTRL, 2)
    c.log(CTRL)
    c.dump(FB1 // 16, FB_WORDS)
    out, log = run("part_pushed", c)
    tris = M.setup_all(words)
    assert log[TRIS][-1] == len(tris)
    st0, st1 = log[CTRL]
    assert not st0 & (ST_BUSY | ST_SETUP), hex(st0)
    assert not st1 & (ST_BUSY | ST_SETUP), hex(st1)
    efb, _ = M.render(tris, 0x0841)
    got = fb_from_ddr(read_ddr(os.path.join(out, "ddr.txt")))
    assert not diff_report(got, efb), diff_report(got, efb)


def test_empty_list():
    """No triangles: every tile is background, and the counters say so."""
    log, _ = check_render("empty", [], bg=0xF81F, frames=1)
    assert log[PIX_IN][-1] == 0 and log[TRIS][-1] == 0


def test_shared_edges():
    """A jittered grid of 2x8x8 triangles, all at one depth: with the top-left rule every pixel
    centre in the square is inside exactly one triangle (PIX_IN = the area, PIX_WR = PIX_IN)."""
    rng = random.Random(4)
    n = 8
    pts = {}
    for i in range(n + 1):
        for j in range(n + 1):
            jx = rng.randint(-60, 60) if 0 < i < n else 0
            jy = rng.randint(-60, 60) if 0 < j < n else 0
            pts[i, j] = (40 * 16 + i * 288 + jx, 20 * 16 + j * 256 + jy)
    words = []
    for i in range(n):
        for j in range(n):
            a, b, c, d = pts[i, j], pts[i + 1, j], pts[i + 1, j + 1], pts[i, j + 1]
            for tri in ((a, b, c), (a, c, d)):
                for x, y in tri:
                    words += M.pack_vertex(x, y, 5000, (rng.randint(0, 255), 128, 64))
    log, _ = check_render("mesh", words, cull=False, frames=0)
    area = (n * 288 // 16) * (n * 256 // 16)
    assert log[PIX_IN][-1] == area and log[PIX_WR][-1] == area


def test_list_full():
    """600 tiny triangles into a 512-entry list: the first 512 that draw are kept, OVERFLOW set."""
    rng = random.Random(5)
    words = []
    for _ in range(600):
        x, y = rng.randint(0, 5000), rng.randint(0, 3700)
        words += M.pack_vertex(x, y, 100, (9, 9, 9)) + M.pack_vertex(x + 40, y, 100, (9, 9, 9)) \
            + M.pack_vertex(x, y + 40, 100, (9, 9, 9))
    c = Cmds()
    c.w(FB_BASE, FB1)
    c.w(CTRL, 2)
    c.push_tris(words)
    c.poll(CTRL, ST_SETUP, 0)
    c.log(CTRL)
    c.log(TRIS)
    c.render()
    c.w(CTRL, 2)
    c.log(CTRL)
    c.log(TRIS)
    c.dump(FB1 // 16, FB_WORDS)
    out, log = run("full", c)
    counts = {}
    tris = M.setup_all(words, True, counts=counts)
    assert log[TRIS][0] == 512 and log[CTRL][0] & ST_OVF
    assert log[TRIS][-1] == 0 and not log[CTRL][-1] & ST_OVF
    efb, _ = M.render(tris, 0)
    got = fb_from_ddr(read_ddr(os.path.join(out, "ddr.txt")))
    assert not diff_report(got, efb), diff_report(got, efb)


def test_double_buffer():
    """Render A into FB0, show it; render B into FB1 while A is on screen; swap: the frames on
    the pins are A then B, never a mix."""
    rng = random.Random(6)
    wa, wb = rand_scene(rng, 30), rand_scene(rng, 30)
    c = Cmds()
    c.w(CONFIG, 3)
    c.w(FB_BASE, FB0)
    c.w(CTRL, 2)
    c.push_tris(wa)
    c.render()
    c.w(SCAN_BASE, FB0)
    c.poll(CTRL, ST_SWAP, 0)
    c.w(FB_BASE, FB1)
    c.w(CTRL, 2)
    c.push_tris(wb)
    c.render()
    c.frames(1)
    c.w(SCAN_BASE, FB1)
    c.poll(CTRL, ST_SWAP, 0)
    c.frames(1)
    c.log(UNDERFLOW)
    c.log(FRAMES)
    out, log = run("dbuf", c)
    ea = M.scanout(M.render(M.setup_all(wa), 0)[0])
    eb = M.scanout(M.render(M.setup_all(wb), 0)[0])
    fa = read_frame(os.path.join(out, "frame0.txt"))
    fb = read_frame(os.path.join(out, "frame1.txt"))
    assert not diff_report(fa, ea), diff_report(fa, ea)
    assert not diff_report(fb, eb), diff_report(fb, eb)
    assert log[UNDERFLOW][-1] == 0


def test_registers():
    """Every register reads back what was written; a CONFIG write without byte lane 0 changes
    nothing; unmapped offsets read 0."""
    c = Cmds()
    c.w(CONFIG, 0)
    c.w(CONFIG, 3, sel=0xE)             # byte 0 not selected: ignored
    c.w(FB_BASE, 0x07FE0000)
    c.w(SCAN_BASE, 0x0123ABC0)
    c.w(BG, 0x5A5AA5A5)
    for a in (CONFIG, FB_BASE, SCAN_BASE, BG, 0x34, 0x38, 0x3C, 0x44, 0xFFC):
        c.log(a)
    c.w(CONFIG, 1)
    c.log(CONFIG)
    _, log = run("regs", c)
    assert log[CONFIG] == [0, 1]
    assert log[FB_BASE] == [0x07FE0000] and log[SCAN_BASE] == [0x0123ABC0] and log[BG] == [0xA5A5]
    for a in (0x34, 0x38, 0x3C, 0x44, 0xFFC):
        assert log[a] == [0], hex(a)


def test_push_overflow_and_clear():
    """Pushes while the raster runs pile up in the 64-word FIFO; the 65th is lost and OVERFLOW
    set. CTRL writes are ignored while busy. CLEAR afterwards empties the list and the FIFO,
    including a part-pushed triangle, so the next scene draws exactly."""
    rng = random.Random(7)
    wa = rand_scene(rng, 40)
    junk = rand_scene(rng, 8)[:72]
    wb = rand_scene(rng, 20)
    c = Cmds()
    c.w(FB_BASE, FB1)
    c.w(CTRL, 2)
    c.push_tris(wa)
    c.poll(CTRL, ST_SETUP, 0)
    c.w(CTRL, 1)                        # render
    for w in junk:                      # setup is held while the raster runs: these pile up
        c.w(PUSH, w)
    c.w(CTRL, 3)                        # ignored: busy
    c.log(CTRL)
    c.poll(CTRL, ST_BUSY, 0)
    c.log(TRIS)
    c.log(CTRL)
    c.w(CTRL, 2)                        # clear: flushes the leftover words
    c.log(CTRL)
    c.log(TRIS)
    for w in wb[:4]:                    # a part-pushed triangle, then clear again
        c.w(PUSH, w)
    c.w(CTRL, 2)
    c.w(BG, 0x1234)
    c.push_tris(wb)
    c.render()
    c.dump(FB1 // 16, FB_WORDS)
    out, log = run("push_ovf", c)
    na = len(M.setup_all(wa))
    st0, st1, st2 = log[CTRL]
    assert st0 & ST_BUSY and st0 & ST_OVF, hex(st0)
    assert st1 & ST_OVF and st1 & ST_SETUP, hex(st1)     # setup now chewing on the junk
    assert not st2 & (ST_OVF | ST_SETUP | ST_BUSY), hex(st2)
    assert log[TRIS][0] >= na and log[TRIS][1] == 0       # junk triangles may have joined
    tris = M.setup_all(wb)
    assert log[TRIS][-1] == len(tris)
    efb, _ = M.render(tris, 0x1234)
    got = fb_from_ddr(read_ddr(os.path.join(out, "ddr.txt")))
    assert not diff_report(got, efb), diff_report(got, efb)


def test_high_address():
    """Framebuffer and scanout near the top of the 128 MB DDR2 (every address bit toggles)."""
    check_render("high", rand_scene(random.Random(8), 20), fb=0x07FBFFF0, mem_aw=23)


def test_extreme_triangles():
    """The setup's corners: a triangle filling the whole guard band (doubled area near 2^30, the
    divider's widest remainder) and slivers 1/16 pixel high across the screen with the full depth
    and colour range; a needle whose gradients wrap modulo 2^40; behind them, ordinary triangles."""
    g = 16383
    words = M.pack_vertex(-g, -g, 60000, (10, 200, 30)) + M.pack_vertex(-g, g, 60000, (200, 10, 30)) \
        + M.pack_vertex(g, -g, 2000, (30, 30, 250))
    for k in range(6):
        y = 400 + 500 * k + 8
        words += M.pack_vertex(-g, y, 0, (255, 255, 255)) + M.pack_vertex(g, y + 1, 65534, (0, 0, 0)) \
            + M.pack_vertex(g, y, 65534, (0, 255, 0))
    # a needle corner to corner with doubled area 1 (1/256 pixel^2): gradients near 2^51
    words += M.pack_vertex(-g, -g, 0, (0, 0, 0)) + M.pack_vertex(g, g - 1, 0, (0, 0, 0)) \
        + M.pack_vertex(-g + 1, -g + 1, 65534, (255, 255, 255))
    words += rand_scene(random.Random(9), 10)
    check_render("extreme", words, cull=False, frames=0)


def test_scan_underflow():
    """The MIG model refuses every command: no scanout row ever arrives. Every later row request
    finds the fetcher still busy and counts an underflow; the sync timing carries on (checked by
    the monitor); the picture is not checked."""
    c = Cmds()
    c.w(SCAN_BASE, FB0)
    c.w(CONFIG, 3)
    c.frames(1)
    c.log(UNDERFLOW)
    c.log(FRAMES)
    _, log = run("underflow", c, stall=100)
    assert log[UNDERFLOW][-1] >= 100 and log[FRAMES][-1] >= 1


def test_board_top():
    """fw/gfx.c on board/nexys_a7_gfx_top.sv (Xilinx primitives and the MIG stubbed): the VGA
    frames off the board's own pins (timed from VGA_VS) are the model's, pixel for pixel."""
    import gfx_soc_test as S
    core = os.path.join(REPO, "ip", "riscv-core")
    fw = os.path.join(REPO, "fw", "hex", "gfx.hex")
    soc = [os.path.join(REPO, l.strip()) for l in open(os.path.join(REPO, "rtl", "soc.f")) if l.strip()]
    srcs = soc + [os.path.join(REPO, "dv", "tb", "xilinx_stubs.sv"),
                  os.path.join(REPO, "board", "nexys_a7_gfx_top.sv"),
                  os.path.join(HERE, "tb", "gfx_board_tb.sv")]
    obj = os.path.join(BUILD, "obj_board")
    exe = os.path.join(obj, "Vgfx_board_tb")
    deps = srcs + [fw]
    if not (os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps)):
        os.makedirs(obj, exist_ok=True)
        subprocess.run(["verilator", "--binary", "--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal",
                        "-Wno-lint", "-Wno-style", "-Wno-TIMESCALEMOD", "-Wno-MULTIDRIVEN",
                        "--top-module", "gfx_board_tb", "--Mdir", obj, "-o", "Vgfx_board_tb",
                        "+define+MMCM_UNLOCK=gfx_board_tb.mmcm_unlock", '+define+FW_HEX="%s"' % fw,
                        "-I" + os.path.join(REPO, "beamformer", "rtl"), "-I" + os.path.join(REPO, "spectro", "rtl"),
                        "-I" + os.path.join(REPO, "kws", "rtl"), "-CFLAGS", "-I" + os.path.join(core, "tb"),
                        "-F", os.path.join(core, "rv32i_core.f")] + srcs,
                       check=True, stdout=subprocess.DEVNULL)
    out = os.path.join(BUILD, "board")
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        os.remove(os.path.join(out, f))
    n = 2
    r = subprocess.run([exe, "+out=" + out, "+frames=%d" % n], cwd=out, capture_output=True, text=True)
    assert "SCRATCH 1" in r.stdout, r.stdout[-2000:]
    exp, _ = S.model_frames(n, out)
    S.check_frames(out, exp)
