"""Tests for the handheld console (DMG-compatible) in gb/.

  python3 -m pytest -q dv/test_gb.py           (make -C gb test)

Simulator: Verilator. The benches are dv/cpu/tb_cpu.cpp (CPU alone), dv/tb/gb_tb.sv (whole
console, one clk = one T-cycle) and dv/tb/gb_board_tb.sv (the Nexys A7 top at 100 MHz with the
keyboard, UART, VGA and audio pins). The checks are here.

External test suites (all MIT licensed, fetched by scripts/fetch_tests.sh into dv/ext/, not
committed): SingleStepTests/sm83, mooneye-test-suite (built with WLA-DX), dmg-acid2. A test
whose suite is missing is skipped, not passed. The demo cartridges in demo/ are this repo's own.

Environment:
  GB_SST_LIMIT=N   SingleStepTests cases per opcode file (default 1000 = all of them)
  GB_REGEN=1       rewrite the golden pictures in dv/golden/ instead of comparing
"""
import os
import re
import subprocess

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
EXT = os.environ.get("GB_EXT", os.path.join(HERE, "ext"))
GOLD = os.path.join(HERE, "golden")
DEMO = os.path.join(ROOT, "demo")
RTL = [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "gb.f")) if l.strip()]
BOARD = [os.path.normpath(os.path.join(ROOT, "rtl", l.strip()))
         for l in open(os.path.join(ROOT, "rtl", "gb_board.f")) if l.strip()]
VFLAGS = ["--timescale", "1ns/1ps", "-O3", "-Wno-fatal", "-Wno-lint", "-Wno-style"]
SHADE = np.array([224, 160, 80, 0], np.uint8)


def _fresh(exe, srcs):
    return os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs)


def _build(name, top, srcs, extra=(), jobs=True):
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    if _fresh(exe, srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    # Verilator 5.020 can abort with "destroy locked Thread Pool" on -j 0 for the board bench
    j = ["-j", "4"] if jobs else []
    subprocess.run(["verilator", "--binary"] + VFLAGS + j + ["--top-module", top, "--Mdir", obj,
                    "-o", "V" + top] + list(extra) + srcs, check=True, stdout=subprocess.DEVNULL)
    return exe


def core_tb():
    return _build("core", "gb_tb", RTL + [os.path.join(HERE, "tb", "gb_tb.sv")])


def run_core(args, timeout=1800):
    r = subprocess.run([core_tb()] + args, capture_output=True, text=True, timeout=timeout, check=True)
    return r.stdout


def frames(path):
    return np.fromfile(path, np.uint8).reshape(-1, 144, 160)


def need(path, what):
    if not os.path.exists(path):
        pytest.skip(f"{what} missing ({path}): run scripts/fetch_tests.sh")


def demo(name):
    """Build the demo cartridges (RGBDS) if the tools are here; the built .gb files are committed."""
    gb = os.path.join(DEMO, name)
    if subprocess.run(["which", "rgbasm"], capture_output=True).returncode == 0:
        subprocess.run(["make", "-C", DEMO, "-s"], check=True, stdout=subprocess.DEVNULL)
    assert os.path.exists(gb)
    return gb


def peaks(x, rate, n=4, lo=50.0):
    """The n strongest spectral peaks above lo Hz, strongest first, ~0.1 Hz accurate."""
    x = np.asarray(x, float) - np.mean(x)
    w = np.hanning(len(x))
    f = np.abs(np.fft.rfft(x * w))
    fr = np.fft.rfftfreq(len(x), 1.0 / rate)
    f[fr < lo] = 0
    out = []
    for _ in range(n):
        i = int(np.argmax(f))
        if 0 < i < len(f) - 1:          # parabolic interpolation on log magnitude
            a, b, c = np.log(f[i - 1:i + 2] + 1e-12)
            d = 0.5 * (a - c) / (a - 2 * b + c)
        else:
            d = 0.0
        out.append((fr[i] + d * (fr[1] - fr[0]), f[i]))
        f[max(0, i - 8):i + 9] = 0
    return out


# ---------------------------------------------------------------------------------------------
# CPU alone: SingleStepTests/sm83, every bus cycle and the final state
# ---------------------------------------------------------------------------------------------
def test_cpu_singlestep():
    sst = os.path.join(EXT, "sm83", "v1")
    need(sst, "SingleStepTests/sm83")
    obj = os.path.join(BUILD, "obj_cpu")
    exe = os.path.join(obj, "Vgb_cpu")
    srcs = [os.path.join(ROOT, "rtl", "gb_cpu.sv"), os.path.join(HERE, "cpu", "tb_cpu.cpp")]
    if not _fresh(exe, srcs):
        os.makedirs(obj, exist_ok=True)
        subprocess.run(["verilator", "--cc", "--exe", "--build", "-O3", "-Wno-fatal", "-Wno-lint",
                        "-Wno-style", "-j", "4", "--top-module", "gb_cpu", "--Mdir", obj, "-o",
                        "Vgb_cpu"] + srcs, check=True, stdout=subprocess.DEVNULL)
    # 76 (HALT) and 10 (STOP) depend on the rest of the console: mooneye covers HALT
    files = sorted(os.path.join(sst, f) for f in os.listdir(sst)
                   if f.endswith(".json") and f[:2] not in ("76", "10"))
    txt = os.path.join(BUILD, "sst.txt")
    limit = os.environ.get("GB_SST_LIMIT", "1000")
    subprocess.run(["python3", os.path.join(HERE, "cpu", "sst_conv.py"), txt, limit] + files, check=True)
    out = subprocess.run([exe, txt], capture_output=True, text=True, check=True).stdout
    m = re.search(r"pass (\d+) fail (\d+)", out)
    assert m, out
    assert int(m.group(2)) == 0, out[-3000:]
    assert int(m.group(1)) >= len(files) * min(int(limit), 1000) * 0.99


# ---------------------------------------------------------------------------------------------
# mooneye-test-suite (Gekkio, MIT): the DMG tests that apply to this console
# ---------------------------------------------------------------------------------------------
MOONEYE_FAIL = {     # known, not yet fixed: the fine picture-unit timing tests and serial clock phase
    "acceptance/ppu/hblank_ly_scx_timing-GS",
    "acceptance/ppu/intr_2_mode0_timing_sprites",
    "acceptance/ppu/lcdon_timing-GS",
    "acceptance/ppu/lcdon_write_timing-GS",
    "acceptance/ppu/stat_lyc_onoff",
    "acceptance/ppu/vblank_stat_intr-GS",
    "acceptance/serial/boot_sclk_align-dmgABCmgb",
}
MOONEYE_PASS = """
add_sp_e_timing bits/mem_oam bits/reg_f bits/unused_hwio-GS boot_div-dmgABCmgb boot_hwio-dmgABCmgb
boot_regs-dmgABC call_cc_timing call_cc_timing2 call_timing call_timing2 di_timing-GS div_timing
ei_sequence ei_timing halt_ime0_ei halt_ime0_nointr_timing halt_ime1_timing halt_ime1_timing2-GS
if_ie_registers instr/daa interrupts/ie_push intr_timing jp_cc_timing jp_timing ld_hl_sp_e_timing
oam_dma/basic oam_dma/reg_read oam_dma/sources-GS oam_dma_restart oam_dma_start oam_dma_timing
pop_timing ppu/intr_1_2_timing-GS ppu/intr_2_0_timing ppu/intr_2_mode0_timing ppu/intr_2_mode3_timing
ppu/intr_2_oam_ok_timing ppu/stat_irq_blocking push_timing rapid_di_ei ret_cc_timing ret_timing
reti_intr_timing reti_timing rst_timing timer/div_write timer/rapid_toggle timer/tim00
timer/tim00_div_trigger timer/tim01 timer/tim01_div_trigger timer/tim10 timer/tim10_div_trigger
timer/tim11 timer/tim11_div_trigger timer/tima_reload timer/tima_write_reloading
timer/tma_write_reloading
""".split()
MOONEYE_EMU = (["mbc1/" + t for t in "bits_bank1 bits_bank2 bits_mode bits_ramg ram_256kb ram_64kb "
                "rom_16Mb rom_1Mb rom_2Mb rom_4Mb rom_512kb rom_8Mb".split()]
               + ["mbc5/rom_" + s for s in "16Mb 1Mb 2Mb 32Mb 4Mb 512kb 64Mb 8Mb".split()])
MOONEYE = (["acceptance/" + t for t in MOONEYE_PASS] + ["emulator-only/" + t for t in MOONEYE_EMU]
           + sorted(MOONEYE_FAIL))


@pytest.mark.parametrize("name", MOONEYE)
def test_mooneye(name):
    rom = os.path.join(EXT, "mooneye-test-suite", "build", name + ".gb")
    need(rom, "mooneye-test-suite build")
    out = run_core(["+rom=" + rom, "+mooneye", "+cycles=20000000"], timeout=600)
    ok = re.search(r"REGS .. .. 03 05 08 0d 15 22", out) is not None   # Fibonacci = pass
    if name in MOONEYE_FAIL:
        if ok:
            pytest.fail("passes now: move it out of MOONEYE_FAIL")
        pytest.xfail("known timing gap")
    assert ok, out


# ---------------------------------------------------------------------------------------------
# dmg-acid2 (Matt Currie, MIT): picture unit, pixel exact against the reference picture
# ---------------------------------------------------------------------------------------------
def test_dmg_acid2():
    rom = os.path.join(EXT, "dmg-acid2.gb")
    ref = os.path.join(EXT, "dmg-acid2", "img", "reference-dmg.png")
    need(rom, "dmg-acid2.gb")
    need(ref, "dmg-acid2 reference picture")
    from PIL import Image
    out = os.path.join(BUILD, "acid2.bin")
    run_core(["+rom=" + rom, "+frames=" + out, "+nframes=12"])
    got = frames(out)[-1]
    want = np.array(Image.open(ref).convert("L"))
    want = np.select([want == 255, want == 170, want == 85], [0, 1, 2], 3)
    assert int((got != want).sum()) == 0


# ---------------------------------------------------------------------------------------------
# the repo's own cartridges
# ---------------------------------------------------------------------------------------------
def golden(name, pic):
    from PIL import Image
    path = os.path.join(GOLD, name + ".png")
    img = SHADE[pic]
    if os.environ.get("GB_REGEN") or not os.path.exists(path):
        os.makedirs(GOLD, exist_ok=True)
        Image.fromarray(img).save(path)
        return
    want = np.array(Image.open(path).convert("L"))
    assert int((want != img).sum()) == 0, f"{name}: picture differs from {path}"


def test_catcher_play():
    """Star Catcher: title screen, Start, steer left and right; pictures pixel exact against
    dv/golden/ (made from this RTL and checked by eye), the ship moves, a star or rock falls."""
    rom = demo("catcher.gb")
    joy = os.path.join(BUILD, "catcher_joy.txt")
    os.makedirs(BUILD, exist_ok=True)
    # frame mask: start 80, left 02, right 01
    open(joy, "w").write("60 80\n64 00\n100 02\n160 01\n260 00\n300 02\n340 00\n")
    out = os.path.join(BUILD, "catcher.bin")
    log = run_core(["+rom=" + rom, "+frames=" + out, "+nframes=400", "+joy=" + joy])
    assert "LOCKED" not in log
    f = frames(out)
    golden("catcher_title", f[50])
    golden("catcher_play", f[399])
    assert (f[50] != f[120]).sum() > 500                          # title -> game
    ship = lambda p: np.nonzero(p[125] != 3)[0]                    # the ship's widest row (y 125)
    assert ship(f[150]).mean() < ship(f[110]).mean() - 8          # left
    assert ship(f[250]).mean() > ship(f[150]).mean() + 8          # right


def test_hello_serial_and_tones():
    """hello.gb: text on the serial port, then channel 1 at 439.8 Hz and channel 3 at 662.0 Hz
    (the values the period registers give); measured on the console's mono sound output."""
    rom = demo("hello.gb")
    ser = os.path.join(BUILD, "hello_ser.bin")
    aud = os.path.join(BUILD, "hello_aud.raw")
    run_core(["+rom=" + rom, "+serial=" + ser, "+audio=" + aud, "+cycles=1200000"])
    assert open(ser, "rb").read() == b"HELLO FROM THE FPGA CONSOLE\n"
    rate = 4194304 / 96
    x = np.fromfile(aud, "<i2")[int(0.3 * rate):]
    assert np.abs(x).max() > 1000
    p = sorted(f for f, _ in peaks(x, rate, 2))
    assert abs(p[0] - 439.8) < 0.5 and abs(p[1] - 662.0) < 0.5, p


# ---------------------------------------------------------------------------------------------
# the Nexys A7 board top: keyboard, UART cartridge loader, VGA, audio pin (100 MHz, ~10 min)
# ---------------------------------------------------------------------------------------------
def test_board():
    hello = demo("hello.gb")
    demo("catcher.gb")
    exe = _build("board", "gb_board_tb",
                 RTL + BOARD + [os.path.join(ROOT, "board", "nexys_a7_gb_top.sv"),
                                os.path.join(HERE, "tb", "gb_board_tb.sv")],
                 ["-I" + os.path.join(REPO, "synth", "rtl")], jobs=False)
    out = os.path.join(BUILD, "board")
    os.makedirs(out, exist_ok=True)
    subprocess.run(["cp", os.path.join(DEMO, "catcher.hex"), out], check=True)   # ROM_INIT
    r = subprocess.run([exe, "+vga=vga.bin", "+lcd=lcd.bin", "+nvga=4", "+load=" + hello,
                        "+audio=aud.raw", "+audms=60"],
                       cwd=out, capture_output=True, text=True, timeout=7200, check=True).stdout
    assert "KEY start=1" in r and "KEY start=0" in r and "KEY left=1" in r and "KEY left=0" in r, r
    assert re.search(r"RX K.*HELLO FROM THE FPGA CONSOLE\|", r), r
    leds = re.findall(r"LED ([0-9a-f]+)", r)
    assert int(leds[-1], 16) & 0xC000 == 0xC000, leds                  # LCD on, cartridge loaded
    # VGA: every captured frame is a console frame scaled 3x inside the border
    v = np.fromfile(os.path.join(out, "vga.bin"), np.uint8).reshape(-1, 480, 640)
    lcd = frames(os.path.join(out, "lcd.bin"))
    assert len(v) >= 3
    for fr in v[1:]:
        pic = fr[24:24 + 432, 80:80 + 480]
        assert (fr[:24] == 4).all() and (fr[:, :80] == 4).all()
        small = pic[::3, ::3]
        assert (np.repeat(np.repeat(small, 3, 0), 3, 1) == pic).all()
        assert any((small == l).all() for l in lcd), "VGA frame is not one of the console's frames"
    # audio pin: the pulse density, per 2048 clocks, carries both tones
    d = np.fromfile(os.path.join(out, "aud.raw"), "<u2").astype(float)
    p = sorted(f for f, _ in peaks(d, 100e6 / 2048, 2, lo=100))
    assert abs(p[0] - 439.8) < 3 and abs(p[1] - 662.0) < 3, p


# ---------------------------------------------------------------------------------------------
# the board's 4-clock multicycle constraint (constraints/nexys_a7_gb.xdc) needs every console
# register to change only when ce is high; checked here on a trace of the board top
# ---------------------------------------------------------------------------------------------
CE_SKIP = ("clk", "rst_n", "ce", "joy", "joy_s1", "mbc_type", "rom_mask", "ram_mask", "st_ld", "st_in")


def ce_check(path, top="gb_board_tb.dut"):
    """Every signal under u_gb and u_rom (registers and the logic after them) may change only at
    the clock edge where ce goes high, the edge that samples it, or the one after that (block
    RAM read registers, which take the new address one clock late). The console's inputs from
    outside (clock, reset, ce, joypad synchronizer, cartridge header) are left out. Returns the
    number of rising edges and the first violations as (time in ps, signal)."""
    scope, codes, ce_c, clk_c, rst_c = [], {}, None, None, None
    with open(path) as f:
        for line in f:
            w = line.split()
            if not w:
                continue
            if w[0] == "$scope":
                scope.append(w[2])
            elif w[0] == "$upscope":
                scope.pop()
            elif w[0] == "$var":
                code, name, s = w[3], w[4], ".".join(scope[1:])
                ce_c = code if (s == top and name == "ce") else ce_c
                clk_c = code if (s == top and name == "clk") else clk_c
                rst_c = code if (s == top + ".u_gb" and name == "rst_n") else rst_c
                if (s.startswith(top + ".u_gb") or s.startswith(top + ".u_rom")) and name not in CE_SKIP:
                    codes.setdefault(code, s[len(top) + 1:] + "." + name)
            elif w[0] == "$enddefinitions":
                break
        assert ce_c and clk_c and rst_c, "ce, clk or the console's reset not in the trace"
        for c in (ce_c, clk_c, rst_c):
            codes.pop(c, None)
        val = {ce_c: "0", clk_c: "0", rst_c: "0"}
        start = dict(val)
        hist = [False, False]               # ce as sampled by the last two rising edges
        st = {"edges": 0, "since_rst": 0}
        pend, bad, t = [], [], 0

        def step():
            if start[clk_c] == "0" and val[clk_c] == "1":
                hist[0], hist[1] = hist[1], start[ce_c] == "1"
                st["since_rst"] = st["since_rst"] + 1 if val[rst_c] == "1" else 0
                st["edges"] += 1
            # a few edges after the console's reset: the loader hands the ROM port over
            if pend and st["since_rst"] > 2 and not (hist[0] or hist[1] or val[ce_c] == "1"):
                bad.extend((t, codes[c]) for c in pend[:50 - len(bad)])

        for line in f:
            if line[0] == "#":
                step()
                pend, start, t = [], dict(val), int(line[1:])
                continue
            if line[0] in "01xz":
                v, c = line[0], line[1:].strip()
            elif line[0] in "br":
                v, c = line.split()
            else:
                continue
            if c in val:
                val[c] = v
            elif c in codes:
                pend.append(c)
        step()
    return st["edges"], bad


def test_board_ce():
    """The board top's first 30 ms (reset, the demo's start-up with the LCD off, then running)
    traced: no console signal changes away from ce. Mutants caught (made by hand while
    reviewing): the T-cycle counter, the sound channel timers or the picture unit's dot counter
    stepping every clock instead of on ce."""
    exe = _build("board_ce", "gb_board_tb",
                 [os.path.join(HERE, "tb", "gb_trace.vlt")] + RTL + BOARD
                 + [os.path.join(ROOT, "board", "nexys_a7_gb_top.sv"),
                    os.path.join(HERE, "tb", "gb_board_tb.sv")],
                 ["-I" + os.path.join(REPO, "synth", "rtl"), "--trace"], jobs=False)
    out = os.path.join(BUILD, "board_ce")
    os.makedirs(out, exist_ok=True)
    subprocess.run(["cp", os.path.join(DEMO, "catcher.hex"), out], check=True)   # ROM_INIT
    vcd = os.path.join(out, "ce.vcd")
    try:
        subprocess.run([exe, "+vcd=ce.vcd", "+vcdms=30"], cwd=out, capture_output=True,
                       timeout=1800, check=True)
        edges, bad = ce_check(vcd)
    finally:
        if os.path.exists(vcd):
            os.remove(vcd)                  # ~250 MB
    assert edges >= 2_900_000, edges
    assert not bad, bad
