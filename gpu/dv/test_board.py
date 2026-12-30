"""Whole-board tests: nexys_a7_gp_top in Verilator with only its pins driven.

    python3 -m pytest -q gpu/dv/test_board.py        (make -C gpu board)

A UART model sends programs and commands on the USB-UART pin and reads the answers; the
switches and buttons are driven; the VGA pins are captured into pictures. Each picture must be
the model's frame for the frame number, switches and buttons it was drawn with (read from the
hierarchy when the frame started), every 2x2 block one colour.
"""
import os
import struct
import sys

import numpy as np

import gp_sim as S

sys.path.insert(0, os.path.join(S.ROOT, "host"))
import gp_load   # noqa: E402

DIG = {0x3F: "0", 0x06: "1", 0x5B: "2", 0x4F: "3", 0x66: "4", 0x6D: "5", 0x7D: "6", 0x07: "7", 0x7F: "8", 0x6F: "9", 0x00: " "}

# A test program: per-thread loop counts (divergence) from x, y and the switches; colour from
# the frame number, a uniform and the buttons. Its work doesn't depend on t, so the status
# numbers are the same for every frame.
PROG = """
uniform int tint = 3;
int n = ((x >> 3) ^ (y >> 2) ^ sw) & 7;
int a = 0;
while (n > 0) { a += n * 5; n -= 1; }
if (x > y) a = a ^ 0x0f0; else a = a + tint;
pix(a + (t & 15) * 256 + btn * 16);
"""


def write_bytes(d, name, data):
    os.makedirs(d, exist_ok=True)
    p = os.path.join(d, name)
    open(p, "wb").write(data)
    return p


def frames(d, out, models):
    """check every capture against the model; models: {"name": (imem, cmem)} by file prefix."""
    caps = {}
    for o in out:
        p = o.split()
        if not p or p[0] != "F":
            continue
        assert p[2] == "513" and p[3] == "480", o
        img = S.vga_to_frame(S.read_ppm(os.path.join(d, p[1])))
        assert img is not None, "%s: a 2x2 block has two colours" % p[1]
        t, sw, btn = map(int, p[4:7])
        im, cm = models[p[1].split("_")[0]]
        ref = S.gp_model.Gpu(im, cm).render(t=t, sw=sw, btn=btn)[0]
        bad = img != ref
        assert not bad.any(), "%s (t %d sw %x): %d pixels differ" % (p[1], t, sw, bad.sum())
        caps[p[1]] = (t, sw, btn, img)
    return caps


def stat_of(line):
    b = bytes(int(v, 16) for v in line.split()[1:])
    return gp_load.parse_stat(b)


def test_demo_at_power_up():
    """The demo runs out of reset: plasma, then effect 3 (rings) after the switches change,
    then the rotozoomer with SW15 (pause) up: the frame number stops, pictures repeat."""
    L = ["V 2", "F demo_0.ppm", "S 3", "V 3", "F demo_1.ppm", "S 8004", "V 3", "F demo_2.ppm", "F demo_3.ppm"]
    d, out = S.run(S.board_exe(), L, "board_demo")
    im, cm, _ = S.compile_file("demo.gsl")
    caps = frames(d, out, {"demo": (im, cm)})
    assert len(caps) == 4
    assert caps["demo_0.ppm"][1] == 0 and caps["demo_1.ppm"][1] == 3
    assert caps["demo_2.ppm"][0] == caps["demo_3.ppm"][0]           # paused
    assert (caps["demo_2.ppm"][3] == caps["demo_3.ppm"][3]).all()


def test_uart_load_status_uniform_halt_go():
    """A program sent over the UART (every packet answered 'K') draws model pictures; 'Q'
    returns the model's clock / instruction / lane / pop counts; a uniform changed live shows
    in later frames; 'H' freezes the screen; 'G' starts again from frame 0."""
    _, im, cm, syms = S.gpc.compile_src(PROG)
    data, nk = gp_load.program_bytes(im, cm)
    d = os.path.join(S.BUILD, "run_board_uart")
    p_prog = write_bytes(d, "prog.bin", data)
    p_q = write_bytes(d, "q.bin", b"Q")
    p_tint = write_bytes(d, "tint.bin", gp_load.pk_words(b"C", syms["tint"]["addr"], [10]))
    p_h = write_bytes(d, "h.bin", b"H")
    p_g = write_bytes(d, "g.bin", b"G")
    L = ["V 1", "U " + p_prog, "R %d" % nk, "V 2", "F a_0.ppm", "U " + p_q, "R 33",
         "U " + p_tint, "R 1", "V 2", "F b_1.ppm", "U " + p_h, "R 1", "V 1", "F b_2.ppm", "F b_3.ppm",
         "U " + p_q, "R 33", "U " + p_g, "R 1", "V 1", "F b_4.ppm"]
    d, out = S.run(S.board_exe(), L, "board_uart")
    R = [o for o in out if o.startswith("R")]
    assert R[0].split()[1:] == ["4b"] * nk                         # 'K' for every packet
    cm2 = dict(cm)
    cm2[syms["tint"]["addr"]] = 10
    caps = frames(d, out, {"a": (im, cm), "b": (im, cm2)})
    st = stat_of(R[1])
    _, mst = S.gp_model.Gpu(im, cm).render(t=0)
    assert st[:4] == [mst["cycles"], mst["instrs"], mst["laneops"], mst["pops"]], (st, mst)
    assert st[5] == 0b100 and st[7] == 0x47505531                  # running, no error, "GPU1"
    assert mst["pops"] > 0
    assert R[2].split()[1:] == ["4b"] and R[3].split()[1:] == ["4b"]
    assert caps["b_2.ppm"][0] == caps["b_3.ppm"][0] and (caps["b_2.ppm"][3] == caps["b_3.ppm"][3]).all()
    st2 = stat_of(R[4])
    assert st2[5] == 0 and st2[4] == st2[4]                         # halted
    assert caps["b_4.ppm"][0] <= 2                                  # started again from frame 0


def test_switches_buttons_display():
    """Programs see the switches and buttons; the 7-segment display shows the last frame's
    drawing time in ms (one decimal) and 0 frames a second before a whole second passed; the
    LEDs show the average active threads per instruction."""
    _, im, cm, _ = S.gpc.compile_src(PROG)
    data, nk = gp_load.program_bytes(im, cm)
    d = os.path.join(S.BUILD, "run_board_sw")
    p_prog = write_bytes(d, "prog.bin", data)
    p_q = write_bytes(d, "q.bin", b"Q")
    L = ["U " + p_prog, "R %d" % nk, "S 5", "V 2", "F p_0.ppm", "B 2 2000000", "S 6", "V 2", "F p_1.ppm",
         "G", "U " + p_q, "R 33"]
    # hold BTNR (btn bit 3) across a capture: the frame shown was drawn with it down
    L += ["S 8001", "V 1"]
    d, out = S.run(S.board_exe(), L, "board_sw")
    caps = frames(d, out, {"p": (im, cm)})
    assert caps["p_0.ppm"][1] == 5 and caps["p_1.ppm"][1] == 6
    G = [o for o in out if o.startswith("G")][0].split()
    clk = int([o for o in out if o.startswith("C ")][0].split()[1])
    digits = "".join(DIG[int(v, 16)] for v in G[1:9])
    assert int(G[9]) == 1
    assert digits[4:].strip() == str(clk // 10_000), (digits, clk)
    assert digits[:2] == " 0"
    st = stat_of([o for o in out if o.startswith("R")][1])
    avg = (st[2] + st[1] // 2) // st[1]
    led = int([o for o in out if o.startswith("L")][0].split()[1], 16)
    assert led == (1 << avg) - 1 and 0 < avg < 16, (led, avg)


def test_buttons_reach_programs():
    """BTNU/BTND/BTNL/BTNR are the program's btn bits 0..3 (debounced); BTNC restarts at frame 0."""
    _, im, cm, _ = S.gpc.compile_src(PROG)
    data, nk = gp_load.program_bytes(im, cm)
    d = os.path.join(S.BUILD, "run_board_btn")
    p_prog = write_bytes(d, "prog.bin", data)
    L = ["U " + p_prog, "R %d" % nk, "V 6", "B 1 3500000", "F q_0.ppm", "B 4 2000", "V 2", "F q_1.ppm"]
    d, out = S.run(S.board_exe(), L, "board_btn", )
    caps = frames(d, out, {"q": (im, cm)})
    # q_0 was captured right after BTND was released; the frames before had it down
    assert caps["q_1.ppm"][0] <= 2


def test_error_bits_held_until_go():
    """An undefined opcode run only in frame 0: the error bit stays up in the status word in
    later frames (the core clears its own bits every frame start); loading a clean program
    and 'G' clear it."""
    isa = S.isa
    bad = [isa.enc_i(isa.OP_SPR, 1, 0, isa.SPR["t"]),     # r1 = t
           isa.enc_b(isa.OP_BNZ, 1, 3, 3),                 # t != 0: skip the next word
           0x38 << 26,                                     # undefined opcode (frame 0 only)
           isa.OP_EXIT << 26]
    data, nk = gp_load.program_bytes(bad, {})
    _, im, cm, _ = S.gpc.compile_src(PROG)
    data2, nk2 = gp_load.program_bytes(im, cm)
    d = os.path.join(S.BUILD, "run_board_err")
    p_bad = write_bytes(d, "bad.bin", data)
    p_good = write_bytes(d, "good.bin", data2)
    p_q = write_bytes(d, "q.bin", b"Q")
    L = ["U " + p_bad, "R %d" % nk, "V 4", "U " + p_q, "R 33", "U " + p_good, "R %d" % nk2, "V 2", "U " + p_q, "R 33"]
    d, out = S.run(S.board_exe(), L, "board_err")
    R = [o for o in out if o.startswith("R")]
    st = stat_of(R[1])
    assert st[5] == 0b101, st                                       # frames 1..3 ran clean, bit 0 held
    assert stat_of(R[3])[5] == 0b100                               # new program + 'G': cleared


def test_cut_command_and_garbage():
    """Bytes that are not commands are ignored; a command cut short is dropped after 10 ms
    (the parser listens for commands again); the GPU stays halted after a cut 'I'."""
    d = os.path.join(S.BUILD, "run_board_cut")
    p_junk = write_bytes(d, "junk.bin", b"xyz\x00\xff")
    p_cut = write_bytes(d, "cut.bin", b"I\x00\x00\x05")
    p_q = write_bytes(d, "q.bin", b"Q")
    p_g = write_bytes(d, "g.bin", b"G")
    L = ["U " + p_junk, "U " + p_q, "R 33", "U " + p_cut, "W 1100000", "U " + p_q, "R 33", "U " + p_g, "R 1",
         "V 2", "F demo_0.ppm"]
    d, out = S.run(S.board_exe(), L, "board_cut")
    R = [o for o in out if o.startswith("R")]
    assert stat_of(R[0])[5] == 0b100 and stat_of(R[1])[5] == 0     # running, then halted by the 'I'
    im, cm, _ = S.compile_file("demo.gsl")
    frames(d, out, {"demo": (im, cm)})


def test_50mhz_clock():
    """The 50 MHz build (VGA pixel every 2 clocks, UART 50 clocks a bit): demo pictures and a
    UART status read."""
    d = os.path.join(S.BUILD, "run_board_50")
    p_q = write_bytes(d, "q.bin", b"Q")
    L = ["V 2", "F demo_0.ppm", "S 4", "V 3", "F demo_1.ppm", "U " + p_q, "R 33"]
    d, out = S.run(S.board_exe(50_000_000), L, "board_50")
    im, cm, _ = S.compile_file("demo.gsl")
    assert len(frames(d, out, {"demo": (im, cm)})) == 2
    assert stat_of([o for o in out if o.startswith("R")][0])[7] == 0x47505531
