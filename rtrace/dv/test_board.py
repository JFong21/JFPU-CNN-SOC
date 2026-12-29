"""Whole-board tests: nexys_a7_rt_top in Verilator with only its pins driven.

    python3 -m pytest -q rtrace/dv/test_board.py        (make -C rtrace board)

A PS/2 keyboard model types on the keyboard pins, the buttons and switches are driven, and the
VGA pins are captured into pictures. Each captured picture must be the model's frame for the
camera, animation time and switches of the frame on the screen (read from the hierarchy at
its setup), every 2x2 block one colour; the camera's path must be rt_model.update_camera
applied to the keys and vsync counts the board saw, starting from the start position.
"""
import numpy as np

import rt_sim as S

m = S.m
SC = {"w": ["1D"], "s": ["1B"], "a": ["1C"], "d": ["23"], "q": ["15"], "e": ["24"], "r": ["2D"], "f": ["2B"],
      "up": ["E0", "75"], "down": ["E0", "72"], "left": ["E0", "6B"], "right": ["E0", "74"],
      "pgup": ["E0", "7D"], "pgdn": ["E0", "7A"], "home": ["E0", "6C"], "x": ["22"]}
ACT = {"w": "fwd", "up": "fwd", "s": "back", "down": "back", "a": "left", "d": "right", "q": "yl", "left": "yl",
       "e": "yr", "right": "yr", "pgup": "pu", "pgdn": "pd", "r": "up", "f": "down", "home": "home"}
DIG = {0x3F: "0", 0x06: "1", 0x5B: "2", 0x4F: "3", 0x66: "4", 0x6D: "5", 0x7D: "6", 0x07: "7", 0x7F: "8", 0x6F: "9", 0x00: " "}


def press(L, k):
    L += ["K " + c for c in SC[k]]


def release(L, k):
    c = SC[k]
    L += ["K " + x for x in c[:-1]] + ["K F0", "K " + c[-1]]


def check(d, out):
    """Every captured frame against the model; the camera path against update_camera."""
    U = [o for o in out if o[0] == "U"]
    cam = m.Camera()
    for u in U:
        keys = {k: bool(int(u[1], 16) >> i & 1) for i, k in enumerate(S.KEYS)}
        cam = m.update_camera(cam, keys, int(u[2]))
        assert [int(v) for v in u[4:9]] == cam.pos + [cam.yaw, cam.pitch], u
    n = 0
    for o in out:
        if o[0] != "F":
            continue
        assert o[2] == "513" and o[3] == "480", o
        img = S.vga_to_frame(S.read_ppm("%s/%s" % (d, o[1])))
        assert img is not None, "%s: a 2x2 block has two colours" % o[1]
        x, y, z, yaw, pitch, ph, mb, sh = map(int, o[4:])
        ref = m.render(m.default_scene(ph), m.Camera((x, y, z), yaw, pitch), max_bounce=mb, shadows=bool(sh))
        bad = (img != ref).any(-1)
        assert not bad.any(), "%s: %d pixels differ" % (o[1], bad.sum())
        n += 1
    return U, n


def test_keyboard_flight():
    """Start picture; W + Left held together, then released; R and PgUp; Home; a key the
    tracer doesn't use (X) changes nothing. 5 pictures off the pins == model."""
    L = ["V 3", "F f0.ppm"]
    press(L, "w"); press(L, "left"); L += ["V 4"]; release(L, "left"); L += ["V 2"]; release(L, "w")
    L += ["V 1", "F f1.ppm"]
    press(L, "r"); press(L, "pgup"); press(L, "d"); L += ["V 5"]; release(L, "r"); release(L, "pgup"); release(L, "d")
    press(L, "x"); L += ["V 2"]; release(L, "x")
    L += ["V 1", "F f2.ppm"]
    press(L, "s"); press(L, "e"); press(L, "pgdn"); L += ["V 3"]
    release(L, "s"); release(L, "e"); release(L, "pgdn")
    L += ["V 1", "F f3.ppm"]
    press(L, "home"); L += ["V 2"]; release(L, "home")
    L += ["V 2", "F f4.ppm"]
    d, out = S.run(S.board_exe(), L, "board_keys")
    U, n = check(d, out)
    assert n == 5
    seen = set()
    for u in U:
        seen |= {k for i, k in enumerate(S.KEYS) if int(u[1], 16) >> i & 1}
    assert {"fwd", "yl", "up", "pu", "right", "back", "yr", "pd", "home"} <= seen, seen
    assert int(U[-1][4]) == m.Camera().pos[0] and int(U[-1][7]) == 0      # Home went back


def test_switches_buttons_display():
    """SW0 no reflections, SW1 no shadows, SW2 animation stops, SW3 3 bounces: pictures ==
    model with those settings. Buttons move and turn the camera, BTNC goes home. The 7-segment
    display shows the last frame's render time in ms (one decimal); LEDs show the state."""
    L = ["V 2", "S 3", "V 3", "F f0.ppm", "S 4", "V 3", "F f1.ppm", "F f2.ppm", "S 8", "V 3", "F f3.ppm", "S 0"]
    L += ["B 3 3000000", "B 1 2000000", "V 2", "F f4.ppm", "B 4 400000", "V 3", "F f5.ppm", "G"]
    d, out = S.run(S.board_exe(), L, "board_sw")
    U, n = check(d, out)
    assert n == 6
    F = {o[1]: o for o in out if o[0] == "F"}
    assert F["f0.ppm"][-2:] == ["0", "0"]                  # SW0 + SW1: no bounces, no shadows
    assert F["f1.ppm"][9] == F["f2.ppm"][9]                 # SW2: same animation time
    assert F["f3.ppm"][-2] == "3"
    assert any(int(u[1], 16) & 1 for u in U) and any(int(u[1], 16) & 16 for u in U)   # BTNU, BTNL
    assert int(F["f5.ppm"][4]) == m.Camera().pos[0] and int(F["f5.ppm"][7]) == 0      # BTNC
    G = [o for o in out if o[0] == "G"][0]
    clk = int([o for o in out if o[0] == "C"][0][1])
    digits = "".join(DIG[int(v, 16)] for v in G[1:9])
    assert int(G[9]) == 1                                   # decimal point after the ms
    ms = clk // 10_000                                     # tenths of a ms at 100 MHz
    assert digits[4:].strip() == str(ms), (digits, clk)
    assert digits[1] == "0"                                 # fps: no whole second has passed
    L_ = [o for o in out if o[0] == "L"][0]
    assert int(L_[1], 16) & 0x6 == 0b110                   # shadows on, reflections on (bit 0: busy)


def test_75mhz_clock():
    """The 75 MHz build (VGA pixel every 3 clocks): picture off the pins == model."""
    L = ["V 3", "F f0.ppm"]
    press(L, "q"); L += ["V 3"]; release(L, "q"); L += ["V 1", "F f1.ppm"]
    d, out = S.run(S.board_exe(75_000_000), L, "board_75")
    _, n = check(d, out)
    assert n == 2
