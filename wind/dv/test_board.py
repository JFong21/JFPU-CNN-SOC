"""The whole board top on its pins: PS/2 keyboard (drawing, erasing, brush, settings, presets,
pause, single steps, restart), switches, buttons, the 7-segment display and LEDs, and the VGA
picture grabbed off the pins. The solver's settings and mask edits are logged per step; the
model replays them from reset and must give the same display RAM, mask and picture."""
import os

import numpy as np

import wt_sim as s

m, tb = s.m, s.tb
import wt_screen as scr   # noqa: E402

W, H, N = 256, 64, 256 * 64
EXT = {"up": 0x75, "down": 0x72, "left": 0x6B, "right": 0x74, "del": 0x71, "home": 0x6C}
PLAIN = {"space": 0x29, "bksp": 0x66, "x": 0x22, "[": 0x54, "]": 0x5B, "w": 0x1D, "s": 0x1B, "a": 0x1C,
         "d": 0x23, "-": 0x4E, "=": 0x55, "p": 0x4D, "n": 0x31, "r": 0x2D, "f": 0x2B, "c": 0x21,
         "0": 0x45, "1": 0x16, "2": 0x1E, "3": 0x26, "4": 0x25, "5": 0x2E, "6": 0x36, "7": 0x3D}
SEG7 = [0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F]


def make(k):
    return (["K e0"] if k in EXT else []) + ["K %x" % EXT.get(k, PLAIN.get(k))]


def brk(k):
    return (["K e0"] if k in EXT else []) + ["K f0", "K %x" % EXT.get(k, PLAIN.get(k))]


def tap(*keys):
    L = []
    for k in keys:
        L += make(k) + brk(k)
    return L


def held(keys, clocks):
    L = []
    for k in keys:
        L += make(k)
    L.append("W %d" % clocks)
    for k in keys:
        L += brk(k)
    return L


def snap(d, name):
    return tap("p") + ["H", "F %s/%s.ppm" % (d, name)] + tap("p")


def replay(out):
    """per-step settings and mask edits from the log"""
    T, E = {}, {}
    for r in out:
        if r[0] == "T":
            k = int(r[1])
            T[k] = m.Params(ju=int(r[2], 16), om=int(r[3], 16), parab=bool(int(r[4])), reinit=bool(int(r[5])), gain=int(r[6]))
        elif r[0] == "E":
            E.setdefault(int(r[1]), []).append((int(r[2], 16), int(r[3])))
    return T, E


def check_frames(d, out):
    """every capture: picture == render of the dumped RAMs; RAMs == model replay"""
    T, E = replay(out)
    caps = [r for r in out if r[0] == "F"]
    assert caps
    D = m.zero_state(W, H)
    mask = np.zeros((H, W), dtype=bool)
    step = 0
    disp = {}
    infos = []
    for c in caps:
        f = c[1]
        hsn, lines, steps, dwc = map(int, c[2:6])
        cx, cy, br, uidx, tidx, gain, paused, parab, busy, hld = map(int, c[6:16])
        assert hsn == 513 and lines == 480
        assert paused == 1 and hld == 1 and busy == 0
        k, rem = divmod(dwc, N)
        while step <= k:                    # run the model up to step k
            for a, v in E.get(step, []):
                mask[a // W, a % W] = bool(v)
            D, disp[step] = m.step(D, mask, T[step], want_display=step >= k - 1)
            step += 1
        mk = np.array([int(l) for l in open(f + ".mask")], dtype=bool).reshape(H, W)
        # edits made while held after step k: applied to the mask already, not yet to a step
        mnow = mask.copy()
        for a, v in E.get(step, []):
            mnow[a // W, a % W] = bool(v)
        assert (mk == mnow).all(), f
        dd = s.read_display(f + ".disp", W, H).ravel()
        exp = disp[k].ravel().copy()
        if k >= 1:
            exp[rem:] = disp[k - 1].ravel()[rem:]
        assert (dd == exp).all(), "%s: display RAM differs at %s" % (f, np.argwhere(dd != exp)[:4].tolist())
        img = s.read_ppm(f) >> 4
        ref = scr.render(dd.reshape(H, W), mk, cx, cy, br, uidx, tidx, gain, paused, parab, busy)
        assert (img == ref).all(), "%s: picture differs at %s" % (f, np.argwhere((img != ref).any(axis=2))[:4].tolist())
        infos.append(dict(steps=steps, cx=cx, cy=cy, br=br, uidx=uidx, tidx=tidx, gain=gain, parab=parab, mask=mk))
    return infos


def test_keyboard_drawing():
    exe = s.board_exe()
    d = os.path.join(s.BUILD, "run_board_keys")
    os.makedirs(d, exist_ok=True)
    L = ["Q 25"] + snap(d, "f0")
    L += tap("right", "right", "right", "down", "down", "]", "space")        # cursor, brush 4, a dot
    L += held(["space", "right"], 200000)                                   # a stroke while running
    L += held(["space", "up", "left"], 120000)                              # diagonal
    L += tap("[", "[", "[") + tap("x")                                       # brush 1, erase a dot
    L += held(["del", "left"], 100000)                                      # erase a stroke
    L += ["W 400000"] + snap(d, "f1")
    L += tap("w", "w", "w", "a", "d", "d", "=", "=", "f")                  # settings
    L += ["W 600000"] + snap(d, "f2")
    L += tap("2") + ["W 300000"] + tap("p") + ["H", "F %s/f3.ppm" % d]         # airfoil preset
    L += tap("n", "n", "n") + ["W 200000", "H", "F %s/f4.ppm" % d] + tap("p")  # 3 single steps
    L += tap("home", "-", "r") + ["W 300000"] + snap(d, "f5")
    L += tap("0") + ["W 100000"] + snap(d, "f6")
    L += tap("w", "w", "3") + ["W 100000"] + snap(d, "f7")                    # plate: loads its own wind/tau
    _, out = s.run(exe, L, "board_keys")
    info = check_frames(d, out)
    # what the keys did
    assert info[0]["cx"] == W // 2 and info[0]["cy"] == H // 2 and info[0]["br"] == 3
    assert (info[0]["mask"] == tb.preset_mask(1)).all()
    assert info[1]["br"] == 1 and info[1]["mask"].sum() > tb.preset_mask(1).sum() + 50
    assert info[2]["uidx"] == m.U_DEF + 3 and info[2]["tidx"] == m.TAU_DEF + 1 and info[2]["gain"] == m.GAIN_DEF + 2
    assert info[2]["parab"] == 1
    assert (info[3]["mask"] == tb.preset_mask(2)).all()
    assert info[4]["steps"] == info[3]["steps"] + 3                    # exactly three single steps
    assert info[5]["cx"] == W // 2 and info[5]["gain"] == m.GAIN_DEF + 1
    assert not info[6]["mask"].any()
    assert (info[7]["mask"] == tb.preset_mask(3)).all()
    assert (info[7]["uidx"], info[7]["tidx"]) == tb.PRESET_SET[3] != (info[6]["uidx"] + 2, info[6]["tidx"])
    T, _ = replay(out)
    rein = sorted(k for k, p in T.items() if p.reinit)
    assert rein[0] == 0 and len(rein) == 5                             # reset, preset 2, R, preset 0, preset 3


def digits(bcd4):
    return [SEG7[(bcd4 >> (4 * i)) & 15] for i in (3, 2, 1, 0)]


def test_switches_buttons_display():
    exe = s.board_exe()
    d = os.path.join(s.BUILD, "run_board_sw")
    os.makedirs(d, exist_ok=True)
    L = ["Q 5", "G", "S 1", "B 3 400", "B 3 400", "B 2 400", "W 50000", "G"]        # parabolic, wind +2 -1
    L += ["S 3", "H", "F %s/g0.ppm" % d]                                             # SW1 pause
    L += ["S 1", "B 0 400", "W 300000", "S 3", "H", "F %s/g1.ppm" % d]               # next preset (2)
    L += ["S 1", "B 1 400", "B 1 400", "B 4 400", "W 300000", "S 3", "H", "F %s/g2.ppm" % d]  # preset 0, restart
    _, out = s.run(exe, L, "board_sw")
    info = check_frames(d, out)
    g = [r for r in out if r[0] == "G"]
    for row, ui in ((g[0], m.U_DEF), (g[1], m.U_DEF + 1)):
        exp = digits(tb.m.bcd(round(m.U_TAB[ui] * 1000))) + digits(m.bcd(round(m.TAU_TAB[m.TAU_DEF] * 1000)))
        assert [int(v, 16) for v in row[1:9]] == exp
        assert int(row[9], 16) == 0x88
    assert info[0]["parab"] == 1 and info[0]["uidx"] == m.U_DEF + 1
    assert (info[1]["mask"] == tb.preset_mask(2)).all()
    assert info[1]["uidx"] == tb.PRESET_SET[2][0]                     # the preset reloads its wind (was +1)
    assert (info[2]["mask"] == tb.preset_mask(0)).all()
    led = int([r for r in out if r[0] == "L"][0][1], 16)
    assert led & 7 == 3 and (led >> 3) & 1 == 1 and (led >> 4) & 1 == 1 and (led >> 6) & 1 == 0


def test_75_and_50mhz_clock():
    for hz in (75_000_000, 50_000_000):
        exe = s.board_exe(hz)
        d = os.path.join(s.BUILD, "run_board_%d" % (hz // 1_000_000))
        os.makedirs(d, exist_ok=True)
        L = ["Q 8"] + snap(d, "c0") + tap("down", "down", "]", "space") + ["W 100000"] + snap(d, "c1")
        _, out = s.run(exe, L, "board_%d" % (hz // 1_000_000))
        check_frames(d, out)
