"""The whole board top (nexys_a7_rl_top) in simulation on its pins: keys in as PS/2 frames, the
UART lines and VGA frames out. The learning-curve lines must be the model's, seed for seed, after
a power-up, a new seed (R) and the same seed again (T)."""
import os
import re

import rldv as D

M = D.M
UP, BRK = "E0", "F0"


def exe():
    srcs = [os.path.join(D.RTL, l.strip()) for l in open(os.path.join(D.RTL, "board.f")) if l.strip()]
    return D.build("rl_board_tb", srcs + [os.path.join(D.ROOT, "board", "nexys_a7_rl_top.sv"),
                                          os.path.join(D.TB, "rl_board_tb.sv")])


def run_board(name, stim):
    d = os.path.join(D.BUILD, name)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "board.stim"), "w") as f:
        f.write("\n".join(stim) + "\n")
    D.run(exe(), name, [], timeout=3600)
    U, S, F = [], [], []
    for line in open(os.path.join(d, "board.log")):
        if line.startswith("U "):
            U.append(line[2:].strip())
        elif line.startswith("S "):
            S.append(dict(kv.split("=") for kv in line[2:].split()))
        elif line.startswith("F "):
            F.append(os.path.join(d, line[2:].strip()))
    return U, S, F


def key(*codes):
    return "K %d %s" % (len(codes), " ".join(codes))


def model_points(seed, n):
    ag = M.Agent(M.Cfg(), seed, True)
    while len(ag.points) < n:
        ag.decide()
    return ["P %04X %08X %02X %02X" % (seed, 2048 * (i + 1), e, r) for i, (e, r) in enumerate(ag.points)]


def read_vga(path):
    rows = []
    for line in open(path):
        s = line.split()[1]
        rows.append([int(s[3 * x:3 * x + 3], 16) for x in range(640)])
    assert len(rows) == 480
    return rows


def test_learning_curve_over_uart():
    U, S, _ = run_board("uart", [
        key("2E"),                      # 5: full speed
        "U 2", "S",
        key("2D"),                      # R: a new seed
        "U 3", "S",
        key("2C"),                      # T: the same seed again
        "U 4", "S", "E"])
    assert U[:2] == model_points(1, 2)
    assert U[2] == model_points(2, 1)[0]
    assert U[3] == U[2]                 # the same seed learns the same way, bit for bit
    assert S[1]["seed"] == "2" and S[2]["seed"] == "2"


def test_keys_and_screen():
    frame = 840_000                   # clocks a VGA frame
    U, S, F = run_board("keys", [
        "S",                            # 0
        "W %d" % (5 * frame),
        "S",                            # 1
        key(UP, "6B"),                  # left arrow down: you take the paddle
        "W %d" % (3 * frame),
        "S",                            # 2
        key(UP, BRK, "6B"),             # left arrow up
        "W %d" % frame,
        "S",                            # 3
        "F",                            # a frame with your paddle
        key("33"),                      # H: hand it back
        "S",                            # 4
        key("29"),                      # Space: pause training
        "S",                            # 5
        "W %d" % (2 * frame),
        "S",                            # 6
        key("16"),                      # 1: one decision a frame (and running again)
        "W 10000", "S",                 # 7
        "W %d" % (3 * frame),
        "S",                            # 8
        key("2A"),                      # V: show the training game
        "S",                            # 9
        "F", "E"])
    i = lambda k, n: int(S[n][k], 16) if k in ("dec",) else int(S[n][k])
    # learning runs from power-up at 64 decisions a frame
    assert S[1]["learning"] == "1" and S[1]["human"] == "0" and 0 < i("t", 1) <= 64 * 7
    # the arrow takes over; the paddle went left 2 pixels a frame (it starts in the middle: 80)
    assert S[2]["human"] == "1" and int(S[2]["cx"]) < int(S[1]["cx"])
    cx2, cx3 = int(S[2]["cx"]), int(S[3]["cx"])
    assert cx3 <= cx2 and (cx2 - cx3) <= 4           # released: stopped after at most 2 more steps
    assert S[4]["human"] == "0"
    # paused: no decisions
    assert S[5]["paused"] == "1" and S[5]["learning"] == "0" and i("t", 6) == i("t", 5)
    # speed 1: one decision a frame at most
    assert S[7]["speed"] == "1" and S[7]["learning"] == "1"
    assert 1 <= i("t", 8) - i("t", 7) <= 5           # 3 frames: 4 frame starts at most (+1 under way)
    assert S[9]["view"] == "1"
    # the screen: title text, the game's border, the ball, your (yellow) paddle, the Q bars
    img = read_vga(F[0])
    flat = lambda y0, y1, x0, x1: [img[y][x] for y in range(y0, y1) for x in range(x0, x1)]
    assert 0xEE2 in flat(0, 16, 0, 480)                  # title
    assert img[23][100] == 0x888 and img[264][100] == 0x888
    fld = flat(24, 264, 8, 328)
    assert 0xFFF in fld and 0xEE2 in fld                 # the ball; your paddle
    bars = flat(272, 320, 56, 297)
    assert 0x0B0 in bars or 0xB00 in bars                # Q bars (the network's view of the state)
    # decisions (< 1000 here) in 8 digits, leading zeros blank: the first 5 digit cells are empty
    # (the leftmost showed a 0: its shift of 32 wrapped to 0 in 5 bits)
    assert set(flat(336, 352, 176, 216)) == {0x000}
    assert set(flat(336, 352, 216, 240)) != {0x000}      # the last three digits: something drawn
    img2 = read_vga(F[1])                                # the training game, the network's cyan paddle
    assert 0x4CF in [img2[y][x] for y in range(24, 264) for x in range(8, 328)]
