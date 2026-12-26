"""The learning program on the learning build's board top (make learn-board-test, guide 51).

board/nexys_a7_learn_top.sv with the Xilinx primitives stubbed (dv/tb/xilinx_stubs.sv), the
firmware, weights, biases and the 130-image ROM as the Vivado build gets them (fw/hex/learn.hex,
mem/, mem/learn/images.hex). Only the board's pins: the PC's side is learn/dv/tb/learn_board_tb.sv's
UART at 1 Mbaud, the buttons and CPU_RESETN; the board's real 10 ms button debounce and real
UART divider (not the SoC model's shortened ones). Every number is checked against the Python
model of the engine (learn/model/odl_ref.py), so the board's answers are known before it gives them:
  - it answers a ping once it has worked out its 30 rehearsal digits
  - a digit of a writer MNIST never saw, one the shipped layer reads wrong: the shipped scores
  - one digit of each class of that writer taught ('T'): slots 30..39, the guesses before learning
  - 'L': steps, right and the layer checksum == the reference's training; the digit's scores now
    (read right)
  - the CPU reset button: the board forgot (the shipped scores again)
  - 'U' with the trained layer (what host/draw_digit.py saves): the trained scores again
  - BTNC forgets (the shipped scores); a digit taught after that goes into slot 30, 1 kept
  - the 7-segment display: "C", 3 images classified since the reset, 1 digit kept, the last guess;
    the LEDs: that guess one-hot, and LED12 (UART mode)
  - BTNU: the 100 ROM test images through the shipped layer, "A" and how many were right
"""
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(REPO, 'build', 'learn_board')
sys.path.insert(0, os.path.join(REPO, 'host'))
sys.path.insert(0, os.path.join(ROOT, 'model'))
sys.path.insert(0, os.path.join(ROOT, 'ml'))
import odl_ref as R  # noqa: E402
import data  # noqa: E402
import learn_export as export  # noqa: E402
from learn_digits import layer_bytes  # noqa: E402

# 7-segment patterns ({DP,G,F,E,D,C,B,A}, active low as on the pins, DP off) -> hex digit
HEX7 = [0b0111111, 0b0000110, 0b1011011, 0b1001111, 0b1100110, 0b1101101, 0b1111101, 0b0000111,
        0b1111111, 0b1101111, 0b1110111, 0b1111100, 0b0111001, 0b1011110, 0b1111001, 0b1110001]
BTNU_MS = 100                      # 100 ROM images through the network, after the button's 30 ms
SEG = {0x80 | (~v & 0x7F): d for d, v in enumerate(HEX7)}


def build():
    core = os.path.join(REPO, 'ip', 'riscv-core')
    fw = os.path.join(REPO, 'fw', 'hex', 'learn.hex')
    mem = {'WEIGHT_INIT': os.path.join(REPO, 'mem', 'weights.hex'),
           'BIAS_INIT': os.path.join(REPO, 'mem', 'bias.hex'),
           'IMAGE_INIT': os.path.join(REPO, 'mem', 'learn', 'images.hex')}
    soc = [os.path.join(REPO, l.strip()) for l in open(os.path.join(REPO, 'rtl', 'soc.f')) if l.strip()]
    srcs = soc + [os.path.join(REPO, 'dv', 'tb', 'xilinx_stubs.sv'),
                  os.path.join(REPO, 'board', 'nexys_a7_learn_top.sv'),
                  os.path.join(HERE, 'tb', 'learn_board_tb.sv')]
    obj = os.path.join(BUILD, 'obj')
    exe = os.path.join(obj, 'Vlearn_board_tb')
    deps = srcs + [fw] + list(mem.values())
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    subprocess.run(['verilator', '--binary', '--timing', '-j', '0', '-O3', '--assert', '-Wno-fatal',
                    '-Wno-lint', '-Wno-style', '-Wno-TIMESCALEMOD', '-Wno-MULTIDRIVEN',
                    '--top-module', 'learn_board_tb', '--Mdir', obj, '-o', 'Vlearn_board_tb',
                    '+define+MMCM_UNLOCK=learn_board_tb.mmcm_unlock', '+define+FW_HEX="%s"' % fw]
                   + ['+define+%s="%s"' % kv for kv in mem.items()]
                   + ['-I' + os.path.join(REPO, 'beamformer', 'rtl'), '-I' + os.path.join(REPO, 'spectro', 'rtl'),
                      '-I' + os.path.join(REPO, 'kws', 'rtl'), '-CFLAGS', '-I' + os.path.join(core, 'tb'),
                      '-F', os.path.join(core, 'rv32i_core.f')] + srcs,
                   check=True, stdout=subprocess.DEVNULL)
    return exe


def image_cmd(tag, px, label=None):
    px = np.asarray(px, dtype=np.uint8).reshape(-1)
    head = tag + (bytes([label]) if label is not None else b'')
    return head + px.tobytes() + bytes([int(px.sum()) & 0xFF])


def digits(pins_line):
    """'led s0 .. s7' -> (led, [digit or None for 0..7])"""
    f = [int(v, 16) for v in pins_line.split()]
    return f[0], [SEG.get(v) for v in f[1:]]


def test_board_learning():
    exe = build()
    d = np.load(os.path.join(HERE, 'data', 'writer.npz'))
    wimg, wlab = d['img'], d['lab'].astype(int)
    rng = np.random.default_rng(3)
    shots = [int(rng.choice(np.where(wlab == c)[0])) for c in range(10)]
    # the reference: the shipped layer, the 30 rehearsal digits + the 10 taught, 10 epochs
    h = export.hyper()
    W0, B0 = R.init_from_int8(*export.shipped_layer())
    W, B = W0.copy(), B0.copy()
    vals = [int(l, 16) for l in open(os.path.join(REPO, 'mem', 'learn', 'images.hex')) if l.strip()]
    lrom = np.frombuffer(b''.join(v.to_bytes(4, 'little') for v in vals), np.uint8).reshape(-1, 28, 28)
    RX = data.feats(lrom[100:130].astype(np.uint8) << 1)
    RY = np.array(export.header_replay_labels())
    WX = data.feats(wimg)
    right = R.train(W, B, np.concatenate([RX, WX[shots]]), np.concatenate([RY, wlab[shots]]), h, export.EPOCHS)
    # the probe: a digit of theirs (not taught) that the shipped layer gets wrong and the trained one right
    rest = [i for i in range(len(wlab)) if i not in shots]
    fixed = [i for i in rest if R.predict(W0, B0, WX[i:i + 1])[0] != wlab[i] == R.predict(W, B, WX[i:i + 1])[0]]
    assert fixed, 'no digit of this writer goes from wrong to right: pick another seed'
    probe = fixed[0]
    after_forget = next(i for i in rest if i != probe)
    rom_q, _ = export.rom_images()
    labels = [int(l, 16) for l in open(os.path.join(REPO, 'mem', 'labels.hex')) if l.strip()]
    rom_right = int((R.predict(W0, B0, data.feats(rom_q[:100].astype(np.uint8) << 1)) == np.array(labels[:100])).sum())

    script, expect = [], []          # expect: (what, reply length)
    n = 0

    def cmd(what, b, reply):
        nonlocal n
        script.append('S ' + ' '.join('%02x' % x for x in b))
        n += reply
        script.append('N %d' % n)
        expect.append((what, reply))

    cmd('ping', b'P', 5)
    cmd('probe shipped', image_cmd(b'I', wimg[probe]), 58)
    for i in shots:
        cmd('teach', image_cmd(b'T', wimg[i], int(wlab[i])), 4)
    cmd('learn', b'L\x00\x00', 17)
    cmd('probe trained', image_cmd(b'I', wimg[probe]), 58)
    script.append('R')
    cmd('ping after reset', b'P', 5)
    cmd('probe after reset', image_cmd(b'I', wimg[probe]), 58)
    cmd('upload', b'U' + layer_bytes(W, B), 5)
    cmd('probe uploaded', image_cmd(b'I', wimg[probe]), 58)
    script.append('B c')
    cmd('probe after BTNC', image_cmd(b'I', wimg[probe]), 58)
    cmd('teach after BTNC', image_cmd(b'T', wimg[after_forget], int(wlab[after_forget])), 4)
    script.append('P 2')            # one full scan of the display (1 ms) after the last change
    script.append('D')
    script.append('B u')
    script.append('P %d' % BTNU_MS)
    script.append('D')

    os.makedirs(BUILD, exist_ok=True)
    sf, out = os.path.join(BUILD, 'script.txt'), os.path.join(BUILD, 'uart.out')
    open(sf, 'w').write('\n'.join(script) + '\n')
    r = subprocess.run([exe, '+script=' + sf, '+out=' + out, '+max_ms=2000'], cwd=BUILD,
                       capture_output=True, text=True)
    assert 'learn_board_tb: done' in r.stdout, r.stdout[-3000:]
    raw = open(out, 'rb').read()
    replies = {}
    pos = 0
    for what, ln in expect:
        replies.setdefault(what, []).append(raw[pos:pos + ln])
        pos += ln
    assert pos == len(raw), (pos, len(raw))

    def scores(rep):
        assert rep[0:1] == b'R', rep[:2]
        return rep[1], list(np.frombuffer(rep[2:42], '<i4'))

    def ref(Wr, Br, i):
        acc, sc = R.forward(Wr, Br, WX[i])
        return int(np.argmax(acc)), [int(v) for v in sc]

    shipped, trained = ref(W0, B0, probe), ref(W, B, probe)
    assert shipped != trained, 'pick a probe digit whose scores change'
    assert replies['ping'][0] == b'pODL1' and replies['ping after reset'][0] == b'pODL1'
    assert scores(replies['probe shipped'][0]) == shipped
    for k, (i, rep) in enumerate(zip(shots, replies['teach'])):
        assert tuple(rep) == (ord('t'), 30 + k, ref(W0, B0, i)[0], k + 1), (k, rep)
    lrep = replies['learn'][0]
    cyc, rt, steps, ck = np.frombuffer(lrep[1:], '<u4')
    assert lrep[0:1] == b'l' and steps == 40 * export.EPOCHS and rt == right[-1], lrep
    assert ck == export.layer_cksum(W, B), (hex(ck), hex(export.layer_cksum(W, B)))
    assert scores(replies['probe trained'][0]) == trained
    assert scores(replies['probe after reset'][0]) == shipped           # the reset forgot it
    assert replies['upload'][0] == b'u' + export.layer_cksum(W, B).to_bytes(4, 'little')
    assert scores(replies['probe uploaded'][0]) == trained              # put back from the PC
    assert scores(replies['probe after BTNC'][0]) == shipped            # BTNC forgot it
    trep = replies['teach after BTNC'][0]
    assert tuple(trep[:2]) == (ord('t'), 30) and trep[3] == 1, trep
    last_pred = trep[2]

    lines = open(out + '.pins').read().split('\n')
    led, dig = digits(lines[0])
    # "C", images classified over the UART since the reset (6-4), digits kept (3-2), last guess (0):
    # the last 'I' guess (the 'T' reply's guess doesn't count: it isn't a classification)
    guess = scores(replies['probe after BTNC'][0])[0]
    assert dig[7] == 0xC and dig[6:3:-1] == [0, 0, 3] and dig[3:1:-1] == [0, 1] and dig[0] == guess, (lines[0], dig)
    assert led == (1 << guess) | 0x1000, hex(led)
    _, dig = digits(lines[1])
    assert dig[7] == 0xA and dig[6] * 100 + dig[5] * 10 + dig[4] == rom_right, (lines[1], dig, rom_right)
    print('board top: probe (a %d) read as %d, after learning %d; learned %d steps in %d cycles; '
          'reset forgot, upload restored, BTNC forgot; BTNU %d/100 (taught guess %d)'
          % (wlab[probe], shipped[0], trained[0], steps, cyc, rom_right, last_pred))
