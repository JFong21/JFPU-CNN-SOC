"""The board chat program on the language model's board top (make llm-board-test, guide 47).

board/nexys_a7_llm_top.sv with the Xilinx primitives and the MIG stubbed (dv/tb/xilinx_stubs.sv;
the DDR2 model starts with mem/llm/model.hex: loading it all at 1 Mbaud would take ~900 M
clocks, make llm-chat-test does that on the SoC model). Only the board's pins: the PC's side is
llm/dv/tb/llm_board_tb.sv's UART at 1 Mbaud, through the MMCM, the reset synchronizer and the
MIG's user interface (the ui_clk crossing). Checked:
  - the banner says the model is good, and 'S' gives the image's checksum
  - a 4 KiB load (the image's own first bytes) is stored and checksummed, the model still good
  - a load whose bytes stop half way ("#err timeout" after 50 ms) and one longer than the image
    ("#err len", the bytes after it thrown away, not read as commands): the board answers the
    next command, the model still good
  - the CPU reset button: DDR2 keeps the model (the banner after it says so)
  - a greedy story and a sampled one, character for character the PC reference's
  - the 7-segment display shows the characters per second the stats line means
"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
BUILD = os.path.join(REPO, 'build', 'llm_board')
sys.path.insert(0, os.path.join(REPO, 'host'))
import llm_chat  # noqa: E402
from llm_chat_test import ref_story  # noqa: E402

HEX = os.path.join(REPO, 'mem', 'llm', 'model.hex')
# 7-segment patterns (gfedcba, active low as on the pins) of the digits 0-9
SEG = {0x40: 0, 0x79: 1, 0x24: 2, 0x30: 3, 0x19: 4, 0x12: 5, 0x02: 6, 0x78: 7, 0x00: 8, 0x10: 9}


def build():
    core = os.path.join(REPO, 'ip', 'riscv-core')
    fw = os.path.join(REPO, 'fw', 'hex', 'llmchat.hex')
    soc = [os.path.join(REPO, l.strip()) for l in open(os.path.join(REPO, 'rtl', 'soc.f')) if l.strip()]
    srcs = soc + [os.path.join(REPO, 'dv', 'tb', 'xilinx_stubs.sv'),
                  os.path.join(REPO, 'board', 'nexys_a7_llm_top.sv'),
                  os.path.join(HERE, 'tb', 'llm_board_tb.sv')]
    obj = os.path.join(BUILD, 'obj')
    exe = os.path.join(obj, 'Vllm_board_tb')
    deps = srcs + [fw, HEX]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    subprocess.run(['verilator', '--binary', '--timing', '-j', '0', '-O3', '--assert', '-Wno-fatal',
                    '-Wno-lint', '-Wno-style', '-Wno-TIMESCALEMOD', '-Wno-MULTIDRIVEN',
                    '--top-module', 'llm_board_tb', '--Mdir', obj, '-o', 'Vllm_board_tb',
                    '+define+MMCM_UNLOCK=llm_board_tb.mmcm_unlock', '+define+FW_HEX="%s"' % fw,
                    '+define+MIG_INIT="%s"' % HEX, '+define+MIG_AW=18',
                    '-I' + os.path.join(REPO, 'beamformer', 'rtl'), '-I' + os.path.join(REPO, 'spectro', 'rtl'),
                    '-I' + os.path.join(REPO, 'kws', 'rtl'), '-CFLAGS', '-I' + os.path.join(core, 'tb'),
                    '-F', os.path.join(core, 'rv32i_core.f')] + srcs,
                   check=True, stdout=subprocess.DEVNULL)
    return exe


def gen_cmd(flags, n, seed, prompt):
    return b'G' + bytes([flags]) + n.to_bytes(2, 'little') + seed.to_bytes(4, 'little') + prompt.encode() + b'\0'


def test_board_chat():
    exe = build()
    data = llm_chat.image_bytes(HEX)
    script = []

    def send(b):
        script.append('S ' + ' '.join('%02x' % x for x in b))

    def wait(byte):
        script.append('W %02x' % byte)

    wait(0x0a)                                  # the banner
    send(b'S'); wait(0x0a)
    send(b'L' + (4096).to_bytes(4, 'little') + data[:4096]); wait(0x0a)
    send(b'L' + (4096).to_bytes(4, 'little') + data[:100]); wait(0x0a)      # the line went quiet
    send(b'L' + (len(data) + 4).to_bytes(4, 'little') + b'SGLS' * 16); wait(0x0a)
    send(b'S'); wait(0x0a)
    script.append('R'); wait(0x0a)              # CPU reset: the banner again
    send(gen_cmd(1, 16, 1, 'ROMEO:\n')); wait(0x04); wait(0x0a)
    send(gen_cmd(0, 24, 5, 'KING RICHARD III:\n')); wait(0x04); wait(0x0a)
    os.makedirs(BUILD, exist_ok=True)
    sf, out = os.path.join(BUILD, 'script.txt'), os.path.join(BUILD, 'uart.out')
    open(sf, 'w').write('\n'.join(script) + '\n')
    r = subprocess.run([exe, '+script=' + sf, '+out=' + out, '+max_ms=1500'], cwd=BUILD,
                       capture_output=True, text=True)
    assert 'llm_board_tb: done' in r.stdout, r.stdout[-3000:]
    txt = open(out, 'rb').read().decode('latin-1')
    lines = txt.split('\n')
    assert lines[0] == 'llmchat: model ok', txt
    assert lines[1] == '#sum %08x ok' % llm_chat.checksum(data), txt
    assert lines[2] == '#load %08x ok' % llm_chat.checksum(data[:4096]), txt
    assert lines[3] == '#err timeout', txt
    assert lines[4] == '#err len', txt
    assert lines[5] == lines[1], txt
    assert lines[6] == 'llmchat: model ok', txt
    rest = '\n'.join(lines[7:])
    g1, rest = rest.split('\x04', 1)
    st1, rest = rest.split('\n', 1)
    g2, rest = rest.split('\x04', 1)
    st2 = rest.split('\n', 1)[0]
    assert g1 == ref_story(HEX, 16, 1, 1, 'ROMEO:\n'), (g1, st1)
    assert g2 == ref_story(HEX, 24, 0, 5, 'KING RICHARD III:\n'), (g2, st2)
    f = st2.split()
    stats = {f[i]: int(f[i + 1]) for i in range(1, len(f) - 1, 2)}
    assert stats['chars'] == 24 and stats['slides'] == 0, st2
    cps = stats['chars'] * 100_000_000 // stats['cycles']
    pins = dict(l.split() for l in open(out + '.pins'))
    digits = [SEG.get(int(pins['seg%d' % k], 16) & 0x7F) for k in range(8)]
    shown = sum(d * 10 ** k for k, d in enumerate(digits) if d is not None)
    assert shown == cps, (pins, cps)
    print('board top: greedy %r, sampled %r, %s, 7-seg %d chars/s' % (g1, g2, st2, shown))
