"""A second, independent model: every pixel's thread run on its own, one instruction after the
other, with plain branches (the join addresses are ignored). If the warp model's divergence
stack is right, both give the same picture for any program whose join addresses are real
meeting points and that does not read a register before writing it.
"""
import numpy as np

import gp_isa as isa

M = isa.MASK32


def s(v):
    return v - (1 << 32) if v & 0x80000000 else v


def run_thread(imem, cmem, x, y, t=0, sw=0, btn=0, w=isa.W, h=isa.H, max_steps=1_000_000, lane=None, warp=0):
    r = [0] * isa.NREG
    pc = 0
    pix = 0
    lane = x % isa.NL if lane is None else lane
    for _ in range(max_steps):
        d = isa.decode(imem[pc] if pc < len(imem) else 0)
        op, a, b, im = d["op"], r[d["rs1"]], r[d["rs2"]], d["imm"]
        npc = (pc + 1) % isa.IMEM
        v = None
        if op == 0x00: v = a + b
        elif op == 0x01: v = a - b
        elif op == 0x02: v = a & b
        elif op == 0x03: v = a | b
        elif op == 0x04: v = a ^ b
        elif op == 0x05: v = a << (b & 31)
        elif op == 0x06: v = a >> (b & 31)
        elif op == 0x07: v = s(a) >> (b & 31)
        elif op == 0x08: v = int(s(a) < s(b))
        elif op == 0x09: v = int(a < b)
        elif op == 0x0A: v = min(s(a), s(b))
        elif op == 0x0B: v = max(s(a), s(b))
        elif op == 0x0C: v = (s(a) * s(b)) >> d["sh"]
        elif op == 0x0D: v = int(a == b)
        elif op == 0x10: v = a + im
        elif op == 0x11: v = a & im
        elif op == 0x12: v = a | im
        elif op == 0x13: v = a ^ im
        elif op == 0x14: v = a << (im & 31)
        elif op == 0x15: v = a >> (im & 31)
        elif op == 0x16: v = s(a) >> (im & 31)
        elif op == 0x17: v = int(s(a) < im)
        elif op == isa.OP_LUI: v = d["uimm"] << 10
        elif op == isa.OP_LD: v = cmem[(a + im) % isa.CMEM]
        elif op == isa.OP_SPR:
            v = [x, y, t, sw & 0xFFFF, btn & 15, lane, warp, w, h, 0, 0, 0, 0, 0, 0, 0][im & 15]
        elif op == isa.OP_PIX: pix = a & 0xFFF
        elif op == isa.OP_BZ:
            npc = d["target"] if r[d["brs"]] == 0 else npc
        elif op == isa.OP_BNZ:
            npc = d["target"] if r[d["brs"]] != 0 else npc
        elif op == isa.OP_EXIT:
            return pix
        if v is not None and d["rd"]:
            r[d["rd"]] = v & M
        pc = npc
    raise RuntimeError("thread (%d, %d) did not exit" % (x, y))


def render(imem, cmem, t=0, sw=0, btn=0, w=isa.W, h=isa.H):
    cm = [0] * isa.CMEM
    for a, v in (cmem.items() if isinstance(cmem, dict) else enumerate(cmem)):
        cm[a] = v & M
    pic = np.zeros((h, w), dtype=np.int64)
    for y in range(h):
        for x in range(w):
            pic[y, x] = run_thread(imem, cm, x, y, t, sw, btn, w, h)
    return pic
