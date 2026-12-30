"""Bit-exact, clock-exact model of the GPU: the specification the RTL is checked against.

    g = Gpu(imem, cmem, w=320, h=240)
    pic, st = g.render(t=0, sw=0, btn=0)     # pic: h x w array of RGB444 words
    st: cycles, instrs, laneops, pops, launches, err

How a frame runs (gp_core.sv does exactly this):
  * The picture is cut into blocks of 16 pixels of one row, numbered in raster order.
  * There are NW = 8 warp slots. Clock c of the frame belongs to slot c mod 8, and on its clock
    a slot makes one "pass":
      - free slot, blocks left:          launch the next block (pc 0, all 16 threads on)
      - active mask empty, stack empty:  finish: write the block's 16 staged pixels to the
                                         back buffer (pixels never written are 0, black),
                                         then launch the next block if there is one
      - active mask empty or pc == rpc:  pop the divergence stack
      - otherwise:                       execute the instruction at pc for the active threads
    So a warp's instructions are 8 clocks apart, and the pipeline needs no forwarding.
  * The frame ends when every block has been launched and every slot is free again;
    st["cycles"] = the clock of the last finish pass + DONE_LAT (gp_core's latency to notice).

Divergence (the stack holds entries {pc, mask, rpc}; the warp's own {pc, mask, rpc} is the top):
  branch at pc, join R, active m: taken t = threads of m whose condition holds, n = m & ~t
    t == m: pc = target      n == m: pc = pc + 1      (uniform: no stack change)
    otherwise:
      if R != rpc:  push {R, m, rpc}           the join entry: brings m back at R
      paths that are not already at R: (pc + 1, n) first, (target, t) second
        two paths: push {target, t, R}; warp = {pc + 1, n, R}
        one path:  warp = {that pc, its threads, R}
        none:      warp = {R, m, R}            (it pops on its next pass)
  pass with pc == rpc or no active thread: pop {pc, mask, rpc} (mask & alive)
  exit: the active threads die (alive &= ~m); the warp's mask becomes 0
  more than DEPTH entries: error bit 1, the warp is killed (finishes on its next pass)
  an undefined opcode: error bit 0, executes as a nop
"""
import numpy as np

import gp_isa as isa
from gp_isa import NL, NW, DEPTH, MASK32, RPC_NONE

DONE_LAT = 5           # clocks from the last finish pass to the end of the frame (gp_core)
FULL = (1 << NL) - 1
LANES = np.arange(NL, dtype=np.int64)


def s32(v):
    return np.where(v & 0x80000000, v - (1 << 32), v)


class Warp:
    def __init__(self):
        self.active = False
        self.block = 0
        self.pc = 0
        self.mask = 0
        self.alive = 0
        self.rpc = RPC_NONE
        self.stack = []
        self.stage = np.zeros(NL, dtype=np.int64)
        self.steps = 0


class Gpu:
    def __init__(self, imem, cmem, w=isa.W, h=isa.H, trace=None):
        assert w % NL == 0
        self.imem = list(imem) + [0] * (isa.IMEM - len(imem))
        self.cmem = np.zeros(isa.CMEM, dtype=np.int64)
        for a, v in (cmem.items() if isinstance(cmem, dict) else enumerate(cmem)):
            self.cmem[a] = v & MASK32
        self.w, self.h = w, h
        self.regs = np.zeros((NW, isa.NREG, NL), dtype=np.int64)   # kept between frames, as in RAM
        self.trace = trace           # optional list: (cycle, slot, kind, pc, mask) per pass
        self.err = 0

    # ------------------------------------------------------------------------------------
    def render(self, t=0, sw=0, btn=0, max_cycles=200_000_000):
        nblk = self.w * self.h // NL
        bpr = self.w // NL
        pic = np.zeros((self.h, self.w), dtype=np.int64)
        warps = [Warp() for _ in range(NW)]
        st = {"instrs": 0, "laneops": 0, "pops": 0, "launches": 0}
        nxt = 0
        last_finish = 0
        c = 0
        while True:
            s = c % NW
            wp = warps[s]
            if not wp.active:
                if nxt < nblk:
                    self._launch(wp, nxt)
                    nxt += 1
                    st["launches"] += 1
                    self._tr(c, s, "launch", wp)
            elif wp.mask == 0 and not wp.stack:
                b = wp.block
                pic[b // bpr, (b % bpr) * NL:(b % bpr + 1) * NL] = wp.stage
                last_finish = c
                self._tr(c, s, "finish", wp)
                wp.active = False
                if nxt < nblk:
                    self._launch(wp, nxt)
                    nxt += 1
                    st["launches"] += 1
            elif wp.mask == 0 or wp.pc == wp.rpc:
                pc, m, r = wp.stack.pop()
                wp.pc, wp.mask, wp.rpc = pc, m & wp.alive, r
                st["pops"] += 1
                self._tr(c, s, "pop", wp)
            else:
                st["instrs"] += 1
                st["laneops"] += bin(wp.mask).count("1")
                self._tr(c, s, "exec", wp)
                self._exec(s, wp, t, sw, btn, bpr)
            if nxt == nblk and not any(x.active for x in warps):
                break
            c += 1
            if c > max_cycles:
                raise RuntimeError("frame did not finish in %d clocks" % max_cycles)
        st["cycles"] = last_finish + DONE_LAT
        st["err"] = self.err
        return pic, st

    def _tr(self, c, s, kind, wp):
        if self.trace is not None:
            self.trace.append((c, s, kind, wp.pc, wp.mask))

    @staticmethod
    def _launch(wp, b):
        wp.active = True
        wp.block = b
        wp.pc = 0
        wp.mask = wp.alive = FULL
        wp.rpc = RPC_NONE
        wp.stack = []
        wp.stage = np.zeros(NL, dtype=np.int64)

    # ------------------------------------------------------------------------------------
    def _exec(self, s, wp, t, sw, btn, bpr):
        word = self.imem[wp.pc]
        d = isa.decode(word)
        op = d["op"]
        R = self.regs[s]
        a = R[d["rs1"]]
        b = R[d["rs2"]]
        imm = d["imm"] & MASK32
        npc = (wp.pc + 1) & (isa.IMEM - 1)
        res = None
        if op == 0x00:
            res = a + b
        elif op == 0x01:
            res = a - b
        elif op == 0x02:
            res = a & b
        elif op == 0x03:
            res = a | b
        elif op == 0x04:
            res = a ^ b
        elif op == 0x05:
            res = a << (b & 31)
        elif op == 0x06:
            res = a >> (b & 31)
        elif op == 0x07:
            res = s32(a) >> (b & 31)
        elif op == 0x08:
            res = (s32(a) < s32(b)).astype(np.int64)
        elif op == 0x09:
            res = (a < b).astype(np.int64)
        elif op == 0x0A:
            res = np.minimum(s32(a), s32(b))
        elif op == 0x0B:
            res = np.maximum(s32(a), s32(b))
        elif op == 0x0C:
            res = (s32(a) * s32(b)) >> d["sh"]
        elif op == 0x0D:
            res = (a == b).astype(np.int64)
        elif op == 0x10:
            res = a + imm
        elif op == 0x11:
            res = a & imm
        elif op == 0x12:
            res = a | imm
        elif op == 0x13:
            res = a ^ imm
        elif op == 0x14:
            res = a << (imm & 31)
        elif op == 0x15:
            res = a >> (imm & 31)
        elif op == 0x16:
            res = s32(a) >> (imm & 31)
        elif op == 0x17:
            res = (s32(a) < d["imm"]).astype(np.int64)
        elif op == isa.OP_LUI:
            res = np.full(NL, d["uimm"] << 10, dtype=np.int64)
        elif op == isa.OP_LD:
            res = self.cmem[(a + imm) & (isa.CMEM - 1)]
        elif op == isa.OP_SPR:
            k = d["imm"] & 15
            x0 = (wp.block % bpr) * NL
            vals = {0: x0 + LANES, 1: np.full(NL, wp.block // bpr), 2: np.full(NL, t), 3: np.full(NL, sw & 0xFFFF),
                    4: np.full(NL, btn & 15), 5: LANES, 6: np.full(NL, s), 7: np.full(NL, self.w),
                    8: np.full(NL, self.h)}
            res = vals.get(k, np.zeros(NL, dtype=np.int64)).astype(np.int64)
        elif op == isa.OP_PIX:
            on = self._lanes(wp.mask)
            wp.stage = np.where(on, a & 0xFFF, wp.stage)
        elif op in (isa.OP_BZ, isa.OP_BNZ):
            ra = R[d["brs"]]
            cond = (ra == 0) if op == isa.OP_BZ else (ra != 0)
            tmask = sum(1 << i for i in range(NL) if cond[i]) & wp.mask
            self._branch(wp, tmask, d["target"], npc, d["reconv"])
            return
        elif op == isa.OP_EXIT:
            wp.alive &= ~wp.mask
            wp.mask = 0
        else:
            self.err |= 1
        if res is not None and d["rd"] != 0:
            on = self._lanes(wp.mask)
            R[d["rd"]] = np.where(on, res & MASK32, R[d["rd"]])
        wp.pc = npc

    @staticmethod
    def _lanes(m):
        return ((m >> LANES) & 1).astype(bool)

    def _branch(self, wp, t, target, npc, R):
        m = wp.mask
        n = m & ~t
        if n == 0:
            wp.pc = target
            return
        if t == 0:
            wp.pc = npc
            return
        push = []
        if R != wp.rpc:
            push.append((R, m, wp.rpc))
        paths = [(p, k) for p, k in ((npc, n), (target, t)) if p != R]
        if len(paths) == 2:
            push.append((target, t, R))
        if len(wp.stack) + len(push) > DEPTH:
            self.err |= 2
            wp.alive = wp.mask = 0
            wp.stack = []
            wp.rpc = RPC_NONE
            return
        wp.stack += push
        if paths:
            wp.pc, wp.mask = paths[0]
        else:
            wp.pc = R
        wp.rpc = R


def load_hex(path):
    return [int(l, 16) for l in open(path) if l.strip()]
