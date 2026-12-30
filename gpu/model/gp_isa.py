"""The GPU's instruction set: sizes, opcodes, encodings. Shared by the assembler, the models and
the RTL constants (rtl/gp_pkg.sv repeats them; test_model checks the two agree).

A program runs once for every pixel of a 320 x 240 picture. Threads are grouped in warps of
16 neighbouring pixels of one row; a warp's 16 threads share one program counter and run in
lockstep on 16 lanes. When a branch sends some threads one way and some the other, the warp
runs the two paths one after the other with the other threads switched off, and a hardware
stack brings them back together at the branch's reconvergence point.

Instruction formats (32 bits):
  R  op[31:26] rd[25:22] rs1[21:18] rs2[17:14] sh[13:9]  (sh only for MUL)
  I  op[31:26] rd[25:22] rs1[21:18] imm[17:0]            (imm sign-extended)
  U  op[31:26] rd[25:22] imm[21:0]                        LUI: rd = imm << 10
  B  op[31:26] rs[25:22] target[21:11] reconv[10:0]       branch, absolute addresses
  X  op[31:26]                                            EXIT
"""

NL = 16            # lanes = threads per warp
NW = 8             # warps resident (one issue slot each, round robin: an 8-clock barrel)
NREG = 16          # registers per thread, r0 reads as 0
IMEM = 2048        # instruction words
CMEM = 1024        # constant memory words (every lane has a copy)
DEPTH = 16         # divergence stack entries per warp
W, H = 320, 240    # picture
PC_BITS = 11
RPC_NONE = 1 << PC_BITS      # reconvergence pc of a warp that is not diverged (never matches)

MASK32 = 0xFFFFFFFF

# opcodes
R_OPS = {"add": 0x00, "sub": 0x01, "and": 0x02, "or": 0x03, "xor": 0x04, "sll": 0x05, "srl": 0x06,
         "sra": 0x07, "slt": 0x08, "sltu": 0x09, "min": 0x0A, "max": 0x0B, "mul": 0x0C, "seq": 0x0D}
I_OPS = {"addi": 0x10, "andi": 0x11, "ori": 0x12, "xori": 0x13, "slli": 0x14, "srli": 0x15,
         "srai": 0x16, "slti": 0x17}
OP_LUI, OP_LD, OP_SPR, OP_PIX = 0x1C, 0x1D, 0x1E, 0x1F
OP_BZ, OP_BNZ, OP_EXIT = 0x20, 0x21, 0x22
OPNAME = {v: k for k, v in {**R_OPS, **I_OPS}.items()}
OPNAME.update({OP_LUI: "lui", OP_LD: "ld", OP_SPR: "spr", OP_PIX: "pix", OP_BZ: "bz", OP_BNZ: "bnz",
               OP_EXIT: "exit"})

# special registers (spr rd, N)
SPR = {"x": 0, "y": 1, "t": 2, "sw": 3, "btn": 4, "lane": 5, "warp": 6, "width": 7, "height": 8}


def sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def enc_r(op, rd, rs1, rs2, sh=0):
    return (op << 26) | (rd << 22) | (rs1 << 18) | (rs2 << 14) | ((sh & 31) << 9)


def enc_i(op, rd, rs1, imm):
    assert -(1 << 17) <= imm < (1 << 17), "immediate out of range: %d" % imm
    return (op << 26) | (rd << 22) | (rs1 << 18) | (imm & 0x3FFFF)


def enc_u(op, rd, imm):
    assert 0 <= imm < (1 << 22)
    return (op << 26) | (rd << 22) | imm


def enc_b(op, rs, target, reconv):
    assert 0 <= target < IMEM and 0 <= reconv < IMEM
    return (op << 26) | (rs << 22) | (target << 11) | reconv


def decode(w):
    """-> dict of every field (the decoder in the RTL does the same, all fields at once)."""
    return {"op": w >> 26, "rd": (w >> 22) & 15, "rs1": (w >> 18) & 15, "rs2": (w >> 14) & 15,
            "sh": (w >> 9) & 31, "imm": sx(w, 18), "uimm": w & 0x3FFFFF, "brs": (w >> 22) & 15,
            "target": (w >> 11) & 0x7FF, "reconv": w & 0x7FF}


def legal(op):
    return op in OPNAME


def disasm(w):
    d = decode(w)
    op = d["op"]
    n = OPNAME.get(op, "?%02x" % op)
    if op in R_OPS.values():
        s = "%s r%d, r%d, r%d" % (n, d["rd"], d["rs1"], d["rs2"])
        return s + (", %d" % d["sh"] if op == R_OPS["mul"] else "")
    if op in I_OPS.values():
        return "%s r%d, r%d, %d" % (n, d["rd"], d["rs1"], d["imm"])
    if op == OP_LUI:
        return "lui r%d, 0x%x" % (d["rd"], d["uimm"])
    if op == OP_LD:
        return "ld r%d, %d(r%d)" % (d["rd"], d["imm"], d["rs1"])
    if op == OP_SPR:
        return "spr r%d, %d" % (d["rd"], d["imm"])
    if op == OP_PIX:
        return "pix r%d" % d["rs1"]
    if op in (OP_BZ, OP_BNZ):
        return "%s r%d, %d, %d" % (n, d["brs"], d["target"], d["reconv"])
    return n
