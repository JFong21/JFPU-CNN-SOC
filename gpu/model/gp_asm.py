"""Assembler for the GPU.  python3 gp_asm.py prog.s [-o prog]  -> prog.imem.hex, prog.cmem.hex

  label:                      ; comments start with ; or #
      add  r1, r2, r3         R ops: add sub and or xor sll srl sra slt sltu min max seq
      mul  r1, r2, r3, 16     (r2 * r3) >> 16 of the 64-bit signed product (shift 0..31)
      addi r1, r2, -5         I ops: addi andi ori xori slli srli srai slti (imm 18-bit signed)
      lui  r1, 0x3ffff        r1 = imm << 10
      li   r1, 123456         pseudo: addi, or lui + ori
      mv   r1, r2             pseudo: addi r1, r2, 0
      ld   r1, 4(r2)          r1 = cmem[(r2 + 4) mod 1024]
      spr  r1, x              x y t sw btn lane warp width height (or a number)
      pix  r1                 this thread's pixel colour = r1[11:0] (RGB444)
      bz   r1, target, join   threads with r1 == 0 go to target; all meet again at join
      bnz  r1, target, join   threads with r1 != 0 go to target
      j    target             every thread (bz r0, target, 0)
      exit                    the active threads end
      nop
  .data 100, 1, 2, 0x30, 1.5   constant memory words from address 100 (1.5 -> Q16.16)
  .equ  NAME, 42
"""
import re
import sys

import gp_isa as isa


class AsmError(Exception):
    pass


def _num(tok, sym):
    tok = tok.strip()
    if tok in sym:
        return sym[tok]
    if re.fullmatch(r"-?\d+\.\d*", tok):
        return int(round(float(tok) * 65536))
    try:
        return int(tok, 0)
    except ValueError:
        raise AsmError("bad number or unknown symbol: %r" % tok)


def _reg(tok):
    tok = tok.strip().lower()
    m = re.fullmatch(r"r(\d+)", tok)
    if not m or int(m.group(1)) >= isa.NREG:
        raise AsmError("bad register: %r" % tok)
    return int(m.group(1))


def _li(rd, v, long=False):
    v &= isa.MASK32
    s = isa.sx(v, 32)
    if -(1 << 17) <= s < (1 << 17) and not long:
        return [isa.enc_i(isa.I_OPS["addi"], rd, 0, s)]
    out = [isa.enc_u(isa.OP_LUI, rd, v >> 10)]
    if v & 1023 or long:
        out.append(isa.enc_i(isa.I_OPS["ori"], rd, rd, v & 1023))
    return out


def _size(mn, args, sym):
    if mn == "li":
        try:
            return len(_li(0, _num(args[1], sym)))
        except AsmError:
            return 2
    return 1


def assemble(text):
    """-> (imem words, {cmem address: word}, symbols)."""
    lines = []
    for n, raw in enumerate(text.splitlines(), 1):
        line = re.split(r"[;#]", raw, maxsplit=1)[0].strip()
        while True:
            m = re.match(r"([A-Za-z_.][\w.]*)\s*:(.*)", line)
            if not m:
                break
            lines.append((n, m.group(1) + ":", []))
            line = m.group(2).strip()
        if line:
            parts = line.split(None, 1)
            args = [a.strip() for a in parts[1].split(",")] if len(parts) > 1 else []
            lines.append((n, parts[0].lower(), args))
    sym = {}
    sizes = []
    # pass 1: addresses (li's length needs the value: .equ before use, labels resolve to 2 words)
    pc = 0
    for n, mn, args in lines:
        try:
            if mn.endswith(":"):
                if mn[:-1] in sym:
                    raise AsmError("label defined twice: " + mn[:-1])
                sym[mn[:-1]] = pc
            elif mn == ".equ":
                sym[args[0]] = _num(args[1], sym)
            elif mn == ".data":
                pass
            else:
                sizes.append(_size(mn, args, sym))
                pc += sizes[-1]
        except AsmError as e:
            raise AsmError("line %d: %s" % (n, e))
    # pass 2
    imem, cmem = [], {}
    k = 0
    for n, mn, args in lines:
        try:
            if mn.endswith(":") or mn == ".equ":
                continue
            if mn == ".data":
                a = _num(args[0], sym)
                for v in args[1:]:
                    if not 0 <= a < isa.CMEM:
                        raise AsmError("constant memory address out of range")
                    cmem[a] = _num(v, sym) & isa.MASK32
                    a += 1
                continue
            imem += _one(mn, args, sym, sizes[k] == 2)
            k += 1
        except (AsmError, AssertionError, IndexError) as e:
            raise AsmError("line %d: %s %s: %s" % (n, mn, ", ".join(args), e or "bad operands"))
    if len(imem) > isa.IMEM:
        raise AsmError("program too long: %d words" % len(imem))
    return imem, cmem, sym


def _one(mn, args, sym, long=False):
    if mn in isa.R_OPS:
        sh = 0
        if mn == "mul" and len(args) == 4:
            sh = _num(args[3], sym)
            if not 0 <= sh < 32:
                raise AsmError("shift out of range")
        elif len(args) != 3:
            raise AsmError("needs rd, rs1, rs2")
        return [isa.enc_r(isa.R_OPS[mn], _reg(args[0]), _reg(args[1]), _reg(args[2]), sh)]
    if mn in isa.I_OPS:
        return [isa.enc_i(isa.I_OPS[mn], _reg(args[0]), _reg(args[1]), _num(args[2], sym))]
    if mn == "lui":
        return [isa.enc_u(isa.OP_LUI, _reg(args[0]), _num(args[1], sym))]
    if mn == "li":
        return _li(_reg(args[0]), _num(args[1], sym), long)
    if mn == "mv":
        return [isa.enc_i(isa.I_OPS["addi"], _reg(args[0]), _reg(args[1]), 0)]
    if mn == "nop":
        return [isa.enc_r(0, 0, 0, 0)]
    if mn == "ld":
        m = re.fullmatch(r"(.*)\((.*)\)", args[1])
        if not m:
            raise AsmError("ld rd, imm(rs)")
        return [isa.enc_i(isa.OP_LD, _reg(args[0]), _reg(m.group(2)), _num(m.group(1) or "0", sym))]
    if mn == "spr":
        k = args[1].strip().lower()
        return [isa.enc_i(isa.OP_SPR, _reg(args[0]), 0, isa.SPR[k] if k in isa.SPR else _num(k, sym))]
    if mn == "pix":
        return [isa.enc_i(isa.OP_PIX, 0, _reg(args[0]), 0)]
    if mn in ("bz", "bnz"):
        op = isa.OP_BZ if mn == "bz" else isa.OP_BNZ
        return [isa.enc_b(op, _reg(args[0]), _num(args[1], sym), _num(args[2], sym))]
    if mn == "j":
        return [isa.enc_b(isa.OP_BZ, 0, _num(args[0], sym), 0)]
    if mn == "exit":
        return [isa.OP_EXIT << 26]
    raise AsmError("unknown instruction " + mn)


def write_hex(prefix, imem, cmem):
    with open(prefix + ".imem.hex", "w") as f:
        f.write("".join("%08x\n" % w for w in imem))
    with open(prefix + ".cmem.hex", "w") as f:
        f.write("".join("%08x\n" % cmem.get(a, 0) for a in range(isa.CMEM)))


if __name__ == "__main__":
    src = sys.argv[1]
    out = sys.argv[sys.argv.index("-o") + 1] if "-o" in sys.argv else src.rsplit(".", 1)[0]
    try:
        im, cm, _ = assemble(open(src).read())
    except AsmError as e:
        sys.exit("%s: %s" % (src, e))
    write_hex(out, im, cm)
    print("%d instructions, %d constant words" % (len(im), len(cm)))
