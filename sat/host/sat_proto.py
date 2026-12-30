"""The board's UART protocol (rtl/sat_link.sv), PC side: commands to bytes, bytes to answers.
Standard library only."""
import struct

RESULTS = {1: "SAT", 2: "UNSAT", 3: "UNKNOWN", 4: "MEMORY", 5: "CHECKFAIL", 6: "LOADERR"}


def lit_code(x):
    return 2 * abs(x) + (x < 0)


def load_cmd(nv, clauses):
    """'L': nv u16, clause count u32, each clause's literal codes u16 then u16 0"""
    out = bytearray(b"L" + struct.pack("<HI", nv, len(clauses)))
    for c in clauses:
        for x in c:
            out += struct.pack("<H", lit_code(x))
        out += b"\0\0"
    return bytes(out)


def solve_cmd(limit=0, maxl=2000, proof=False, sudoku=False):
    return b"S" + struct.pack("<IIB", limit, maxl, int(proof) | (int(sudoku) << 1))


def grid_cmd(grid):
    if isinstance(grid, str):
        grid = [0 if ch in ".0" else int(ch) for ch in grid if ch in ".0123456789"]
    return b"G" + bytes(grid)


def sudoku_cmd(limit=0, proof=False):
    return b"Y" + struct.pack("<IB", limit, int(proof))


STOP, QUERY = b"X", b"Q"


def parse_stream(data, progress=None, cancels=None):
    """bytes from the board -> list of answers: dict(result, conflicts, decisions, props, restarts,
    reduces, cycles, nv, model [None, bool..] (SAT only), proof bytes (the D chunks before it)).
    'P' progress packets go to the list progress (if given). 'C' (a solve abandoned by a new load)
    throws away the proof bytes so far; its position (answers before it) goes to cancels."""
    out, i, proof = [], 0, bytearray()
    while i < len(data):
        k = data[i]
        if k == ord("C"):
            proof = bytearray()
            if cancels is not None:
                cancels.append(len(out))
            i += 1
            continue
        if k in (ord("R"), ord("P")):
            f = data[i + 1:i + 29]
            if len(f) < 28:
                break
            res = f[0]
            conf, dec, prop, rest, red = struct.unpack("<5I", f[1:21])
            cyc = int.from_bytes(f[21:26], "little")
            nv = struct.unpack("<H", f[26:28])[0]
            i += 29
            a = dict(result=res, conflicts=conf, decisions=dec, props=prop, restarts=rest, reduces=red,
                     cycles=cyc, nv=nv)
            if k == ord("P"):
                if progress is not None:
                    progress.append(a)
                continue
            if res == 1:
                nb = (nv + 7) // 8
                mb = data[i:i + nb]
                i += nb
                a["model"] = [None] + [bool((mb[(v - 1) // 8] >> ((v - 1) % 8)) & 1) for v in range(1, nv + 1)]
            a["proof"] = bytes(proof)
            proof = bytearray()
            out.append(a)
        elif k == ord("D"):
            n = data[i + 1]
            proof += data[i + 2:i + 2 + n]
            i += 2 + n
        else:
            raise ValueError("unexpected byte 0x%02x at %d" % (k, i))
    return out
