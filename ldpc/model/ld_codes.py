"""The IEEE 802.11n (Wi-Fi 4, also 802.11ac/ax) LDPC codes of block length 1944, and their encoder.

An LDPC code is defined by its parity-check matrix H: a word c of n bits is a codeword when
H c = 0 (mod 2). 802.11n's H matrices are quasi-cyclic: each is a small "base matrix" of
12 rows x 24 columns (fewer rows for higher rates) in which every entry stands for a Z x Z
block, Z = 81 for n = 24 x 81 = 1944:
    -1   the all-zero block
    s    the identity matrix with its columns cyclically shifted right by s (0 <= s < Z): row z
         of the block has its one in column (z + s) mod Z
So check z of base row i involves bit (j * Z + (z + s_ij) mod Z) for every block column j with
s_ij >= 0. One base row of Z checks is a "layer": no two checks of a layer share a bit.

Rate  info blocks  layers  k (info bits)
1/2       12         12      972
2/3       16          8     1296
3/4       18          6     1458
5/6       20          4     1620

The tables are 802.11n-2009 clause 20.3.11.6, Tables R.4 (from Annex R in later editions).
They were copied from three independent public implementations that agree entry for entry
(simgunz/802.11n-ldpc protoH/1944_*, tavildar/LDPC LdpcM/LDPCCode.m, liuguangxi/wifi_ldpc_codec
matlab/src/ldpcMatrix.m); check_structure() below checks what the standard says about them.
The codeword is systematic: its first k bits are the information bits, the rest parity.
Bit order everywhere: bit j * Z + z is lane z of block column j.
"""
import numpy as np

Z = 81
NB = 24
N = NB * Z
RATES = ("1/2", "2/3", "3/4", "5/6")

_TXT = {
    "1/2": """
57 -1 -1 -1 50 -1 11 -1 50 -1 79 -1  1  0 -1 -1 -1 -1 -1 -1 -1 -1 -1 -1
 3 -1 28 -1  0 -1 -1 -1 55  7 -1 -1 -1  0  0 -1 -1 -1 -1 -1 -1 -1 -1 -1
30 -1 -1 -1 24 37 -1 -1 56 14 -1 -1 -1 -1  0  0 -1 -1 -1 -1 -1 -1 -1 -1
62 53 -1 -1 53 -1 -1  3 35 -1 -1 -1 -1 -1 -1  0  0 -1 -1 -1 -1 -1 -1 -1
40 -1 -1 20 66 -1 -1 22 28 -1 -1 -1 -1 -1 -1 -1  0  0 -1 -1 -1 -1 -1 -1
 0 -1 -1 -1  8 -1 42 -1 50 -1 -1  8 -1 -1 -1 -1 -1  0  0 -1 -1 -1 -1 -1
69 79 79 -1 -1 -1 56 -1 52 -1 -1 -1  0 -1 -1 -1 -1 -1  0  0 -1 -1 -1 -1
65 -1 -1 -1 38 57 -1 -1 72 -1 27 -1 -1 -1 -1 -1 -1 -1 -1  0  0 -1 -1 -1
64 -1 -1 -1 14 52 -1 -1 30 -1 -1 32 -1 -1 -1 -1 -1 -1 -1 -1  0  0 -1 -1
-1 45 -1 70  0 -1 -1 -1 77  9 -1 -1 -1 -1 -1 -1 -1 -1 -1 -1 -1  0  0 -1
 2 56 -1 57 35 -1 -1 -1 -1 -1 12 -1 -1 -1 -1 -1 -1 -1 -1 -1 -1 -1  0  0
24 -1 61 -1 60 -1 -1 27 51 -1 -1 16  1 -1 -1 -1 -1 -1 -1 -1 -1 -1 -1  0
""",
    "2/3": """
61 75  4 63 56 -1 -1 -1 -1 -1 -1  8 -1  2 17 25  1  0 -1 -1 -1 -1 -1 -1
56 74 77 20 -1 -1 -1 64 24  4 67 -1  7 -1 -1 -1 -1  0  0 -1 -1 -1 -1 -1
28 21 68 10  7 14 65 -1 -1 -1 23 -1 -1 -1 75 -1 -1 -1  0  0 -1 -1 -1 -1
48 38 43 78 76 -1 -1 -1 -1  5 36 -1 15 72 -1 -1 -1 -1 -1  0  0 -1 -1 -1
40  2 53 25 -1 52 62 -1 20 -1 -1 44 -1 -1 -1 -1  0 -1 -1 -1  0  0 -1 -1
69 23 64 10 22 -1 21 -1 -1 -1 -1 -1 68 23 29 -1 -1 -1 -1 -1 -1  0  0 -1
12  0 68 20 55 61 -1 40 -1 -1 -1 52 -1 -1 -1 44 -1 -1 -1 -1 -1 -1  0  0
58  8 34 64 78 -1 -1 11 78 24 -1 -1 -1 -1 -1 58  1 -1 -1 -1 -1 -1 -1  0
""",
    "3/4": """
48 29 28 39  9 61 -1 -1 -1 63 45 80 -1 -1 -1 37 32 22  1  0 -1 -1 -1 -1
 4 49 42 48 11 30 -1 -1 -1 49 17 41 37 15 -1 54 -1 -1 -1  0  0 -1 -1 -1
35 76 78 51 37 35 21 -1 17 64 -1 -1 -1 59  7 -1 -1 32 -1 -1  0  0 -1 -1
 9 65 44  9 54 56 73 34 42 -1 -1 -1 35 -1 -1 -1 46 39  0 -1 -1  0  0 -1
 3 62  7 80 68 26 -1 80 55 -1 36 -1 26 -1  9 -1 72 -1 -1 -1 -1 -1  0  0
26 75 33 21 69 59  3 38 -1 -1 -1 35 -1 62 36 26 -1 -1  1 -1 -1 -1 -1  0
""",
    "5/6": """
13 48 80 66  4 74  7 30 76 52 37 60 -1 49 73 31 74 73 23 -1  1  0 -1 -1
69 63 74 56 64 77 57 65  6 16 51 -1 64 -1 68  9 48 62 54 27 -1  0  0 -1
51 15  0 80 24 25 42 54 44 71 71  9 67 35 -1 58 -1 29 -1 53  0 -1  0  0
16 29 36 41 44 56 59 37 50 24 -1 65  4 65 52 -1  4 -1 73 52  1 -1 -1  0
""",
}

BASE = {r: np.array([[int(v) for v in l.split()] for l in t.strip().split("\n")], np.int64)
        for r, t in _TXT.items()}


def mb(rate):
    return BASE[rate].shape[0]


def kb(rate):
    return NB - mb(rate)


def k(rate):
    return kb(rate) * Z


def rows(rate):
    """[(cols, shifts)] for each layer: the block columns of the base row (ascending) and their shifts"""
    out = []
    for r in BASE[rate]:
        cols = [j for j in range(NB) if r[j] >= 0]
        out.append((cols, [int(r[j]) for j in cols]))
    return out


def H(rate):
    """the full parity-check matrix, (mb*Z) x N uint8 (for checks; the decoders use rows())"""
    b = BASE[rate]
    m = np.zeros((b.shape[0] * Z, N), np.uint8)
    zz = np.arange(Z)
    for i in range(b.shape[0]):
        for j in range(NB):
            if b[i, j] >= 0:
                m[i * Z + zz, j * Z + (zz + b[i, j]) % Z] = 1
    return m


def check_structure(rate):
    """what the standard says about every table: the parity part (the last mb columns) is one
    column of weight 3 with shifts 1, 0, 1 (top, a middle row, bottom) followed by a dual
    diagonal of zero shifts; every column has weight >= 2. -> list of problems"""
    b = BASE[rate]
    m = b.shape[0]
    p = b[:, kb(rate):]
    bad = []
    c0 = p[:, 0]
    nz = [i for i in range(m) if c0[i] >= 0]
    if not (len(nz) == 3 and nz[0] == 0 and nz[2] == m - 1 and c0[0] == 1 and c0[m - 1] == 1 and c0[nz[1]] == 0):
        bad.append("first parity column not (1, 0, 1)")
    for c in range(1, m):
        want = [i for i in (c - 1, c)]
        if [i for i in range(m) if p[i, c] >= 0] != want or any(p[i, c] != 0 for i in want):
            bad.append("parity column %d not a zero-shift dual diagonal" % c)
    if ((b >= 0).sum(0) < 2).any():
        bad.append("a column of weight < 2")
    if (b >= Z).any() or (b < -1).any():
        bad.append("shift out of range")
    return bad


def _roll(x, s):
    """x (..., Z): lane z of the result = x[(z + s) % Z]  (P^s applied to a block of bits)"""
    return np.roll(x, -s, axis=-1)


def encode(info, rate):
    """info (B, k) bits 0/1 -> codewords (B, N) uint8, by back substitution on the dual diagonal.
    lam_i = sum over info blocks j of P^s_ij u_j (layer i's info part). Adding every layer's
    equation cancels the dual diagonal and the two shift-1 entries of the first parity column,
    leaving p0 = sum lam_i. Then layer by layer: p1 = lam_0 + P^1 p0, p_{i+1} = p_i + lam_i
    (+ p0 at the middle row x)."""
    info = np.asarray(info, np.uint8)
    B = info.shape[0]
    b = BASE[rate]
    m, kk = b.shape[0], kb(rate)
    u = info.reshape(B, kk, Z)
    lam = np.zeros((B, m, Z), np.uint8)
    for i in range(m):
        for j in range(kk):
            if b[i, j] >= 0:
                lam[:, i] ^= _roll(u[:, j], int(b[i, j]))
    x = [i for i in range(1, m - 1) if b[i, kk] >= 0][0]
    p = np.zeros((B, m, Z), np.uint8)
    p[:, 0] = np.bitwise_xor.reduce(lam, axis=1)
    p[:, 1] = lam[:, 0] ^ _roll(p[:, 0], 1)
    for i in range(1, m - 1):
        p[:, i + 1] = p[:, i] ^ lam[:, i] ^ (p[:, 0] if i == x else 0)
    return np.concatenate([info, p.reshape(B, m * Z)], axis=1)


def syndrome_ok(cw, rate):
    """cw (B, N) -> (B,) bool: H c = 0"""
    cw = np.asarray(cw, np.uint8).reshape(-1, NB, Z)
    ok = np.ones(cw.shape[0], bool)
    for cols, sh in rows(rate):
        acc = np.zeros((cw.shape[0], Z), np.uint8)
        for j, s in zip(cols, sh):
            acc ^= _roll(cw[:, j], s)
        ok &= ~acc.any(1)
    return ok
