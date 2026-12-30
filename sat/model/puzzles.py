"""Problem generators (DIMACS-style integer clauses) for tests, the host tool and the demo.

sudoku(grid)        the encoding the board's own Sudoku generator (rtl/sat_sudoku.sv) streams,
                    clause for clause: var(r, c, d) = 81 r + 9 c + d + 1 (d = digit - 1)
pigeonhole(n)       n+1 pigeons in n holes: UNSAT, and hard for resolution (exponential)
queens(n)           n queens on an n x n board
coloring(...)       graph colouring
adder_miter(n)      ripple-carry vs carry-lookahead n-bit adder, Tseitin encoded, outputs
                    differ: UNSAT (a circuit equivalence check)
mult_commute(n)     a*b == b*a for two array multipliers: UNSAT, gets hard quickly
factor(N, n)        an n x n bit multiplier whose output is N (SAT iff N has such factors)
"""
import itertools


def sv(r, c, d):
    return 81 * r + 9 * c + d + 1


SUDOKU_GROUPS = (
    [[(r, c) for c in range(9)] for r in range(9)] +
    [[(r, c) for r in range(9)] for c in range(9)] +
    [[(3 * (b // 3) + i // 3, 3 * (b % 3) + i % 3) for i in range(9)] for b in range(9)])


def sudoku(grid):
    """grid: 81 ints (0 = empty) or a string of 81 chars ('.'/'0' empty). -> (729, clauses)"""
    if isinstance(grid, str):
        grid = [0 if ch in ".0" else int(ch) for ch in grid if ch in ".0123456789"]
    assert len(grid) == 81
    cls = []
    for r in range(9):
        for c in range(9):
            cls.append([sv(r, c, d) for d in range(9)])
            for d1 in range(9):
                for d2 in range(d1 + 1, 9):
                    cls.append([-sv(r, c, d1), -sv(r, c, d2)])
    for d in range(9):
        for g in SUDOKU_GROUPS:
            cls.append([sv(r, c, d) for r, c in g])
            for i in range(9):
                for j in range(i + 1, 9):
                    cls.append([-sv(*g[i], d), -sv(*g[j], d)])
    for i, x in enumerate(grid):
        if x:
            cls.append([sv(i // 9, i % 9, x - 1)])
    return 729, cls


def sudoku_decode(model):
    out = []
    for r in range(9):
        for c in range(9):
            ds = [d + 1 for d in range(9) if model[sv(r, c, d)]]
            out.append(ds[0] if len(ds) == 1 else 0)
    return out


def sudoku_ok(grid, sol):
    if isinstance(grid, str):
        grid = [0 if ch in ".0" else int(ch) for ch in grid if ch in ".0123456789"]
    if any(g and g != s for g, s in zip(grid, sol)):
        return False
    return all(sorted(sol[9 * r + c] for r, c in g) == list(range(1, 10)) for g in SUDOKU_GROUPS)


# a few well-known puzzles (public domain test grids)
SUDOKUS = {
    "easy": "53..7....6..195....98....6.8...6...34..8.3..17...2...6.6....28....419..5....8..79",
    "hard": "4.....8.5.3..........7......2.....6.....8.4......1.......6.3.7.5..2.....1.4......",
    "escargot": "1....7.9..3..2...8..96..5....53..9...1..8...26....4...3......1..4......7..7...3..",
    "inkala": "8..........36......7..9.2...5...7.......457.....1...3...1....68..85...1..9....4..",
    "golden": "....9..5..1.....3...23..7....45...7.8.....2.......64...9..1.....8..6......54....7",
    "17clue": ".......1.4.........2...........5.4.7..8...3....1.9....3..4..2...5.1........8.6...",
    "contradiction": "55.......4.........2...........5.4.7..8...3....1.9....3..4..2...5.1........8.6...",
    "empty": "." * 81,
}


def pigeonhole(n):
    v = lambda p, h: p * n + h + 1
    cls = [[v(p, h) for h in range(n)] for p in range(n + 1)]
    for h in range(n):
        for p1 in range(n + 1):
            for p2 in range(p1 + 1, n + 1):
                cls.append([-v(p1, h), -v(p2, h)])
    return (n + 1) * n, cls


def queens(n):
    v = lambda r, c: r * n + c + 1
    cls = [[v(r, c) for c in range(n)] for r in range(n)]
    cells = [(r, c) for r in range(n) for c in range(n)]
    for (r1, c1), (r2, c2) in itertools.combinations(cells, 2):
        if r1 == r2 or c1 == c2 or abs(r1 - r2) == abs(c1 - c2):
            cls.append([-v(r1, c1), -v(r2, c2)])
    return n * n, cls


def coloring(nodes, edges, k):
    v = lambda x, c: x * k + c + 1
    cls = [[v(x, c) for c in range(k)] for x in range(nodes)]
    for x in range(nodes):
        for a in range(k):
            for b in range(a + 1, k):
                cls.append([-v(x, a), -v(x, b)])
    for x, y in edges:
        for c in range(k):
            cls.append([-v(x, c), -v(y, c)])
    return nodes * k, cls


class Circuit:
    """Tseitin encoding helper"""
    def __init__(self):
        self.nv, self.cls = 0, []

    def new(self):
        self.nv += 1
        return self.nv

    def AND(self, a, b):
        o = self.new()
        self.cls += [[-o, a], [-o, b], [o, -a, -b]]
        return o

    def OR(self, a, b):
        return -self.AND(-a, -b)

    def XOR(self, a, b):
        o = self.new()
        self.cls += [[-o, a, b], [-o, -a, -b], [o, -a, b], [o, a, -b]]
        return o

    def full_add(self, a, b, c):
        t = self.XOR(a, b)
        return self.XOR(t, c), self.OR(self.AND(a, b), self.AND(t, c))

    def differ(self, xs, ys):
        """assert the two bit vectors differ"""
        ds = [self.XOR(x, y) for x, y in zip(xs, ys)]
        self.cls.append(ds)

    def const(self, bits, value):
        for i, b in enumerate(bits):
            self.cls.append([b if (value >> i) & 1 else -b])


def adder_miter(n):
    C = Circuit()
    a = [C.new() for _ in range(n)]
    b = [C.new() for _ in range(n)]
    s1, c = [], C.new()
    C.cls.append([-c])
    for i in range(n):
        s, c = C.full_add(a[i], b[i], c)
        s1.append(s)
    s1.append(c)
    g = [C.AND(a[i], b[i]) for i in range(n)]
    p = [C.XOR(a[i], b[i]) for i in range(n)]
    carry, s2 = [None] * (n + 1), []
    z = C.new()
    C.cls.append([-z])
    carry[0] = z
    for i in range(n):          # carry-lookahead: c[i+1] = g[i] | p[i] g[i-1] | ... (flattened)
        t = g[i]
        acc = p[i]
        for j in range(i - 1, -1, -1):
            t = C.OR(t, C.AND(acc, g[j]))
            acc = C.AND(acc, p[j])
        carry[i + 1] = t
        s2.append(C.XOR(p[i], carry[i]))
    s2.append(carry[n])
    C.differ(s1, s2)
    return C.nv, C.cls


def _array_mult(C, a, b):
    n = len(a)
    acc = [C.AND(a[0], b[j]) for j in range(n)] + []
    out = [acc[0]]
    acc = acc[1:]
    for i in range(1, n):
        row = [C.AND(a[i], b[j]) for j in range(n)]
        carry = None
        nxt = []
        for j in range(n):
            x = acc[j] if j < len(acc) else None
            if x is None and carry is None:
                nxt.append(row[j]); continue
            if x is None:
                s = C.XOR(row[j], carry); carry = C.AND(row[j], carry)
            elif carry is None:
                s = C.XOR(row[j], x); carry = C.AND(row[j], x)
            else:
                s, carry = C.full_add(row[j], x, carry)
            nxt.append(s)
        nxt.append(carry)
        out.append(nxt[0])
        acc = nxt[1:]
    return out + acc


def mult_commute(n):
    C = Circuit()
    a = [C.new() for _ in range(n)]
    b = [C.new() for _ in range(n)]
    C.differ(_array_mult(C, a, b), _array_mult(C, b, a))
    return C.nv, C.cls


def factor(N, n):
    """a, b > 1 (n bits each) with a*b == N"""
    C = Circuit()
    a = [C.new() for _ in range(n)]
    b = [C.new() for _ in range(n)]
    p = _array_mult(C, a, b)
    C.const(p, N)
    C.cls.append(a[1:])          # a > 1
    C.cls.append(b[1:])
    return C.nv, C.cls
