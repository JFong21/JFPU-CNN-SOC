"""Reference model and specification of the hardware SAT solver (sat/rtl/sat_core.sv).

The RTL makes exactly the same decisions, conflicts, learnt clauses, restarts and clause-database
reductions as this model, in the same order, and writes the same DRAT proof bytes, so every test
compares the two event for event. Where the hardware takes a shortcut (16-bit level stamps for
the LBD, bumping variables in the order analysis meets them, a stamp counter of STW bits that is
renumbered when it runs out) the model takes it too.

The algorithm is conflict-driven clause learning (CDCL), as in MiniSat and Kissat:

  literals       lit = 2*var + sign (sign 1 = negated); var 1..nv. ~lit = lit ^ 1. This is also the
                 literal code of the binary DRAT proof format, so proof bytes need no translation.
  values         val[v] = (assigned, pol). Unassigning keeps pol, which is then the saved phase
                 the next decision on v uses (phase saving). Every pol starts at 0 (false).
  clauses        a clause of length >= 2 has an id. Its header holds the two watched literals
                 w0, w1, the two "next" pointers n0, n1, start, len, lbd and a learnt flag; the
                 other len-2 literals sit in the literal memory at start.. start+len-3.
  watch lists    head[lit] -> the first clause watching lit; a clause links to the next clause
                 watching the same literal through n0 (when lit is its w0) or n1 (w1). So the
                 watch lists live inside the clause headers: no dynamic arrays, only fixed memories.
  propagation    for each literal p taken from the trail, walk the list of f = ~p: if the other
                 watch is true, keep; else take the first non-false literal of the rest as the new
                 watch (swap it with f, move the clause to that literal's list); else the clause
                 is a conflict (other watch false) or unit (assign the other watch).
  analysis       first unique implication point (1-UIP); the learnt clause is
                 [~UIP, the literal of the highest other level, the rest in the order met];
                 LBD = number of distinct decision levels in it.
  decisions      VMTF (variable move-to-front, Kissat): a doubly-linked queue of variables;
                 every variable met in analysis moves to the end with a new stamp; the decision is
                 the newest unassigned variable, found by walking back from a search pointer.
  restarts       Luby sequence x UNIT conflicts (Knuth's reluctant doubling).
  reduction      when learnt clauses reach maxlearnt, or the memories are nearly full: go to level
                 0, keep the original clauses, learnt clauses with LBD <= 2 and the newer half of
                 the learnt clauses, compact them, rebuild every watch list. maxlearnt += 1/8.
                 When the memories were nearly full, glue (LBD <= 2) clauses are not kept for their
                 LBD, and the reduction repeats until there is room (or no learnt clause is left).
                 If the memories fill again fewer than UNIT conflicts after the last time they
                 were full, CHURN (256) times in a row, the answer is MEMORY: the solver would
                 only churn.

Run this file for a self-test (random 3-SAT against picosat/minisat if present, proofs checked).
"""
import random

NONE = -1
CHURN = 256      # quick refills of the memories in a row that answer MEMORY
SAT, UNSAT, UNK_LIMIT, UNK_MEM, ERR_CHECK, ERR_LOAD = 1, 2, 3, 4, 5, 6
RESULT_NAMES = {SAT: "SAT", UNSAT: "UNSAT", UNK_LIMIT: "UNKNOWN", UNK_MEM: "MEMORY",
                ERR_CHECK: "CHECKFAIL", ERR_LOAD: "LOADERR"}

# The board build's sizes (sat/board/nexys_a7_sat_top.sv); tests use smaller ones too.
BOARD = dict(NV=4095, NC=16383, NL=32768, STW=24, UNIT=64)   # NC = 2^14 - 1 (all ones = no clause)


def varint(x):
    out = []
    while x >= 128:
        out.append((x & 127) | 128)
        x >>= 7
    out.append(x)
    return out


class Solver:
    def __init__(self, nv, cfg=None):
        cfg = dict(BOARD, **(cfg or {}))
        assert 1 <= nv <= cfg["NV"]
        self.cfg = cfg
        self.nv = nv
        self.NC, self.NL, self.UNIT = cfg["NC"], cfg["NL"], cfg["UNIT"]
        self.SMAX = (1 << cfg["STW"]) - 1
        n = nv + 1
        self.va = [0] * n            # assigned
        self.vp = [0] * n            # polarity / saved phase
        self.level = [0] * n
        self.reason = [NONE] * n
        self.seen = [0] * n
        self.trail = []
        self.tlim = [0] * (n + 1)
        self.dl = 0
        self.qhead = 0
        self.head = [NONE] * (2 * n)
        # clause headers
        self.w0, self.w1, self.n0, self.n1 = [], [], [], []
        self.start, self.ln, self.lbd, self.lrn = [], [], [], []
        self.lits = []               # literal memory (the rest of every clause)
        self.ncl = 0
        self.norig = 0
        self.lorig = 0
        self.nlearnt = 0
        self.lvst = [0] * (n + 1)    # 16-bit level stamps for the LBD
        # VMTF queue: vars 1..nv enqueued in order
        self.prev = [NONE] * n
        self.next = [NONE] * n
        self.stamp = [0] * n
        for v in range(1, n):
            self.prev[v] = v - 1 if v > 1 else NONE
            self.next[v] = v + 1 if v < nv else NONE
            self.stamp[v] = v
        self.first, self.last, self.enq, self.search = 1, nv, nv, nv
        self.status = 0              # 0 ok, UNSAT, ERR_LOAD
        self.trace = []
        self.proof = []
        self.stats = dict(conflicts=0, decisions=0, props=0, restarts=0, reduces=0, learnt_lits=0)

    # ---------------------------------------------------------------- loading
    def litval(self, l):
        v = l >> 1
        if not self.va[v]:
            return None
        return self.vp[v] != (l & 1)

    def add_clause(self, lits):
        """one input clause (literal codes). Mirrors the RTL loader: invalid literal -> load
        error; duplicates dropped (first kept); tautology dropped; empty -> UNSAT; unit ->
        level-0 assignment (UNSAT if already false); else stored and watched."""
        if self.status == ERR_LOAD:
            return
        out, taut = [], False
        for l in lits:
            if l < 2 or (l >> 1) > self.nv:
                self.status = ERR_LOAD
                return
            if l in out:
                continue
            if l ^ 1 in out:
                taut = True
            out.append(l)
            if len(self.lits) + len(out) - 2 > self.NL:     # the RTL writes literals as they come
                self.status = ERR_LOAD
                return
        if taut:
            return
        if self.status == UNSAT:
            return
        if not out:
            self.status = UNSAT
            return
        if len(out) == 1:
            t = self.litval(out[0])
            if t is False:
                self.status = UNSAT
            elif t is None:
                self.assign(out[0], NONE)
            return
        if self.ncl >= self.NC:
            self.status = ERR_LOAD
            return
        self._store(out, 0, 0)
        self.norig = self.ncl
        self.lorig = len(self.lits)

    def _store(self, cl, learnt, lbd):
        c = self.ncl
        self.ncl += 1
        self.w0.append(cl[0]); self.w1.append(cl[1])
        self.start.append(len(self.lits)); self.ln.append(len(cl))
        self.lbd.append(lbd); self.lrn.append(learnt)
        self.lits.extend(cl[2:])
        self.n0.append(self.head[cl[0]]); self.head[cl[0]] = c
        self.n1.append(self.head[cl[1]]); self.head[cl[1]] = c
        return c

    def clause(self, c):
        s = self.start[c]
        return [self.w0[c], self.w1[c]] + self.lits[s:s + self.ln[c] - 2]

    # ---------------------------------------------------------------- core
    def assign(self, l, why):
        v = l >> 1
        self.va[v] = 1
        self.vp[v] = (l & 1) ^ 1
        self.level[v] = self.dl
        self.reason[v] = why
        self.trail.append(l)

    def propagate(self):
        while self.qhead < len(self.trail):
            p = self.trail[self.qhead]
            self.qhead += 1
            f = p ^ 1
            prev = NONE                          # (clause, slot) whose next points at c
            c = self.head[f]
            while c != NONE:
                k = 0 if self.w0[c] == f else 1
                nxt = self.n0[c] if k == 0 else self.n1[c]
                other = self.w1[c] if k == 0 else self.w0[c]
                if self.litval(other) is True:
                    prev, c = (c, k), nxt
                    continue
                s, found = self.start[c], NONE
                for i in range(self.ln[c] - 2):
                    if self.litval(self.lits[s + i]) is not False:
                        found = i
                        break
                if found != NONE:
                    l = self.lits[s + found]
                    self.lits[s + found] = f
                    if prev == NONE:
                        self.head[f] = nxt
                    elif prev[1] == 0:
                        self.n0[prev[0]] = nxt
                    else:
                        self.n1[prev[0]] = nxt
                    if k == 0:
                        self.w0[c] = l
                        self.n0[c] = self.head[l]
                    else:
                        self.w1[c] = l
                        self.n1[c] = self.head[l]
                    self.head[l] = c
                    c = nxt
                    continue
                if self.litval(other) is False:
                    return c
                self.assign(other, c)
                self.stats["props"] += 1
                prev, c = (c, k), nxt
        return NONE

    def cancel_until(self, bt):
        if self.dl <= bt:
            return
        lim = self.tlim[bt + 1]
        for i in range(len(self.trail) - 1, lim - 1, -1):
            v = self.trail[i] >> 1
            self.va[v] = 0
            if self.stamp[v] > self.stamp[self.search]:
                self.search = v
        del self.trail[lim:]
        self.qhead = lim
        self.dl = bt

    def analyze(self, confl):
        """-> (uip_lit, collected [(lit, level)], seen_order [vars])"""
        path, p, c = 0, NONE, confl
        idx = len(self.trail) - 1
        coll, order = [], []
        while True:
            for q in self.clause(c):
                v = q >> 1
                if p != NONE and v == (p >> 1):
                    continue
                if not self.seen[v] and self.level[v] > 0:
                    self.seen[v] = 1
                    order.append(v)
                    if self.level[v] == self.dl:
                        path += 1
                    else:
                        coll.append((q, self.level[v]))
            while not self.seen[self.trail[idx] >> 1]:
                idx -= 1
            p = self.trail[idx]
            idx -= 1
            self.seen[p >> 1] = 0
            path -= 1
            if path == 0:
                break
            c = self.reason[p >> 1]
        for q, _ in coll:
            self.seen[q >> 1] = 0
        return p ^ 1, coll, order

    def bump(self, v):
        if v == self.last:
            return
        if self.enq == self.SMAX:
            u, k = self.first, 0
            while u != NONE:
                k += 1
                self.stamp[u] = k
                u = self.next[u]
            self.enq = k
            self.trace.append(("N",))
        pv, nx = self.prev[v], self.next[v]
        if pv == NONE:
            self.first = nx
        else:
            self.next[pv] = nx
        self.prev[nx] = pv                       # nx exists: v is not last
        self.prev[v] = self.last
        self.next[v] = NONE
        self.next[self.last] = v
        self.last = v
        self.enq += 1
        self.stamp[v] = self.enq
        if not self.va[v]:
            self.search = v

    def pick(self):
        u = self.search
        while u != NONE and self.va[u]:
            u = self.prev[u]
        if u != NONE:
            self.search = u
        return u

    def reduce(self, tight):
        """tight (the memories were nearly full): glue clauses are not kept for their LBD"""
        # tight: the newer half rounded down, so every tight round drops at least one learnt
        # clause (nlearnt // 2 kept a lone learnt clause forever and the reduction never ended)
        keep_from = self.norig + (self.nlearnt + (1 if tight else 0)) // 2
        self.head = [NONE] * len(self.head)
        new, lw = self.norig, self.lorig
        old = (self.w0, self.w1, self.start, self.ln, self.lbd, self.lrn)
        w0, w1, st, ln, lbd, lrn = (list(a) for a in old)
        lits = self.lits
        self.w0, self.w1, self.start, self.ln = w0[:self.norig], w1[:self.norig], st[:self.norig], ln[:self.norig]
        self.lbd, self.lrn = lbd[:self.norig], lrn[:self.norig]
        self.n0, self.n1 = [NONE] * self.norig, [NONE] * self.norig
        newlits = lits[:self.lorig]
        for c in range(self.ncl):
            if c >= self.norig:
                cl = [w0[c], w1[c]] + lits[st[c]:st[c] + ln[c] - 2]
                if not ((lbd[c] <= 2 and not tight) or c >= keep_from):
                    self.proof += [ord("d")] + sum((varint(l) for l in cl), []) + [0]
                    continue
                self.w0.append(w0[c]); self.w1.append(w1[c]); self.start.append(lw)
                self.ln.append(ln[c]); self.lbd.append(lbd[c]); self.lrn.append(1)
                self.n0.append(NONE); self.n1.append(NONE)
                newlits.extend(cl[2:])
                lw += ln[c] - 2
                d = new
                new += 1
            else:
                d = c
            self.n0[d] = self.head[self.w0[d]]; self.head[self.w0[d]] = d
            self.n1[d] = self.head[self.w1[d]]; self.head[self.w1[d]] = d
        self.lits = newlits
        self.nlearnt = new - self.norig
        self.ncl = new

    def room(self):
        return self.ncl < self.NC and self.NL - len(self.lits) >= self.nv

    def check(self):
        for c in range(self.norig):
            if not any(self.litval(l) is True for l in self.clause(c)):
                return False
        return True

    def solve(self, limit=0, maxlearnt=2000, proof=False, stop_at=None):
        """limit: conflicts (0 = none). stop_at: a decision count at which a stop request
        arrives (tests of the stop command). -> result code"""
        self.do_proof = proof
        if self.status:
            res = self.status
            if res == UNSAT and proof:
                self.proof += [ord("a"), 0]
            return self.finish(res)
        if not self.room():
            return self.finish(UNK_MEM)
        st = self.stats
        maxl = maxlearnt
        lu, lv, rs_conf = 1, 1, 0
        last_full, nquick = None, 0
        while True:
            confl = self.propagate()
            if confl != NONE:
                st["conflicts"] += 1
                self.trace.append(("K", confl, self.dl))
                if self.dl == 0:
                    if proof:
                        self.proof += [ord("a"), 0]
                    return self.finish(UNSAT)
                uip, coll, order = self.analyze(confl)
                cur = st["conflicts"] & 0xFFFF
                lbd = 1
                self.lvst[self.dl] = cur
                bt, j = 0, NONE
                for i, (q, lev) in enumerate(coll):
                    if self.lvst[lev] != cur:
                        lbd += 1
                        self.lvst[lev] = cur
                    if lev > bt:
                        bt, j = lev, i
                lbd = min(lbd, 63)
                self.cancel_until(bt)
                for v in order:
                    self.bump(v)
                if not coll:
                    cl = [uip]
                else:
                    rest = [q for i, (q, _) in enumerate(coll) if i != j]
                    cl = [uip, coll[j][0]] + rest
                st["learnt_lits"] += len(cl)
                self.trace.append(("L", bt, lbd, tuple(cl)))
                if proof:
                    self.proof += [ord("a")] + sum((varint(l) for l in cl), []) + [0]
                if len(cl) == 1:
                    self.assign(uip, NONE)
                else:
                    c = self._store(cl, 1, lbd)
                    self.nlearnt += 1
                    self.assign(uip, c)
                if self.nlearnt >= maxl or not self.room():
                    if not self.room():
                        # the memories filled again within one restart unit of the last time:
                        # the solver would only churn (a reduction for every few conflicts)
                        # (CHURN times in a row: one quick refill alone is normal when the
                        # originals leave room for only a few learnt clauses)
                        if last_full is not None and st["conflicts"] - last_full < self.UNIT:
                            nquick += 1
                            if nquick >= CHURN:
                                return self.finish(UNK_MEM)
                        else:
                            nquick = 0
                        last_full = st["conflicts"]
                    self.cancel_until(0)
                    while True:
                        tight = not self.room()
                        self.reduce(tight)
                        st["reduces"] += 1
                        if not tight:
                            maxl += maxl >> 3
                        self.trace.append(("G", self.ncl, len(self.lits)))
                        if self.room():
                            break
                        if self.nlearnt == 0:
                            return self.finish(UNK_MEM)
                continue
            if (limit and st["conflicts"] >= limit) or (stop_at is not None and st["decisions"] >= stop_at):
                return self.finish(UNK_LIMIT)
            if st["conflicts"] - rs_conf >= lv * self.UNIT:
                self.cancel_until(0)
                rs_conf = st["conflicts"]
                if (lu & -lu) == lv:
                    lu, lv = lu + 1, 1
                else:
                    lv *= 2
                st["restarts"] += 1
                self.trace.append(("S",))
            v = self.pick()
            if v == NONE:
                return self.finish(SAT if self.check() else ERR_CHECK)
            st["decisions"] += 1
            self.dl += 1
            self.tlim[self.dl] = len(self.trail)
            self.trace.append(("D", v, self.vp[v]))
            self.assign(2 * v + (self.vp[v] ^ 1), NONE)

    def finish(self, res):
        self.result = res
        self.trace.append(("R", res))
        return res

    def model(self):
        """var -> bool for vars 1..nv (unassigned = its saved phase, as the hardware sends)"""
        return [None] + [bool(self.vp[v]) for v in range(1, self.nv + 1)]


def solve_cnf(nv, clauses, cfg=None, **kw):
    s = Solver(nv, cfg)
    for cl in clauses:
        s.add_clause([lit_code(x) for x in cl])
    s.solve(**kw)
    return s


# ------------------------------------------------------------------------ helpers
def lit_code(x):
    """DIMACS integer -> literal code"""
    return 2 * abs(x) + (x < 0)


def read_dimacs(text):
    nv, cls, cur = 0, [], []
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("%"):          # SATLIB end marker: a "0" line follows, not a clause
            break
        if not line or line[0] == "c":
            continue
        if line[0] == "p":
            nv = int(line.split()[2])
            continue
        for t in line.split():
            x = int(t)
            if x == 0:
                cls.append(cur)
                cur = []
            else:
                cur.append(x)
    if cur:
        cls.append(cur)
    return nv, cls


def write_dimacs(nv, cls):
    return "p cnf %d %d\n" % (nv, len(cls)) + "".join(" ".join(map(str, c)) + " 0\n" for c in cls)


def satisfies(cls, model):
    return all(any(model[abs(x)] == (x > 0) for x in c) for c in cls)


def parse_drat(data):
    """binary DRAT bytes -> [('a'|'d', [dimacs lits])]"""
    out, i = [], 0
    while i < len(data):
        kind = chr(data[i]); i += 1
        assert kind in "ad", "bad proof byte %d at %d" % (data[i - 1], i - 1)
        lits = []
        while True:
            x, sh = 0, 0
            while True:
                b = data[i]; i += 1
                x |= (b & 127) << sh
                sh += 7
                if b < 128:
                    break
            if x == 0:
                break
            lits.append(-(x >> 1) if x & 1 else x >> 1)
        out.append((kind, lits))
    return out


def check_drup(nv, cls, data):
    """An independent forward RUP checker (no code shared with the solver): every added clause
    must follow from the clauses so far by unit propagation, and the empty clause must be added.
    Deletions are applied. -> True if the proof shows the formula unsatisfiable."""
    from collections import Counter
    db = Counter(tuple(sorted(set(c))) for c in cls)

    def rup(clause):
        assign = {}
        for x in clause:
            if assign.get(-x) is True:
                return True
            assign[-x] = True
        active = [c for c, n in db.items() if n > 0]
        changed = True
        while changed:
            changed = False
            for c in active:
                unassigned, sat = [], False
                for x in c:
                    if assign.get(x):
                        sat = True
                        break
                    if not assign.get(-x):
                        unassigned.append(x)
                if sat:
                    continue
                if not unassigned:
                    return True
                if len(unassigned) == 1:
                    assign[unassigned[0]] = True
                    assign.pop(-unassigned[0], None)
                    if assign.get(-unassigned[0]):
                        return True
                    changed = True
        return False

    for kind, lits in parse_drat(bytes(data)):
        key = tuple(sorted(set(lits)))
        if kind == "d":
            if db[key] > 0:
                db[key] -= 1
            continue
        if not rup(lits):
            return False
        if not lits:
            return True
        db[key] += 1
    return False


def random_ksat(nv, ncl, k=3, seed=0):
    r = random.Random(seed)
    return [[v if r.random() < 0.5 else -v for v in r.sample(range(1, nv + 1), k)] for _ in range(ncl)]


def ref_solve(nv, cls):
    """an independent solver: pysat (CaDiCaL / MiniSat) if installed, else picosat binary"""
    try:
        from pysat.solvers import Solver as PS
        with PS(name="cadical153", bootstrap_with=cls) as s:
            return s.solve()
    except ImportError:
        import subprocess
        r = subprocess.run(["picosat"], input=write_dimacs(nv, cls), capture_output=True, text=True)
        return r.returncode == 10


if __name__ == "__main__":
    import time
    t0 = time.time()
    n_sat = n_unsat = 0
    for seed in range(60):
        nv = 20 + seed % 40
        cls = random_ksat(nv, int(nv * 4.26), seed=seed)
        cfg = dict(NV=64, NC=4096, NL=8192, STW=10, UNIT=8)
        s = solve_cnf(nv, cls, cfg, proof=True, maxlearnt=40)
        want = ref_solve(nv, cls)
        if s.result == SAT:
            assert want and satisfies(cls, s.model()), seed
            n_sat += 1
        else:
            assert s.result == UNSAT and not want, (seed, s.result)
            assert check_drup(nv, cls, s.proof), seed
            n_unsat += 1
    print("random 3-SAT: %d SAT, %d UNSAT, all agree with the reference; proofs check (%.1f s)"
          % (n_sat, n_unsat, time.time() - t0))
    # SATLIB files (uf20-91 ...) end with "%" and then "0": the end, not an empty clause
    assert read_dimacs("p cnf 3 2\n1 -2 3 0\n-1 2 0\n%\n0\n\n") == (3, [[1, -2, 3], [-1, 2]])
