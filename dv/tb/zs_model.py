"""Cycle model of accel_engine's zero skipping (ZSKIP, MODE[5]), for the tests and the study.

zs_run_cycles(x, L) gives the exact RUN_CYCLES of one BIG/PIPE run (weights in block RAM, or
DDR2, given each BIAS's weight stall). It walks the same slots the RTL's row reader reads and plays
the reader, its 4-stage pipeline, the FIFO and the feeder cycle by cycle, as written in
rtl/accel/accel_engine.sv (g_zs). With zs=False it must give the PIPE formula.

L: dict(H, W, C, KH, KW, Cout, st2, pad) as in dv/tests/test_accel_big.py; x int8 [C][H][W].
"""
import numpy as np

ZD = 8            # FIFO entries (accel_engine ZD)
PIPE_LAT = 5      # issue -> slot visible at the FIFO head (3 read stages, cut/test, write)


def out_shape(L):
    st = 2 if L['st2'] else 1
    return (L['H'] + 2 * L['pad'] - L['KH']) // st + 1, (L['W'] + 2 * L['pad'] - L['KW']) // st + 1


def nonzero_cycles(x, L):
    """-> bool [Ho][tiles_x][C][KH][KW]: feed cycle (c, r, s) of output tile (y, x0) reads at
    least one non-zero byte in its valid lanes (padding and lanes past the row end read 0)."""
    st = 2 if L['st2'] else 1
    pad, KH, KW = L['pad'], L['KH'], L['KW']
    Ho, Wo = out_shape(L)
    ntx = (Wo + 7) // 8
    Wl = ntx * 8
    C, H, W = x.shape
    Hp, Wp = (Ho - 1) * st + KH, (Wl - 1) * st + KW
    nz = np.zeros((C, max(Hp, H + pad), max(Wp, W + pad)), dtype=bool)
    nz[:, pad:pad + H, pad:pad + W] = x != 0
    out = np.empty((Ho, ntx, C, KH, KW), dtype=bool)
    for r in range(KH):
        for s in range(KW):
            g = nz[:, r:r + (Ho - 1) * st + 1:st, s:s + (Wl - 1) * st + 1:st].copy()   # [C][Ho][Wl]
            g[:, :, Wo:] = False
            out[:, :, :, r, s] = g.reshape(C, Ho, ntx, 8).any(axis=3).transpose(1, 2, 0)
    return out


def slots(x, L, cols, zs=True):
    """The reader's slots in issue order, as (first, nt, end, n_cycles): n_cycles is how many
    of its 1..3 cycles the feeder issues (all of them with zs off). One tile's slot list is
    the same for every nt."""
    KW = L['KW']
    step = 2 if L['st2'] else 3
    Ho, Wo = out_shape(L)
    n_nt = (L['Cout'] + cols - 1) // cols
    if zs:
        nzc = nonzero_cycles(x, L)                     # [Ho][ntx][C][KH][KW]
    else:
        ntx = (Wo + 7) // 8
        nzc = np.ones((Ho, ntx, L['C'], L['KH'], KW), dtype=bool)
    groups = [list(range(s0, min(s0 + step, KW))) for s0 in range(0, KW, step)]
    per = np.stack([nzc[..., g].sum(axis=-1) for g in groups], axis=-1)   # [Ho][ntx][C][KH][slots]
    tiles = per.reshape(per.shape[0] * per.shape[1], -1)
    out = []
    for nt in range(n_nt):
        for t in tiles:
            out.append((True, nt, False, int(t[0])))
            out.extend((False, nt, False, int(v)) for v in t[1:])
    out.append((True, n_nt, True, 0))
    return out


def feed_cycles(sl, cols, p_min, trace=None, stalls=None):
    """Cycles from the first BIAS cycle to the PUSH cycle, playing the RTL cycle by cycle.
    stalls (DDR2 weights): per BIAS, in order, the cycles it waits for its weight block at
    bcnt == cols (the engine's wwait cycles between two wtake pulses)."""
    stalls = list(stalls or [])
    n_bias, wait = 0, (stalls[0] if stalls else 0)
    n = len(sl)
    bias_len = cols + 1
    pipe = {}                  # issue cycle -> slot index
    fifo = []                  # slot indices, visible
    pending = []               # (cycle it becomes visible, slot index)
    z_used, p_idx = 0, 0
    st, bcnt, nt = 'BIAS', 0, 0
    done, pcnt, have_prev = 0, 0, False
    t = 0
    while True:
        # combinational: reader issue, stage 4, feeder
        issue = p_idx < n and z_used < ZD
        s4 = pipe.pop(t - 4, None)
        push = drop = False
        if s4 is not None:
            first, _, end, nc = sl[s4]
            push = end or first or nc > 0
            drop = not push
        pop = first_issue = feed = False
        nxt = st
        if st == 'BIAS':
            if bcnt == cols and wait > 0:       # wwait: the weight block isn't there yet
                wait -= 1
            else:
                if bcnt == cols:
                    nxt = 'FEED'
                    n_bias += 1
                    wait = stalls[n_bias] if n_bias < len(stalls) else 0
                bcnt += 1
        elif st == 'FEED' and fifo:
            first, hnt, end, nc = sl[fifo[0]]
            tile_start = first and done == 0
            may = (not have_prev) or pcnt >= p_min
            if end:
                if may:
                    pop = True
                    return t + 1
            elif tile_start and hnt != nt:
                if may:
                    nt += 1
                    bcnt = 0
                    nxt = 'BIAS'
            elif (not tile_start) or may:
                if tile_start:
                    first_issue = True
                    have_prev = True
                done += 1
                feed = True
                if done >= nc:          # the last non-zero cycle (or the one zero cycle)
                    pop = True
        if trace is not None:
            trace.append((st, int(issue and not sl[p_idx][2]), int(feed), int(first_issue or nxt == 'PUSH' and False)))
        # registered updates
        if issue:
            pipe[t] = p_idx
            p_idx += 1
        if push:
            pending.append((t + 1, s4))
        if pop:
            fifo.pop(0)
            done = 0
        z_used += int(issue) - int(pop) - int(drop)
        pcnt = 1 if first_issue else min(pcnt + 1, 127)
        st = nxt
        t += 1
        while pending and pending[0][0] <= t:
            fifo.append(pending.pop(0)[1])


def pipe_cycles(L, cols):
    """The PIPE formula (dv/tests/test_accel_big.py cycles())."""
    Ho, Wo = out_shape(L)
    K = L['C'] * L['KH'] * L['KW']
    p_min = max(cols, 4 + 8 - 1)
    n_nt, tiles = (L['Cout'] + cols - 1) // cols, Ho * ((Wo + 7) // 8)
    return 11 + n_nt * (cols + 2 + tiles * max(K, p_min)) + 1 + 4 + 8 + cols


def zs_run_cycles(x, L, cols, zs=True, stalls=None):
    """RUN_CYCLES of the run; stalls: see feed_cycles (None: no weight stalls)."""
    p_min = max(cols, 4 + 8 - 1)
    # START -> first BIAS: 11 cycles; PUSH -> DONE: the delay line, the last drain, FLUSH
    return 11 + feed_cycles(slots(x, L, cols, zs), cols, p_min, stalls=stalls) + 1 + 4 + 8 + cols
