"""Step 3: placement by simulated annealing.

Every BLE gets a slot (x, y, k) in the grid; every port bit sits on the pad its pin constraint
names (no constraint is an error, as in Vivado's "unconstrained I/O" check). The placer starts
from a random placement and keeps proposing moves: take a BLE, pick a slot near it, swap. A move
that shortens the wiring is always taken; one that lengthens it is taken with probability
exp(-delta/T). The temperature T starts high (almost anything goes, the placement can escape
bad corners) and falls as the acceptance rate falls; the range of a move shrinks with it so that
late moves are small local tweaks. This is VPR's schedule (Betz and Rose, 1997).

Wiring is estimated per net by its bounding box: the half-perimeter of the smallest rectangle
around all its terminals, times a factor that grows with the number of terminals (a bounding box
understates the wire a many-terminal net needs).
"""
import math
import random

from device import DX, DY
from synth import FlowError

# VPR's crossing-count correction q(n) for n terminals (Cheng 1994), n = 1..50
_Q = [1.0, 1.0, 1.0, 1.0828, 1.1536, 1.2206, 1.2823, 1.3385, 1.3991, 1.4493, 1.4974, 1.5455, 1.5937,
      1.6418, 1.6899, 1.7304, 1.7709, 1.8114, 1.8519, 1.8924, 1.9288, 1.9652, 2.0015, 2.0379, 2.0743,
      2.1061, 2.1379, 2.1698, 2.2016, 2.2334, 2.2646, 2.2958, 2.3271, 2.3583, 2.3895, 2.4187, 2.4479,
      2.4772, 2.5064, 2.5356, 2.5610, 2.5864, 2.6117, 2.6371, 2.6625, 2.6887, 2.7148, 2.7410, 2.7671, 2.7933]


def q(n):
    return _Q[n] if n < len(_Q) else 2.7933 + 0.02616 * (n - 50)


def read_pins(path_or_text):
    """Pin constraints: lines 'set_io <port bit> <board pin>' ('#' starts a comment)."""
    text = path_or_text
    if '\n' not in text and not text.startswith('set_io'):
        text = open(text).read()
    pins = {}
    for ln in text.splitlines():
        ln = ln.split('#')[0].strip()
        if not ln:
            continue
        w = ln.split()
        if len(w) != 3 or w[0] != 'set_io':
            raise FlowError(f'pin file: cannot read "{ln}" (want: set_io <port> <pin>)')
        pins[w[1]] = w[2]
    return pins


class Placement:
    def __init__(self, dev, packed, pins, board, seed=1):
        self.dev, self.p = dev, packed
        self.rng = random.Random(seed)
        nble = len(packed.bles)
        cap = dev.NX * dev.NY * dev.N
        if nble > cap:
            raise FlowError(f'design needs {nble} BLEs, the fabric has {cap}')
        # pads
        self.pad = {}
        used = {}
        for port in list(packed.inputs) + list(packed.outputs):
            if port not in pins:
                raise FlowError(f'port {port} has no pin constraint (set_io {port} <pin>)')
            pin = pins[port]
            if pin not in board:
                raise FlowError(f'port {port}: no board pin called {pin}')
            want = 'in' if port in packed.inputs else 'out'
            if board[pin][0] != want:
                raise FlowError(f'port {port} is an {"input" if want == "in" else "output"} but pin {pin} is an {board[pin][0]}put')
            if pin in used:
                raise FlowError(f'pin {pin} given to both {used[pin]} and {port}')
            used[pin] = port
            self.pad[port] = board[pin][1]
        # nets as lists of terminals: ('ble', i) or ('pad', port)
        self.nets = []
        self.ble_nets = [[] for _ in range(nble)]
        for n, info in packed.nets.items():
            terms = []
            src = info['src']
            terms.append(('ble', src[1]) if src[0] == 'ble' else ('pad', src[1]))
            for s in info['sinks']:
                t = ('ble', s[1]) if s[0] == 'pin' else ('pad', s[1])
                if t not in terms:
                    terms.append(t)
            ni = len(self.nets)
            self.nets.append((n, terms))
            for t in terms:
                if t[0] == 'ble' and ni not in self.ble_nets[t[1]]:
                    self.ble_nets[t[1]].append(ni)
        # random initial placement
        slots = [(x, y, k) for y in range(dev.NY) for x in range(dev.NX) for k in range(dev.N)]
        self.rng.shuffle(slots)
        self.loc = slots[:nble]
        self.occ = {s: None for s in slots}
        for i, s in enumerate(self.loc):
            self.occ[s] = i

    def pad_xy(self, port):
        s, x, y, _ = self.dev.pad_loc(self.pad[port])
        return x + DX[s], y + DY[s]

    def term_xy(self, t):
        if t[0] == 'ble':
            x, y, _ = self.loc[t[1]]
            return x, y
        return self.pad_xy(t[1])

    def net_cost(self, ni):
        terms = self.nets[ni][1]
        xs, ys = zip(*(self.term_xy(t) for t in terms))
        return (max(xs) - min(xs) + 1 + max(ys) - min(ys) + 1) * q(len(terms))

    def total(self):
        return sum(self.net_cost(i) for i in range(len(self.nets)))

    def anneal(self, effort=1.0, log=None):
        dev, rng = self.dev, self.rng
        nble = len(self.loc)
        if nble < 2 or not self.nets:
            return self.total()
        cost = [self.net_cost(i) for i in range(len(self.nets))]
        tot = sum(cost)
        rlim = float(max(dev.NX, dev.NY))
        moves = max(20, int(effort * 10 * nble ** (4 / 3)))

        def try_move(T):
            nonlocal tot
            i = rng.randrange(nble)
            x, y, _ = self.loc[i]
            r = max(1, int(rlim))
            nx = min(dev.NX - 1, max(0, x + rng.randint(-r, r)))
            ny = min(dev.NY - 1, max(0, y + rng.randint(-r, r)))
            dst = (nx, ny, rng.randrange(dev.N))
            if dst == self.loc[i]:
                return None
            j = self.occ[dst]
            src = self.loc[i]
            aff = set(self.ble_nets[i]) | (set(self.ble_nets[j]) if j is not None else set())
            old = sum(cost[a] for a in aff)
            self.loc[i] = dst
            if j is not None:
                self.loc[j] = src
            new_c = {a: self.net_cost(a) for a in aff}
            delta = sum(new_c.values()) - old
            if delta <= 0 or (T > 0 and rng.random() < math.exp(-delta / T)):
                self.occ[dst], self.occ[src] = i, j
                for a, c in new_c.items():
                    cost[a] = c
                tot += delta
                return True, delta
            self.loc[i] = src
            if j is not None:
                self.loc[j] = dst
            return False, delta

        # starting temperature: 20 x the standard deviation of the cost over random moves
        ds = []
        for _ in range(nble):
            r = try_move(float('inf'))
            if r:
                ds.append(tot)
        mean = sum(ds) / max(1, len(ds))
        T = 20 * math.sqrt(sum((d - mean) ** 2 for d in ds) / max(1, len(ds))) + 1e-9
        it = 0
        while True:
            acc = 0
            for _ in range(moves):
                r = try_move(T)
                if r and r[0]:
                    acc += 1
            rate = acc / moves
            if rate > 0.96:
                a = 0.5
            elif rate > 0.8:
                a = 0.9
            elif rate > 0.15:
                a = 0.95
            else:
                a = 0.8
            if log:
                log(f'  T={T:9.4f} cost={tot:9.2f} accept={rate:5.2f} range={rlim:4.1f}')
            T *= a
            rlim = min(float(max(dev.NX, dev.NY)), max(1.0, rlim * (1 - 0.44 + rate)))
            it += 1
            if T < 0.005 * tot / len(self.nets) or it > 400:
                break
        # final greedy pass at T = 0
        for _ in range(moves):
            try_move(0)
        return sum(self.net_cost(i) for i in range(len(self.nets)))
