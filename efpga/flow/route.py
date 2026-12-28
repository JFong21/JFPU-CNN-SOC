"""Step 4: routing with PathFinder (McMurchie and Ebeling, 1995).

The routing resources form a graph. Its nodes are the things one net can own: every wire (the
output of one wire mux), every BLE input pin, every BLE output and every input pad. An edge
a -> b means "b's mux can select a". Routing a net = choosing a tree in this graph from the net's
source to all its sinks; the bitstream then sets each mux on the tree to select its parent.

Two nets may not share a node. PathFinder starts by routing every net as if it were alone,
letting nets overlap, and then makes overlap more expensive each iteration: a node's cost is
(base + history) * (1 + pres_fac * overuse). pres_fac grows every iteration, and history grows
for every node still overused at the end of an iteration, so nets that have other options move
away and the net that really needs a contested wire keeps it. Every net is ripped up and routed
again each iteration, until no node is overused.

Each net is routed sink by sink, nearest first, with A*: a search that starts from every node
already in the net's tree (so later sinks branch off the existing tree) and is guided by the
Manhattan distance to the sink.
"""
import heapq

from device import DX, DY
from synth import FlowError


class RRGraph:
    def __init__(self, dev):
        self.dev = dev
        NX, NY, W, N, K = dev.NX, dev.NY, dev.W, dev.N, dev.K
        self.nwire = NX * NY * 4 * W
        self.nipin = NX * NY * N * K
        self.nble = NX * NY * N
        self.base_ipin = self.nwire
        self.base_ble = self.base_ipin + self.nipin
        self.base_pad = self.base_ble + self.nble
        self.n = self.base_pad + dev.npad
        self.fanout = [[] for _ in range(self.n)]
        self.fanin = [None] * self.n         # mux node -> its source list (node ids, None = const)
        self.xy = [None] * self.n            # where a node "is" for the A* estimate
        for y in range(NY):
            for x in range(NX):
                for d in range(4):
                    srcs = [self.node(s) for s in dev.omux_sources(x, y, d)]
                    for t in range(W):
                        w = self.wire(x, y, d, t)
                        self.fanin[w] = srcs
                        self.xy[w] = (x + DX[d], y + DY[d])
                        for s in srcs:
                            if s is not None:
                                self.fanout[s].append(w)
                isrcs = [self.node(s) for s in dev.imux_sources(x, y)]
                for k in range(N):
                    self.xy[self.ble(x, y, k)] = (x, y)
                    for j in range(K):
                        ip = self.ipin(x, y, k, j)
                        self.fanin[ip] = isrcs
                        self.xy[ip] = (x, y)
                        for s in isrcs:
                            if s is not None:
                                self.fanout[s].append(ip)
        for p in range(dev.npad):
            s, x, y, _ = dev.pad_loc(p)
            self.xy[self.base_pad + p] = (x + DX[s], y + DY[s])

    def wire(self, x, y, d, t):
        return ((y * self.dev.NX + x) * 4 + d) * self.dev.W + t

    def ipin(self, x, y, k, j):
        return self.base_ipin + ((y * self.dev.NX + x) * self.dev.N + k) * self.dev.K + j

    def ble(self, x, y, k):
        return self.base_ble + (y * self.dev.NX + x) * self.dev.N + k

    def pad(self, p):
        return self.base_pad + p

    def node(self, s):
        if s[0] == 'const':
            return None
        if s[0] == 'wire':
            return self.wire(*s[1:])
        if s[0] == 'ble':
            return self.ble(*s[1:])
        return self.pad(s[1])

    def kind(self, n):
        if n < self.base_ipin:
            return 'wire'
        if n < self.base_ble:
            return 'ipin'
        if n < self.base_pad:
            return 'ble'
        return 'pad'

    def wire_loc(self, n):
        t = n % self.dev.W
        n //= self.dev.W
        d = n % 4
        n //= 4
        return n % self.dev.NX, n // self.dev.NX, d, t

    def name(self, n):
        k = self.kind(n)
        if k == 'wire':
            x, y, d, t = self.wire_loc(n)
            return f'wire ({x},{y}) {"NESW"[d]}{t}'
        if k == 'ipin':
            i = n - self.base_ipin
            j = i % self.dev.K
            i //= self.dev.K
            kk = i % self.dev.N
            i //= self.dev.N
            return f'in ({i % self.dev.NX},{i // self.dev.NX}).{kk}.{j}'
        if k == 'ble':
            i = n - self.base_ble
            kk = i % self.dev.N
            i //= self.dev.N
            return f'ble ({i % self.dev.NX},{i // self.dev.NX}).{kk}'
        return f'pad {n - self.base_pad}'


def route_nets(rr, place, max_iter=60, log=None):
    """-> {net: {node: parent node or None}} routing trees, or FlowError if it doesn't converge."""
    dev, p = place.dev, place.p
    # terminals as RR nodes
    jobs = []
    for n, info in p.nets.items():
        src = info['src']
        if src[0] == 'ble':
            x, y, k = place.loc[src[1]]
            s = rr.ble(x, y, k)
        else:
            s = rr.pad(place.pad[src[1]])
        sinks = []
        for sk in info['sinks']:
            if sk[0] == 'pin':
                x, y, k = place.loc[sk[1]]
                sinks.append(rr.ipin(x, y, k, sk[2]))
            else:
                ps, x, y, t = dev.pad_loc(place.pad[sk[1]])
                sinks.append(rr.wire(x, y, ps, t))      # the wire leaving the grid onto that pad
        jobs.append((n, s, sinks))
    occ = [0] * rr.n
    hist = [0.0] * rr.n
    base = [1.0 if rr.kind(i) == 'wire' else 0.95 for i in range(rr.n)]
    trees = {}
    pres_fac = 0.5
    for it in range(1, max_iter + 1):
        for n, s, sinks in jobs:
            if n in trees:
                for node in trees[n]:
                    occ[node] -= 1
            tree = route_one(rr, s, sinks, occ, hist, base, pres_fac)
            if tree is None:
                raise FlowError(f'net {p.net_names.get(n, n)} cannot reach one of its sinks')
            trees[n] = tree
            for node in tree:
                occ[node] += 1
        over = [i for i in range(rr.n) if occ[i] > 1]
        used = sum(1 for i in range(rr.nwire) if occ[i] > 0)
        if log:
            log(f'  iteration {it:2d}: {len(over)} overused nodes, {used} wires used, pres_fac {pres_fac:.2f}')
        if not over:
            return trees, it
        for i in over:
            hist[i] += 0.3 * (occ[i] - 1)
        pres_fac *= 1.6
    raise FlowError(f'routing did not converge in {max_iter} iterations '
                    f'({len(over)} wires still wanted by two nets): the design is too dense for '
                    f'{dev.W} wires per tile side')


def route_one(rr, src, sinks, occ, hist, base, pres_fac):
    tree = {src: None}
    tx = rr.xy
    remaining = sorted(set(sinks), key=lambda t: abs(tx[t][0] - tx[src][0]) + abs(tx[t][1] - tx[src][1]))
    for tgt in remaining:
        if tgt in tree:
            continue
        gx, gy = tx[tgt]
        best = {}
        prev = {}
        pq = []
        for node in tree:
            if rr.kind(node) == 'ipin':
                continue
            best[node] = 0.0
            hx, hy = tx[node]
            heapq.heappush(pq, (abs(hx - gx) + abs(hy - gy), 0.0, node))
        found = False
        while pq:
            f, g, u = heapq.heappop(pq)
            if g > best.get(u, 1e30):
                continue
            if u == tgt:
                found = True
                break
            for v in rr.fanout[u]:
                if rr.base_ipin <= v < rr.base_ble and v != tgt:
                    continue                    # never route through someone else's input pin
                if v in tree:
                    continue
                pres = 1.0 + pres_fac * max(0, occ[v] + 1 - 1)
                c = g + (base[v] + hist[v]) * pres
                if c < best.get(v, 1e30):
                    best[v] = c
                    prev[v] = u
                    vx, vy = tx[v]
                    heapq.heappush(pq, (c + abs(vx - gx) + abs(vy - gy), c, v))
        if not found:
            return None
        v = tgt
        path = []
        while v not in tree:
            path.append(v)
            v = prev[v]
        for node in reversed(path):
            tree[node] = v
            v = node
    return tree
