#!/usr/bin/env python3
"""Channel dependency graph of the mesh: is it free of cycles? (docs/learn/66)

    python3 manycore/formal/cdg.py            every mesh from 1x1 to 16x16
    python3 manycore/formal/cdg.py --both     a router that may go X first or Y first (all turns): finds a cycle

A wormhole packet holds the link it is on while it waits for the next one. If the links could
be held in a circle, each packet waiting for the next one's link, the network would lock up
forever (deadlock). Dally and Seitz: if the graph whose nodes are links, with an edge a -> b
whenever some packet can hold a and wait for b, has no cycle, that can't happen.

Which waits are possible comes from the router's proven contract (formal/router.sby):
 - a header arriving on an input obeys E3 (it only comes from the side XY routing sends it from),
 - it leaves by spec_route (G2).
So for every router and every input, every destination E3 allows gives one (input -> output)
turn. This script builds the graph from exactly those rules and looks for a cycle. Ejection
links (to the local port) are the ends of the graph: the one assumption (the tiles keep
reading) is what makes them always move eventually.
"""
import sys

L, N, E, S, Wp = 0, 1, 2, 3, 4
NAMES = "LNESW"


def spec_route(dx, dy, x, y, yx=False):
    if yx:
        if dy > y: return S
        if dy < y: return N
        if dx > x: return E
        if dx < x: return Wp
        return L
    if dx > x: return E
    if dx < x: return Wp
    if dy > y: return S
    if dy < y: return N
    return L


def routes(dx, dy, x, y, both=False):
    """the outputs a header may take: XY's one, or with both also YX's"""
    r = {spec_route(dx, dy, x, y)}
    if both:
        r.add(spec_route(dx, dy, x, y, yx=True))
    return r


def allowed(p, dx, dy, x, y, yx=False):
    """E3: may a header for (dx, dy) arrive at (x, y) on input p? (by the upstream router's
    own spec_route; this is exactly what the router harness assumes in the XY case)"""
    if p == L:
        return True
    # the upstream router and the port it sent from
    ux, uy, up = {N: (x, y - 1, S), S: (x, y + 1, N), E: (x + 1, y, Wp), Wp: (x - 1, y, E)}[p]
    return up in routes(dx, dy, ux, uy, yx)


def graph(w, h, yx=False):
    def ok(x, y): return 0 <= x < w and 0 <= y < h
    edges = {}
    for y in range(h):
        for x in range(w):
            for p in range(5):
                if p == N and y == 0 or p == S and y == h - 1 or p == E and x == w - 1 or p == Wp and x == 0:
                    continue
                # the link a packet came in on: injection at (x,y), or the neighbour's link into us
                a = ("inj", x, y) if p == L else ("in", x, y, p)
                for dy in range(h):
                    for dx in range(w):
                        if not allowed(p, dx, dy, x, y, yx):
                            continue
                        for o in routes(dx, dy, x, y, yx):
                          if o == L:
                            b = ("ej", x, y)
                          else:
                            nx, ny, np_ = {N: (x, y - 1, S), S: (x, y + 1, N), E: (x + 1, y, Wp), Wp: (x - 1, y, E)}[o]
                            assert ok(nx, ny), "route leaves the mesh"
                            b = ("in", nx, ny, np_)
                          edges.setdefault(a, set()).add(b)
    return edges


def find_cycle(edges):
    color, stack = {}, []

    def dfs(u):
        color[u] = 1
        stack.append(u)
        for v in edges.get(u, ()):
            if color.get(v) == 1:
                return stack[stack.index(v):] + [v]
            if not color.get(v):
                c = dfs(v)
                if c:
                    return c
        stack.pop()
        color[u] = 2
        return None

    for u in list(edges):
        if not color.get(u):
            c = dfs(u)
            if c:
                return c
    return None


def main():
    yx = "--both" in sys.argv
    sys.setrecursionlimit(100000)
    worst = None
    for w in range(1, 17):
        for h in range(1, 17):
            c = find_cycle(graph(w, h, yx))
            if c:
                worst = worst or (w, h, c)
    if worst:
        w, h, c = worst
        print("CYCLE in %dx%d: %s" % (w, h, " -> ".join(str(t) for t in c)))
        sys.exit(1)
    print("no cycle in any mesh from 1x1 to 16x16: XY wormhole routing can't deadlock")


if __name__ == "__main__":
    main()
