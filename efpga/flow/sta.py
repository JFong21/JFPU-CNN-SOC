"""Step 5: static timing analysis of the routed design.

Every element on a path has a delay (device.Delays): a wire mux hop, a BLE input mux, the LUT.
Arrival times are pushed forward from the start points (flip-flop outputs, input pads) through
the routed trees and the LUTs, in topological order, to the end points (flip-flop inputs,
output pads). The slowest start-to-flip-flop path sets the fabric's clock period; the loader
then runs the fabric's flip-flops once every `div` host clocks, div >= period x margin / 10 ns
(device.Device.margin: the delays are a fit to Vivado's, not a bound).

Paths that end at an output pad (LEDs, display) are reported but do not limit the clock: the
board's eyes are slow.
"""
import math

from synth import FlowError


def analyze(dev, rr, place, trees):
    D = dev.delays
    p = place.p
    nb = len(p.bles)
    # arrival at each sink of each net, relative to the net source's arrival
    # net source arrival: BLE output -> ble_arr[i] (clk_q if ff), input pad -> pad_in
    net_of_src = {}
    for n, info in p.nets.items():
        net_of_src[n] = info['src']
    # hops from the net source to every node in its tree
    hop_delay = {}
    for n, tree in trees.items():
        dl = {}

        def delay_to(node):
            if node in dl:
                return dl[node]
            par = tree[node]
            if par is None:
                dl[node] = (0.0, (0, 0))
            else:
                k = rr.kind(node)
                pd, (nw, ni) = delay_to(par)
                dl[node] = (pd + D.wire, (nw + 1, ni)) if k == 'wire' else (pd + D.ipin, (nw, ni + 1))
            return dl[node]
        for node in tree:
            delay_to(node)
        hop_delay[n] = dl

    def sink_node(sk):
        if sk[0] == 'pin':
            x, y, k = place.loc[sk[1]]
            return rr.ipin(x, y, k, sk[2])
        s, x, y, t = dev.pad_loc(place.pad[sk[1]])
        return rr.wire(x, y, s, t)

    # BLE input arrival needs the arrival at the net's source: topological order over BLEs
    # whose output is combinational (ff=False)
    deps = {i: [] for i in range(nb)}
    net_in_of = {}
    for n, info in p.nets.items():
        for sk in info['sinks']:
            if sk[0] == 'pin':
                net_in_of.setdefault(sk[1], []).append((n, sk))
    for i, ins in net_in_of.items():
        for n, _ in ins:
            src = p.nets[n]['src']
            if src[0] == 'ble' and not p.bles[src[1]].ff:
                deps[i].append(src[1])
    order, state = [], [0] * nb
    for i in range(nb):
        if state[i]:
            continue
        stack = [(i, iter(deps[i]))]
        state[i] = 1
        while stack:
            u, itr = stack[-1]
            nxt = next(itr, None)
            if nxt is None:
                stack.pop()
                state[u] = 2
                order.append(u)
            elif state[nxt] == 1:
                raise FlowError(f'combinational loop through {p.bles[nxt].name}')
            elif state[nxt] == 0:
                state[nxt] = 1
                stack.append((nxt, iter(deps[nxt])))
    src_arr = {}           # net -> (arrival at source, path list)
    for n, info in p.nets.items():
        if info['src'][0] == 'in':
            src_arr[n] = (D.pad_in, [f'pad {info["src"][1]}'], (0, 1, 0, 0, 0))
    for b in p.bles:
        if b.ff:
            src_arr[b.out] = (D.clk_q, [f'{D.clk_q:6.1f}  FF {b.name} Q'], (1, 0, 0, 0, 0))
    lut_arr = [None] * nb
    for i in order:
        b = p.bles[i]
        best = (0.0, ['const'], (0, 0, 0, 0, 0))
        for n, sk in net_in_of.get(i, []):
            a, path, c = src_arr[n]
            h, (nw, ni) = hop_delay[n][sink_node(sk)]
            t = a + h
            if t > best[0]:
                best = (t, path + [f'{t:6.1f}  route to {b.name} in{sk[2]}'],
                        (c[0], c[1], c[2] + nw, c[3] + ni, c[4]))
        la = best[0] + D.lut
        c = best[2]
        lut_arr[i] = (la, best[1] + [f'{la:6.1f}  LUT {b.name}'], (c[0], c[1], c[2], c[3], c[4] + 1))
        if not b.ff:
            src_arr[b.out] = lut_arr[i]
    # end points
    reg = (0.0, [])
    out = (0.0, [])
    for i, b in enumerate(p.bles):
        if b.ff:
            t = lut_arr[i][0] + D.setup
            if t > reg[0]:
                reg = (t, lut_arr[i][1] + [f'{t:6.1f}  FF {b.name} D (setup)'])
    for n, info in p.nets.items():
        for sk in info['sinks']:
            if sk[0] == 'out':
                a, path, _ = src_arr[n]
                t = a + hop_delay[n][sink_node(sk)][0] + D.pad_out
                if t > out[0]:
                    out = (t, path + [f'{t:6.1f}  pad {sk[1]}'])
    host = 1000.0 / dev.host_mhz
    # the divider covers the estimate times dev.margin (the estimate is a fit to Vivado's
    # post-route delays, not a bound; see device.Delays), in whole host clocks
    budget = reg[0] * dev.margin
    div = max(dev.div_min, math.ceil(budget / host - 1e-9)) if reg[0] > 0 else dev.div_min
    hops = {n: max((sum(1 for _ in _walk(t, k)) for k in t), default=0) for n, t in trees.items()}
    # arrival at every used BLE's LUT output (its flip-flop's D, before setup), by placed location:
    # scripts/fabric_sta.tcl compares these with Vivado's, endpoint by endpoint
    # (ns, uses its flip-flop, counts of clk_q, pad_in, wire, ipin and lut on the slowest path to it)
    ends = {tuple(place.loc[i]): (lut_arr[i][0], p.bles[i].ff, lut_arr[i][2])
            for i in range(nb) if lut_arr[i] is not None}
    return {'period_ns': reg[0], 'reg_path': reg[1], 'out_ns': out[0], 'out_path': out[1],
            'ends': ends, 'budget_ns': budget,
            'div': div, 'fabric_mhz': dev.host_mhz / div,
            'fmax_mhz': (1000.0 / reg[0]) if reg[0] > 0 else None,
            'max_hops': max(hops.values(), default=0)}


def _walk(tree, node):
    while tree[node] is not None:
        yield node
        node = tree[node]
