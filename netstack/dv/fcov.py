"""Functional coverage for the netstack, as plain-Python covergroups (same scheme as the SoC's
dv/tb/fcov.py: every bin is named up front in ALL_BINS, so a hole is a bin with a zero count).

Bins are sampled from the RTL by a monitor coroutine (sampler(stack)), not declared by the
tests, so a bin only closes when the hardware really did the thing:

    rx    rmii_rx / net_rx: each frame verdict and kind, why an accepted frame was dropped,
          the slot it went to, both slots full, a carrier that dropped in the preamble, a
          jabber frame (byte counter saturated)
    eng   net_engine: every FSM transition the code has (Verilator 5.020 has no FSM coverage),
          which received frame the scheduler picked (ARP / older / the newer one overtaking a
          held UDP datagram), the app's paths (send, broadcast, each ARP try, give up, yield to
          a waiting frame, a stalled or over-long payload, an ARP reply learned before asking
          again), a frame waiting in SEND for rmii_tx, the app stalling a delivery, the UDP
          checksum that is sent as FFFF, and the ARP cache (new entry, refresh, replace,
          rejected address)

Each run writes build/fcov/<NAME>.json; scripts/func_report.py (the SoC's, with
--model netstack/dv/fcov.py) merges them.
"""
import atexit
import collections
import json
import os

import cocotb
from cocotb.triggers import FallingEdge, ReadOnly

ENG_ST = ['IDLE', 'HDR', 'COPY', 'PAY', 'PATCH', 'SEND', 'DELIV_F', 'DELIV_V', 'SINK']
# every transition the FSM can make (IDLE>IDLE is the ARP reply that is only learned)
ENG_TRANS = ['IDLE>PAY', 'IDLE>SINK', 'IDLE>HDR', 'IDLE>DELIV_F', 'HDR>COPY', 'HDR>PATCH',
             'HDR>SEND', 'COPY>PATCH', 'PAY>HDR', 'PATCH>SEND', 'SEND>IDLE', 'DELIV_F>DELIV_V',
             'DELIV_V>DELIV_F', 'DELIV_V>IDLE', 'SINK>IDLE']
KINDS = {1: 'arp_req', 2: 'arp_rep', 3: 'icmp', 4: 'udp'}


def _bins():
    b = ['rx:ok', 'rx:bad_fcs', 'rx:pre_abort', 'rx:jabber', 'rx:both_pending']
    b += [f'rx:kind:{k}' for k in KINDS.values()]
    b += ['rx:arp:bcast', 'rx:arp:unicast']
    b += [f'rx:drop:{k}' for k in ('not_for_us', 'slots_full', 'arp_busy')]
    b += [f'rx:slot:{s}' for s in (0, 1)]
    b += [f'eng:fsm:{t}' for t in ENG_TRANS]
    b += [f'eng:job:{j}' for j in ('arp_rep', 'arp_req', 'icmp', 'udp_in', 'udp_out', 'drop',
                                   'arp_learn')]
    b += [f'eng:pick:{p}' for p in ('arp', 'older', 'newer_overtakes')]
    b += [f'eng:app:{k}' for k in ('send', 'bcast', 'arp_try1', 'arp_try2', 'arp_try3',
                                   'give_up', 'yield_to_rx', 'pay_stall', 'pay_truncate',
                                   'answer_first')]
    b += ['eng:send_wait', 'eng:deliver_stall', 'eng:udp_csum_ffff']
    b += [f'eng:cache:{k}' for k in ('new', 'refresh', 'replace', 'reject')]
    b += xbins()
    return b


# ---- crossed coverage (the x: bins) ----------------------------------------------------------
XJOBS = ('arp_rep', 'arp_req', 'icmp', 'udp_in', 'udp_out', 'drop')
XKINDS = ('arp_req', 'arp_rep', 'icmp', 'udp')
XENG = ('idle', 'tx', 'deliver', 'sink')
XOCC = ('free', 'one', 'full')
XSIZE = ('zero', 'pad', 'mid', 'max')


def xbins():
    """job x the transmitter busy with the last frame x other work waiting (a received frame
    or the app's datagram); frame arrival kind x what the engine is doing x RX slots in use
    (a datagram being delivered holds its slot: deliver x free can't happen); the frame
    handed to rmii_tx x waiting for it; datagram sizes (0 bytes, short enough to be padded,
    middle, the 1472 maximum) x where it goes (out: broadcast / unicast; in: RX slot);
    echo data sizes; ARP cache: learn outcome x from a request / a reply, the app's lookup
    (broadcast, hit, miss) x how full the cache is (a hit needs an entry)."""
    b = [f'x:job:{j}:{t}:{o}' for j in XJOBS for t in ('tx_idle', 'tx_busy')
         for o in ('alone', 'others')]
    b += [f'x:arrive:{k}:{e}:{o}' for k in XKINDS for e in XENG for o in XOCC
          if not (e == 'deliver' and o == 'free')]
    b += [f'x:send:{k}:{w}' for k in ('arp_rep', 'arp_req', 'icmp', 'udp')
          for w in ('now', 'wait')]
    # (no zero-byte UDP either way: the app's stream has at least one beat, and net_rx drops
    # a datagram with no payload, test_net.py test_drops)
    b += [f'x:udp_out:{z}:{d}' for z in XSIZE[1:] for d in ('bcast', 'unicast')]
    b += [f'x:udp_in:{z}:slot{s}' for z in XSIZE[1:] for s in (0, 1)]
    b += [f'x:icmp:{z}' for z in XSIZE]
    b += [f'x:learn:{o}:{k}' for o in ('new', 'refresh', 'replace', 'reject')
          for k in ('arp_req', 'arp_rep')]
    b += [f'x:lookup:{h}:{f}' for h in ('bcast', 'hit', 'miss') for f in ('empty', 'some', 'full')
          if not (h == 'hit' and f == 'empty')]
    return b


def xsize(n):
    """n data bytes behind 42 bytes of headers (UDP, or ICMP's 34 + its 8-byte header)"""
    if n == 0:
        return 'zero'
    if 42 + n < 60:
        return 'pad'
    return 'max' if n >= 1472 else 'mid'


def _pop(x):
    return bin(x).count('1')


ALL_BINS = _bins()
_ALL = set(ALL_BINS)
assert len(_ALL) == len(ALL_BINS), 'duplicate bin names'


class Coverage:
    def __init__(self, run):
        self.run = run
        self.bins = collections.Counter()

    def hit(self, name, n=1):
        assert name in _ALL, f'bin {name} not in fcov.ALL_BINS'
        self.bins[name] += n

    def save(self, path=None):
        path = path or os.path.join(os.environ.get('FCOV_DIR', 'build/fcov'), f'{self.run}.json')
        os.makedirs(os.path.dirname(path), exist_ok=True)
        old = {}
        if os.path.exists(path):          # several tests of one module share the file
            with open(path) as f:
                old = json.load(f).get('bins', {})
        merged = collections.Counter(old)
        merged.update(self.bins)
        self.bins.clear()
        with open(path, 'w') as f:
            json.dump({'run': self.run, 'bins': dict(merged)}, f, indent=1, sort_keys=True)


_cov = None


def cov():
    global _cov
    if _cov is None:
        _cov = Coverage(os.environ.get('FCOV_RUN', 'adhoc'))
        atexit.register(_cov.save)        # when the simulator exits, after the last test
    return _cov


def _i(sig):
    try:
        return int(sig.value)
    except ValueError:                    # X/Z before reset
        return -1


async def sampler(stack, clk):
    """Sample net_stack's internals once a clock (on the falling edge, where the values of
    the coming rising edge are settled). One per test: started by the tests' setup()."""
    c = cov()
    e, rx, mrx = stack.u_engine, stack.u_net_rx, stack.u_rmii_rx
    prev_st = 0
    prev_mrx = 0
    learned = False
    learn_out = None                  # a learn outcome waiting for its source (next clock)
    while True:
        await FallingEdge(clk)
        await ReadOnly()                  # after the tests' own falling-edge writes
        st = _i(e.st)
        if st < 0:
            continue
        # ---- engine FSM ----
        if learn_out is not None:             # IDLE learned last clock: from a request if it
            c.hit(f'x:learn:{learn_out}:' + ('arp_req' if st == 1 else 'arp_rep'))  # answers
            learn_out = None
        if st != prev_st:
            c.hit(f'eng:fsm:{ENG_ST[prev_st]}>{ENG_ST[st]}')
            if prev_st == 0:                  # the job IDLE started (jk is set with st)
                job = ('udp_in' if st == 6 else 'udp_out' if st == 3 else 'drop' if st == 8 else
                       ['arp_rep', 'arp_req', 'icmp', 'udp_out'][_i(e.jk)])
                c.hit('eng:job:' + job)
                # other work still waiting: frames in the slots (one is this job's own until
                # it releases it), the ARP descriptor, the app's datagram (unless it's this job)
                others = _pop(_i(e.pend)) - (job in ('icmp', 'udp_in')) + _i(e.arp_pend) + \
                    (_i(e.s_tvalid) if job not in ('arp_req', 'udp_out', 'drop') else 0)
                c.hit(f'x:job:{job}:{"tx_busy" if _i(e.tx_busy) else "tx_idle"}:'
                      f'{"others" if others > 0 else "alone"}')
                if job == 'udp_in':
                    c.hit(f'x:udp_in:{xsize(_i(e.j_len))}:slot{_i(e.j_slot)}')
                elif job == 'icmp':
                    c.hit(f'x:icmp:{xsize(_i(e.j_len) - 8)}')
            if prev_st == 3 and st == 1:      # PAY -> HDR: the app's datagram is in
                c.hit(f'x:udp_out:{xsize(_i(e.j_len))}:'
                      f'{"bcast" if _i(e.j_mac) == 0xFFFFFFFFFFFF else "unicast"}')
            if st == 5:                       # a frame ready for rmii_tx
                c.hit(f'x:send:{["arp_rep", "arp_req", "icmp", "udp"][_i(e.jk)]}:'
                      f'{"wait" if _i(e.tx_busy) else "now"}')
        elif st == 0 and learned:             # an ARP reply: learned, nothing to send
            c.hit('eng:job:arp_learn')
        learned = False
        if st == 0:
            rx_go = _i(e.rx_go)
            fill = _pop(_i(e.c_v))
            fill = 'empty' if fill == 0 else 'full' if fill == 4 else 'some'
            if _i(e.app_send) == 1:
                c.hit('eng:app:send')
                if _i(e.hit_mac) == 0xFFFFFFFFFFFF:
                    c.hit('eng:app:bcast')
                c.hit(f'x:lookup:{"bcast" if _i(e.hit_mac) == 0xFFFFFFFFFFFF else "hit"}:{fill}')
            elif _i(e.app_drop) == 1:
                c.hit('eng:app:give_up')
            elif _i(e.app_arp) == 1:
                tries = _i(e.arp_try) + 1 if _i(e.arp_wait) == 1 else 1
                c.hit(f'eng:app:arp_try{min(tries, 3)}')
                if tries == 1:
                    c.hit(f'x:lookup:miss:{fill}')
            elif rx_go == 1:
                if _i(e.cand_arp) == 1:
                    c.hit('eng:pick:arp')
                elif _i(e.cand_s) == _i(e.older):
                    c.hit('eng:pick:older')
                else:
                    c.hit('eng:pick:newer_overtakes')
                learned = _i(e.learn) == 1
            if _i(e.s_tvalid) == 1 and _i(e.hit) == 1 and _i(e.prio_rx) == 1 and _i(e.cand_v) == 1:
                c.hit('eng:app:yield_to_rx')
            if (_i(e.s_tvalid) == 1 and _i(e.hit) == 0 and _i(e.arp_ans) == 1 and
                    _i(e.arp_wait) == 1 and _i(e.arp_tmr) == 0):
                c.hit('eng:app:answer_first')
            if _i(e.learn) == 1:
                if _i(e.l_ok) == 0:
                    learn_out = 'reject'
                elif _i(e.l_found) == 1:
                    learn_out = 'refresh'
                elif _i(e.c_v) == (1 << 4) - 1:
                    learn_out = 'replace'
                else:
                    learn_out = 'new'
                c.hit(f'eng:cache:{learn_out}')
        elif st == 3:                                     # PAY
            if _i(e.s_tvalid) == 0:
                c.hit('eng:app:pay_stall')
            elif _i(e.j_len) >= 1472:
                c.hit('eng:app:pay_truncate')
        elif st == 4 and _i(e.p) == 2 and _i(e.jk) == 3 and _i(e.l4_acc) == 0xFFFF:
            c.hit('eng:udp_csum_ffff')
        elif st == 5 and _i(e.tx_busy) == 1:
            c.hit('eng:send_wait')
        elif st == 7 and _i(e.m_tready) == 0:
            c.hit('eng:deliver_stall')
        prev_st = st
        # ---- receive side ----
        m = _i(mrx.st)
        if prev_mrx == 1 and m == 0:
            c.hit('rx:pre_abort')
        if m == 2 and _i(mrx.n) == 0x7FF:
            c.hit('rx:jabber')
        prev_mrx = m
        if _i(rx.pend) == 3:
            c.hit('rx:both_pending')
        if _i(rx.eof) == 1:
            if _i(rx.fcs_ok) != 1:
                c.hit('rx:bad_fcs')
                continue
            c.hit('rx:ok')
            kind = KINDS.get(_i(rx.kind))
            if kind is None:
                c.hit('rx:drop:not_for_us')
                continue
            c.hit(f'rx:kind:{kind}')
            eng = ('idle' if st == 0 else 'deliver' if st in (6, 7) else 'sink' if st == 8
                   else 'tx')
            c.hit(f'x:arrive:{kind}:{eng}:{XOCC[_pop(_i(rx.pend))]}')
            if kind in ('arp_req', 'arp_rep'):
                c.hit('rx:arp:bcast' if _i(rx.dst_bc) == 1 else 'rx:arp:unicast')
                if _i(rx.acc_arp) == 0:
                    c.hit('rx:drop:arp_busy')
            elif _i(rx.acc) == 1:
                c.hit(f'rx:slot:{_i(rx.wslot)}')
            else:
                c.hit('rx:drop:slots_full')
