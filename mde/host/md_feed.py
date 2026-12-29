#!/usr/bin/env python3
"""A made-up exchange for the market data engine on the board (guide 69). Standard library only.

It configures the board (control port 26401), then multicasts a synthetic MoldUDP64 / ITCH-style
feed to 239.7.7.1:26400 and answers the board's re-requests on --req-port, like a MoldUDP64
re-request server. With --drop it skips sending some packets on purpose, so the board has gaps
to fill. At the end it asks the board for its counters ('Q') and prints them.

    python3 md_feed.py --board 192.168.7.10 --iface 192.168.7.1 --seconds 10 --rate 2000 --drop 0.05

Watch the top-of-book updates at the same time with md_watch.py. All orders, prices and stock
names are random: no real exchange data, and nothing is traded.
"""
import argparse
import os
import random
import select
import socket
import struct
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "model"))
import md_model as M      # noqa: E402


def ip_str(x):
    return socket.inet_ntoa(struct.pack(">I", x))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", default="192.168.7.10", help="board IP (SW7..0, default .10)")
    ap.add_argument("--iface", default="192.168.7.1", help="this PC's IP on the board's cable")
    ap.add_argument("--req-port", type=int, default=26403, help="re-request port on this PC (0 = none)")
    ap.add_argument("--symbols", type=int, default=4, help="symbols, 1..8")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--rate", type=float, default=1000.0, help="feed packets per second")
    ap.add_argument("--msgs", type=int, default=8, help="most messages per packet")
    ap.add_argument("--drop", type=float, default=0.0, help="fraction of packets not sent")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()

    rnd = random.Random(a.seed)
    syms = [(10 + i, b"SYM%d" % i, 10000 * (i + 1)) for i in range(min(max(a.symbols, 1), 8))]
    ex = M.Exchange(rnd, syms, max_msgs=a.msgs)
    iface = struct.unpack(">I", socket.inet_aton(a.iface))[0]

    ctrl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ctrl.bind((a.iface, 0))
    ctrl.settimeout(1.0)
    feed = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    feed.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(a.iface))
    feed.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
    feed.bind((a.iface, 0))
    req = None
    if a.req_port:
        req = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        req.bind((a.iface, a.req_port))

    cfg = M.config([(l, b) for l, _, b in syms], req_ip=iface if req else 0, req_port=a.req_port)
    for _ in range(5):
        ctrl.sendto(cfg, (a.board, M.CTRL_PORT))
        try:
            if ctrl.recv(2048)[:1] == b"c":
                break
        except socket.timeout:
            pass
    else:
        sys.exit("no answer from %s:%d (cable, IP switches?)" % (a.board, M.CTRL_PORT))
    print("configured %d symbols, publishing to %s:%d" % (len(syms), ip_str(M.PUB_GROUP), M.PUB_PORT))

    def serve(timeout):
        """wait up to timeout for a re-request and answer it; returns the packets sent"""
        if not req:
            time.sleep(timeout)
            return 0
        r, _, _ = select.select([req], [], [], timeout)
        if not r:
            return 0
        q, _ = req.recvfrom(2048)
        if len(q) < 20:                                  # not a MoldUDP64 re-request
            return 0
        out = ex.answer(q)
        for p in out:
            feed.sendto(p, (a.board, M.FEED_PORT))       # unicast, as the board asked
        return len(out)

    group = (ip_str(M.FEED_GROUP), M.FEED_PORT)
    t0 = time.time()
    nxt, sent, dropped, answered = t0, 0, 0, 0
    while time.time() - t0 < a.seconds:
        now = time.time()
        if now >= nxt:
            p = ex.packet()
            if rnd.random() < a.drop:
                dropped += 1
            else:
                feed.sendto(p, group)
                sent += 1
            nxt += 1.0 / a.rate
        answered += serve(max(0.0, min(nxt - time.time(), 0.01)))
    # the heartbeat tells the board the last number: if the last packets were dropped it asks
    # again, so keep answering for a moment before reading the counters
    feed.sendto(ex.heartbeat(), group)
    t1 = time.time()
    while time.time() - t1 < 0.5:
        answered += serve(0.05)
    ctrl.sendto(b"Q", (a.board, M.CTRL_PORT))
    try:
        st = M.parse_stats(ctrl.recv(2048))
    except (socket.timeout, AssertionError):
        sys.exit("no counters from the board")
    print("sent %d packets (%d messages), dropped %d on purpose, %d re-request answers" %
          (sent, ex.seq - 1, dropped, answered))
    for k in M.STATS[:13]:
        print("  %-13s %d" % (k, st[k]))
    if st["lat_n"]:
        print("  latency (clocks, packet arrival to update on the wire): min %d  mean %.0f  max %d" %
              (st["lat_min"], st["lat_sum"] / st["lat_n"], st["lat_max"]))
    print("  board expects seq %d, exchange is at %d" % (st["expected"], ex.seq))


if __name__ == "__main__":
    main()
