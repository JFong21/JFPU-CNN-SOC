#!/usr/bin/env python3
"""Print the board's top-of-book updates (multicast 239.7.7.2:26402) as they arrive (guide 69).

    python3 md_watch.py --iface 192.168.7.1

Each 'T' datagram lists the symbols whose best bid / best ask changed in one feed packet (or in
several, when the board folds updates together under load). Gaps in the publish sequence number
are reported: the board never skips one, so a gap means the PC or a switch lost a datagram.
"""
import argparse
import os
import socket
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "model"))
import md_model as M      # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iface", default="192.168.7.1", help="this PC's IP on the board's cable")
    ap.add_argument("--count", type=int, default=0, help="stop after this many updates (0 = never)")
    a = ap.parse_args()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("", M.PUB_PORT))
    group = socket.inet_ntoa(struct.pack(">I", M.PUB_GROUP))
    s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                 socket.inet_aton(group) + socket.inet_aton(a.iface))
    last, n = None, 0
    while not a.count or n < a.count:
        p, src = s.recvfrom(2048)
        if p[:1] != b"T":
            continue
        pseq, fseq, rx, ent = M.parse_pub(p)
        if last is not None and pseq != last + 1:
            print("-- %d update(s) missing" % (pseq - last - 1), flush=True)
        last, n = pseq, n + 1
        for slot, (loc, bp, bq, ap_, aq) in sorted(ent.items()):
            bid = "%6d @ %9.2f" % (bq, bp / 1e4) if bq else "%18s" % "-"
            ask = "%6d @ %9.2f" % (aq, ap_ / 1e4) if aq else "-"
            print("#%-7d seq %-8d locate %-4d bid %s   ask %s" % (pseq, fseq, loc, bid, ask), flush=True)


if __name__ == "__main__":
    main()
