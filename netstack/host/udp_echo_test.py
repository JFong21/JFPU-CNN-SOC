#!/usr/bin/env python3
"""Check the board's UDP echo from a PC: send datagrams of many sizes to port 7, check each
comes back byte for byte, and report the round-trip times.

    python3 netstack/host/udp_echo_test.py                  # board at 192.168.7.10
    python3 netstack/host/udp_echo_test.py 192.168.7.42 --count 1000 --size 1472

Needs only the standard library. The PC needs an address on 192.168.7.x (see
docs/learn/08-board-and-wireshark.md). Exit status 0 if every datagram came back.
"""
import argparse
import os
import socket
import statistics
import sys
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("board", nargs="?", default="192.168.7.10")
    ap.add_argument("--port", type=int, default=7)
    ap.add_argument("--count", type=int, default=200, help="datagrams to send")
    ap.add_argument("--size", type=int, default=0,
                    help="payload bytes (default: cycle through 12 sizes from 1 to 1472)")
    ap.add_argument("--timeout", type=float, default=0.5)
    a = ap.parse_args()

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(a.timeout)
    s.bind(("", 0))
    sizes = [1, 2, 3, 17, 18, 64, 100, 511, 512, 1000, 1471, 1472]
    rtts, lost, bad, late = [], 0, 0, 0
    sent = set()                     # earlier payloads, to recognize an echo that came late
    for k in range(a.count):
        n = a.size or sizes[k % len(sizes)]
        msg = os.urandom(n)
        t0 = time.perf_counter()
        s.sendto(msg, (a.board, a.port))
        sent.add(msg)
        try:
            while True:
                data, src = s.recvfrom(2048)
                if src[0] != a.board:
                    continue
                if data != msg and data in sent:   # (sent holds msg too, so check != first)
                    late += 1        # the echo of an earlier datagram we gave up on
                    continue
                break
        except socket.timeout:
            lost += 1
            print(f"#{k}: {n} bytes, no echo")
            continue
        rtts.append((time.perf_counter() - t0) * 1e6)
        if data != msg:
            bad += 1
            print(f"#{k}: {n} bytes, echo differs ({len(data)} bytes back)")
    if rtts:
        print(f"{len(rtts)}/{a.count} echoed, {bad} wrong, {lost} lost ({late} came late); round trip "
              f"min {min(rtts):.0f} us, median {statistics.median(rtts):.0f} us, "
              f"max {max(rtts):.0f} us")
    else:
        print("nothing came back: check the cable, the PC's address and the switches")
    return 0 if lost == 0 and bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
