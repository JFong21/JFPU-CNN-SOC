#!/usr/bin/env python3
"""A minimal PTP master in Python, for a first try without Linux: two-step Sync + Follow_Up
every second to 224.0.1.129, and a Delay_Resp for every Delay_Req, over UDP on ports 319/320.
Works on Windows, macOS and Linux with only the standard library.

    python3 netstack/host/ptp_master.py --ip 192.168.7.1          # this PC's address on the board's link
    python3 netstack/host/ptp_master.py --ip 192.168.7.1 --interval 0.25 --status 192.168.7.10

Its timestamps are SOFTWARE timestamps: the time the script called sendto() or got a packet
back from recvfrom(), not when the frame was on the wire. The OS, the driver and the NIC add
tens to hundreds of microseconds of jitter, so expect the board to follow this master to
within about that, not nanoseconds (ptp_sim.py's "sw_ts" scenario models it). For the real
test use linuxptp with a NIC that stamps in hardware: see ptp4l-master.conf.

Ports 319/320 must be free (stop any other PTP service), and on Linux below 1024 needs root.
"""
import argparse
import os
import select
import socket
import struct
import time

GROUP = "224.0.1.129"


def ts(ns):
    sec, n = divmod(ns, 1_000_000_000)
    return sec.to_bytes(6, "big") + n.to_bytes(4, "big")


def msg(mtype, seq, src, body, two_step=False, log_int=0):
    flags = 0x0200 if two_step else 0
    control = {0: 0, 8: 2, 9: 3}[mtype]
    return struct.pack(">BBHBBHqI10sHBb", mtype, 2, 34 + len(body), 0, 0, flags, 0, 0, src, seq,
                       control, log_int) + body


def sock(port, ip):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("", port))
    s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                 socket.inet_aton(GROUP) + socket.inet_aton(ip))
    s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(ip))
    s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
    s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 0)
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", required=True, help="this PC's IPv4 address on the board's network")
    ap.add_argument("--interval", type=float, default=1.0, help="seconds between Syncs")
    ap.add_argument("--status", help="the board's IP: print its PTP status after every Sync")
    a = ap.parse_args()
    clock_id = bytes([0xA4, 0xBB, 0x6D, 0xFF, 0xFE]) + os.urandom(3)
    src = clock_id + b"\x00\x01"
    ev, gen = sock(319, a.ip), sock(320, a.ip)
    st = None
    if a.status:
        from ptp_status import parse
        st = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        st.settimeout(0.2)
    log_int = round(__import__("math").log2(a.interval))
    seq = 0
    nxt = time.monotonic()
    print(f"PTP master {clock_id.hex()} on {a.ip}, Sync every {a.interval} s (software timestamps)")
    while True:
        wait = nxt - time.monotonic()
        r, _, _ = select.select([ev], [], [], max(0.0, wait))
        if r:
            p, (host, _) = ev.recvfrom(2048)
            t4 = time.time_ns()
            if len(p) >= 44 and p[0] & 0xF == 1:              # Delay_Req
                rseq = struct.unpack(">H", p[30:32])[0]
                gen.sendto(msg(9, rseq, src, ts(t4) + p[20:30], log_int=log_int), (GROUP, 320))
            continue
        seq = (seq + 1) & 0xFFFF
        t1 = time.time_ns()
        ev.sendto(msg(0, seq, src, ts(t1), two_step=True, log_int=log_int), (GROUP, 319))
        gen.sendto(msg(8, seq, src, ts(t1), log_int=log_int), (GROUP, 320))
        nxt += a.interval
        if st is not None:
            try:
                st.sendto(b"?", (a.status, 1588))
                s = parse(st.recvfrom(2048)[0])
                print(f"seq {seq:5d}  {s['servo']:8} offset {s['offset_ns']:9d} ns  "
                      f"delay {s['mpd_ns']:7d} ns  {s['ppb']:9.1f} ppb  steps {s['steps']}")
            except (socket.timeout, ValueError) as e:
                print(f"seq {seq:5d}  no status ({e})")


if __name__ == "__main__":
    main()
