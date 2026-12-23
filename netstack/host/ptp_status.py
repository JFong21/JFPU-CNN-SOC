#!/usr/bin/env python3
"""Ask the board how its PTP clock is doing: a datagram to port 1588 comes back with the
servo's state, the last offset from the master, the path delay, the frequency correction and
counters (layout: rtl/ptp_slave.sv, "STATUS"). Prints one line per second.

    python3 netstack/host/ptp_status.py                       # board at 192.168.7.10
    python3 netstack/host/ptp_status.py 192.168.7.42 --csv ptp.csv --count 3600

The offset is the board's own estimate (what the servo works on). It can't see a constant
error such as PHY latency asymmetry; for the true error, compare the board's PPS_OUT (Pmod
JA pin 1) with the master's PPS on a scope. The "board - PC" column compares the board's
time in the reply with this PC's clock when the reply arrives, so it includes the UDP round
trip and the PC's own scheduling (tens to hundreds of microseconds): a sanity check only.
Needs only the standard library.
"""
import argparse
import socket
import struct
import sys
import time

SERVO = ["UNLOCKED", "WAIT1", "WAIT2", "LOCKED"]


def parse(p):
    if len(p) != 48 or p[0] != 1:
        raise ValueError(f"not a status reply ({len(p)} bytes)")
    servo, flags = p[1], p[2]
    off, mpd, rate = struct.unpack(">iii", p[4:16])
    n_sync, n_dreq, n_dresp, n_step = struct.unpack(">HHHH", p[16:24])
    master = p[24:34].hex()
    sec = int.from_bytes(p[36:42], "big")
    ns = int.from_bytes(p[42:46], "big")
    return dict(servo=SERVO[servo & 3], have_master=bool(flags & 1), mpd_valid=bool(flags & 2),
                offset_ns=off, mpd_ns=mpd, ppb=rate / 85.899, syncs=n_sync, dreqs=n_dreq,
                dresps=n_dresp, steps=n_step, master=master, board_ns=sec * 1_000_000_000 + ns)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("board", nargs="?", default="192.168.7.10")
    ap.add_argument("--port", type=int, default=1588)
    ap.add_argument("--count", type=int, default=0, help="replies to print (0: forever)")
    ap.add_argument("--period", type=float, default=1.0)
    ap.add_argument("--csv", help="also append every reply to this file")
    ap.add_argument("--tai-offset", type=int, default=0,
                    help="seconds to subtract from the board's time before comparing it with "
                         "the PC's UTC clock (37 if the master runs TAI, as ptp4l with a PHC does)")
    a = ap.parse_args()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(1.0)
    out = open(a.csv, "a") if a.csv else None
    print(f"{'servo':9} {'offset ns':>10} {'delay ns':>9} {'ppb':>9} {'syncs':>6} {'dreq':>5} "
          f"{'dresp':>6} {'steps':>5}  board - PC (rough)")
    k = 0
    while a.count == 0 or k < a.count:
        s.sendto(b"?", (a.board, a.port))
        try:
            p, _ = s.recvfrom(2048)
        except socket.timeout:
            print("no reply (is the board on, and this PC on 192.168.7.x?)", file=sys.stderr)
            continue
        pc = time.time_ns()
        r = parse(p)
        rough = r["board_ns"] - a.tai_offset * 1_000_000_000 - pc
        print(f"{r['servo']:9} {r['offset_ns']:10d} {r['mpd_ns']:9d} {r['ppb']:9.1f} "
              f"{r['syncs']:6d} {r['dreqs']:5d} {r['dresps']:6d} {r['steps']:5d}  {rough / 1e3:+.0f} us")
        if out:
            out.write(",".join(str(v) for v in [pc] + list(r.values())) + "\n")
            out.flush()
        k += 1
        time.sleep(a.period)


if __name__ == "__main__":
    main()
