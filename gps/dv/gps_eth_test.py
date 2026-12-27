#!/usr/bin/env python3
"""The GPS build fed over Ethernet (make gps-eth-test): the SoC model built without the file
source (GPS_ETH=1), its RMII pins driven by sim/tb_soc.cpp's Ethernet model (+udp=PORT), and
this script in the role of host/gps_stream.py: the 25 s recording as UDP datagrams (sequence
number + 1024 sample bytes) to 192.168.7.20:1575.

The model has no wall clock, so the datagrams are paced by its cycle counter (GET!): SPEED
times the real rate (100,000 clocks per 1 ms datagram at 100 MHz), a few datagrams ahead. One
datagram is left out (the receiver must fill it and keep tracking) and one goes to another port
(dropped). Checks: all 12 satellites acquired and still locked, navigation subframes decoded
with good parity, and the receiver's datagram counters (pkts, lost = 1, errs = 0).

    python3 gps/dv/gps_eth_test.py sim/obj/gps_eth/Vsoc_top [--seconds 15.5] [--speed 4]
"""
import argparse
import os
import queue
import socket
import struct
import subprocess
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
GPS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(GPS, 'dv'))

from gps_soc_test import signal       # noqa: E402

BOARD_MAC = bytes.fromhex('024a46500014')
PC_MAC = bytes.fromhex('022233445566')   # unicast: the stack drops group-bit sources
BOARD_IP = bytes([192, 168, 7, 20])
PC_IP = bytes([192, 168, 7, 1])
CLK_PER_MS = 100_000


def ip_csum(h):
    s = sum(struct.unpack('>10H', h))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return (~s) & 0xFFFF


def udp_frame(dport, payload, sport=40000, ident=0):
    ul = 8 + len(payload)
    ip = bytearray(struct.pack('>BBHHHBBH4s4s', 0x45, 0, 20 + ul, ident & 0xFFFF, 0x4000, 64, 17, 0,
                               PC_IP, BOARD_IP))
    ip[10:12] = struct.pack('>H', ip_csum(bytes(ip)))
    return BOARD_MAC + PC_MAC + b'\x08\x00' + bytes(ip) + struct.pack('>HHHH', sport, dport, ul, 0) + payload


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('model')
    ap.add_argument('--signal', default=os.path.join(HERE, 'build', 's25.bin'))
    ap.add_argument('--seconds', type=float, default=15.5)
    ap.add_argument('--speed', type=float, default=4.0, help='times real time, by the model clock')
    ap.add_argument('--port', type=int, default=47575)
    ap.add_argument('--lose', type=int, default=6000, help='leave out this datagram')
    args = ap.parse_args()
    path = signal(args.signal, 25)
    data = np.fromfile(path, dtype=np.uint8)
    nframes = min(int(args.seconds * 1000), data.size // 1024)

    proc = subprocess.Popen([args.model, f'+udp={args.port}', '+sw=0', '+cycles=100000000000'],
                            stdout=subprocess.PIPE, text=True, bufsize=1)
    lines = queue.Queue()
    log = []

    def reader():
        for ln in proc.stdout:
            lines.put(ln.rstrip('\n'))
    threading.Thread(target=reader, daemon=True).start()

    def drain():
        while True:
            try:
                ln = lines.get_nowait()
            except queue.Empty:
                return
            log.append(ln)
            if not ln.startswith(('MEAS', 'START')) and ' -- K' not in ln:
                print('  ' + ln[:150], flush=True)

    t_end = time.time() + 60
    while not any(ln.startswith('ETH udp') for ln in log):
        if time.time() > t_end or proc.poll() is not None:
            sys.exit('FAIL: the model did not open its UDP port')
        time.sleep(0.2)
        drain()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 0))
    sock.settimeout(120)
    dest = ('127.0.0.1', args.port)

    def cycle():
        sock.sendto(b'GET!', dest)
        while True:
            r, _ = sock.recvfrom(4096)
            if r[:2] == b'ST' and len(r) >= 20:
                return struct.unpack('<Q', r[12:20])[0]

    seq, sent, t0, shown = 0, 0, time.time(), 0
    while seq < nframes:
        cyc = cycle()
        due = min(nframes, int(cyc * args.speed / CLK_PER_MS) + 32)
        while seq < due:
            if seq != args.lose:
                pl = struct.pack('>I', seq) + data[seq * 1024:(seq + 1) * 1024].tobytes()
                sock.sendto(b'RAW!' + udp_frame(1575, pl, ident=seq), dest)
                sent += 1
            if seq == args.lose + 10:
                # the same kind of datagram to another port: the receiver must not take it
                sock.sendto(b'RAW!' + udp_frame(1576, struct.pack('>I', seq) + bytes(1024)), dest)
            seq += 1
        drain()
        if seq // 1000 > shown:
            shown = seq // 1000
            print(f'[{shown} s of signal sent, {time.time() - t0:.0f} s]', flush=True)
        time.sleep(0.05)
    # the firmware prints the counters again once the samples stop (0.5 s of model time)
    end_cyc = cycle() + 100_000_000
    while not any(ln.startswith('END of samples') for ln in log) and cycle() < end_cyc:
        drain()
        time.sleep(0.5)
    drain()
    sock.sendto(b'END!', dest)
    try:
        proc.wait(timeout=60)
    except subprocess.TimeoutExpired:
        proc.kill()
    time.sleep(0.5)
    drain()

    fails = []
    acq = [ln for ln in log if ln.startswith('ACQ PRN') and ' ok ' in ln]
    lostlock = [ln for ln in log if 'lost lock' in ln]
    sf = [ln for ln in log if ' SF ' in ln]
    parity = [ln for ln in log if 'parity fail' in ln]
    net = [ln for ln in log if ln.startswith('NET ')]
    if len(acq) < 12:
        fails.append(f'{len(acq)} satellites acquired, wanted 12')
    if lostlock:
        fails.append(f'{len(lostlock)} channels lost lock')
    if len({ln.split()[1] for ln in sf}) < 12:
        fails.append(f'subframes decoded on {len({ln.split()[1] for ln in sf})} channels, wanted 12')
    if parity:
        fails.append(f'{len(parity)} parity failures')
    if not net:
        fails.append('no NET counters printed')
    else:
        f = net[-1].split()
        pk, lo, er = int(f[2]), int(f[4]), int(f[6])
        if pk != sent or lo != 1 or er != 0:
            fails.append(f'counters pkts {pk} lost {lo} errs {er}, expected {sent} 1 0')
    if fails:
        print('FAIL: ' + '; '.join(fails))
        sys.exit(1)
    print(f'PASS gps-eth-test: {sent} datagrams, 12 satellites tracked, {len(sf)} subframes decoded, '
          f'counters {net[-1]}')


if __name__ == '__main__':
    main()
