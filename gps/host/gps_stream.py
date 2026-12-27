#!/usr/bin/env python3
"""Play a GPS recording to the board over Ethernet, in real time.

The board (the GPS build, guide 56) has no radio: this program is its antenna. It reads a
recording and sends it as UDP datagrams to the board's receiver port, 1 ms of samples per
datagram, paced to the real sample rate (2.048 MHz, 1.024 MB/s):

    datagram = sequence number (32 bits, big-endian) + 1024 sample bytes

    python3 gps/host/gps_stream.py rec.bin                       # gpssim.py's format
    python3 gps/host/gps_stream.py cap.i8 --int8 --fs 2048000    # 8-bit I/Q from an SDR
    python3 gps/host/gps_stream.py rec.bin --loop --board 192.168.7.20

Sample format (gps/README.md): complex baseband at 2.048 MHz, 2-bit I and 2-bit Q, each sample
a nibble {I sign, I magnitude, Q sign, Q magnitude} (sign 1 = negative, magnitude 1 = 3, else
1), two samples per byte, the earlier one in the low nibble. --int8 converts interleaved
signed 8-bit I/Q (what rtl_sdr-style tools write) at --fs: it is resampled to 2.048 MHz by
picking the nearest sample, and quantized at one standard deviation, which is about where a
2-bit receiver loses least (~0.55 dB).

The board answers ARP itself, so nothing needs configuring on the PC beyond an address on
192.168.7.x. The sequence number lets the board fill a lost datagram with blank samples so the
ones after it stay on time (gps/rtl/gps_udp.sv).
"""
import argparse
import socket
import struct
import sys
import time

import numpy as np

FS = 2_048_000
BYTES_PER_MS = FS // 1000 // 2          # 1024: two samples a byte
PORT = 1575


def datagram(seq, payload):
    return struct.pack('>I', seq & 0xFFFFFFFF) + bytes(payload)


def quantize(i, q):
    """Float I/Q -> packed 2-bit bytes (threshold one standard deviation)."""
    th_i = np.std(i) or 1.0
    th_q = np.std(q) or 1.0
    ni = ((i < 0).astype(np.uint8) << 3) | ((np.abs(i) >= th_i).astype(np.uint8) << 2)
    nq = ((q < 0).astype(np.uint8) << 1) | (np.abs(q) >= th_q).astype(np.uint8)
    nib = ni | nq
    if nib.size & 1:
        nib = np.append(nib, 0)
    return (nib[0::2] | (nib[1::2] << 4)).astype(np.uint8)


def load(path, int8=False, fs=FS):
    raw = np.fromfile(path, dtype=np.int8 if int8 else np.uint8)
    if not int8:
        return raw
    iq = raw[: raw.size // 2 * 2].astype(np.float32).reshape(-1, 2)
    if fs != FS:
        idx = np.round(np.arange(int(iq.shape[0] * FS / fs)) * (fs / FS)).astype(np.int64)
        iq = iq[np.minimum(idx, iq.shape[0] - 1)]
    out = []
    step = FS                               # quantize a second at a time (threshold follows gain)
    for k in range(0, iq.shape[0], step):
        out.append(quantize(iq[k:k + step, 0], iq[k:k + step, 1]))
    return np.concatenate(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('file')
    ap.add_argument('--board', default='192.168.7.20')
    ap.add_argument('--port', type=int, default=PORT)
    ap.add_argument('--int8', action='store_true', help='input is interleaved int8 I/Q')
    ap.add_argument('--fs', type=float, default=FS, help='input sample rate (with --int8)')
    ap.add_argument('--loop', action='store_true', help='start again at the end (a jump in time)')
    ap.add_argument('--speed', type=float, default=1.0, help='faster (>1) or slower than real time')
    args = ap.parse_args()
    data = load(args.file, args.int8, args.fs)
    n = data.size // BYTES_PER_MS
    if n == 0:
        sys.exit('recording shorter than 1 ms')
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
    dest = (args.board, args.port)
    print(f'{n} ms of samples to {dest[0]}:{dest[1]}', file=sys.stderr)
    seq = 0
    t0 = time.monotonic()
    try:
        while True:
            for k in range(n):
                # pace: datagram seq is due at t0 + seq ms (sleep in ~5 ms batches)
                due = t0 + seq / 1000.0 / args.speed
                now = time.monotonic()
                if due > now + 0.005:
                    time.sleep(due - now)
                sock.sendto(datagram(seq, data[k * BYTES_PER_MS:(k + 1) * BYTES_PER_MS]), dest)
                seq += 1
                if seq % 1000 == 0:
                    late = time.monotonic() - (t0 + seq / 1000.0 / args.speed)
                    print(f'\r{seq / 1000:.0f} s sent, {max(0.0, late) * 1000:.0f} ms behind', end='',
                          file=sys.stderr)
            if not args.loop:
                break
    except KeyboardInterrupt:
        pass
    print(file=sys.stderr)


if __name__ == '__main__':
    main()
