#!/usr/bin/env python3
"""Program the FPGA-in-an-FPGA over the Nexys A7's USB-UART (efpga/rtl/ef_loader.sv).

    python3 efpga/host/efprog.py --port COM6 program blinky.jfb
    python3 efpga/host/efprog.py --port COM6 status
    python3 efpga/host/efprog.py --port COM6 readback [-o chain.bin] [--check blinky.jfb]
    python3 efpga/host/efprog.py --port COM6 restart          (every flip-flop to its init value)

The board must run the fabric's own bitstream (make -C efpga bit) first. 1 Mbaud, 8N1.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'flow'))
from bitstream import unpack_file, HDR     # noqa: E402

ERRORS = {1: 'not a fabric bitstream (bad magic)', 2: 'built for a different fabric size',
          3: 'wrong number of configuration bits', 4: 'CRC mismatch (damaged in transit?)',
          5: 'clock divider below the minimum', 6: 'the file stopped arriving (timeout)'}


class Board:
    def __init__(self, port, baud=1_000_000, ser=None):
        if ser is None:
            import serial    # pyserial
            ser = serial.Serial(port, baud, timeout=2)
        self.s = ser

    def read(self, n):
        d = self.s.read(n)
        if len(d) != n:
            raise IOError(f'board sent {len(d)} of {n} bytes (is the fabric bitstream loaded? right port?)')
        return d

    def status(self):
        self.s.reset_input_buffer()
        self.s.write(b'S')
        d = self.read(8)
        if d[0:1] != b'S':
            raise IOError(f'unexpected reply {d!r}')
        st = d[1]
        return {'configured': bool(st & 1), 'failed': bool(st & 2), 'error': st >> 4,
                'dims': tuple(d[2:6]), 'div': d[6] | d[7] << 8}

    def program(self, data):
        dims, div, _ = unpack_file(data)        # check it here first
        st = self.status()
        if st['dims'] != dims:
            raise IOError(f'bitstream is for a {dims} fabric, the board has {st["dims"]}')
        self.s.write(b'P' + data)
        r = self.read(1)
        if r == b'K':
            return div
        if r == b'E':
            code = self.read(1)[0]
            raise IOError(f'board refused the bitstream: {ERRORS.get(code, code)}')
        raise IOError(f'unexpected reply {r!r}')

    def readback(self, nbits):
        self.s.write(b'R')
        if self.read(1) != b'R':
            raise IOError('no readback reply')
        return self.read(nbits // 8)

    def restart(self):
        self.s.write(b'G')
        if self.read(1) != b'K':
            raise IOError('no reply to restart')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', required=True)
    ap.add_argument('--baud', type=int, default=1_000_000)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('program')
    p.add_argument('file')
    sub.add_parser('status')
    sub.add_parser('restart')
    p = sub.add_parser('readback')
    p.add_argument('-o', '--out')
    p.add_argument('--check', help='compare with this .jfb file')
    a = ap.parse_args()
    b = Board(a.port, a.baud)
    if a.cmd == 'program':
        data = open(a.file, 'rb').read()
        t = time.time()
        div = b.program(data)
        print(f'configured in {time.time() - t:.2f} s; fabric clock {100 / div:.2f} MHz (divider {div})')
    elif a.cmd == 'status':
        st = b.status()
        print(f'fabric {st["dims"][0]}x{st["dims"][1]} tiles, W {st["dims"][2]}, N {st["dims"][3]}: '
              + ('configured' if st['configured'] else 'not configured')
              + (f', last bitstream refused: {ERRORS.get(st["error"], st["error"])}' if st['failed'] else '')
              + f', divider {st["div"]}')
    elif a.cmd == 'restart':
        b.restart()
        print('restarted')
    else:
        nx, ny, w, n = b.status()['dims']
        ref = None
        if a.check:
            dims, _, bits = unpack_file(open(a.check, 'rb').read())
            ref = open(a.check, 'rb').read()[HDR.size:-4]
            nbits = len(bits)
        else:
            sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'flow'))
            from device import Device
            nbits = Device(nx, ny, w, n).nbits
        data = b.readback(nbits)
        if a.out:
            open(a.out, 'wb').write(data)
        if ref is not None:
            print('readback matches' if data == ref else 'readback DIFFERS from the file')
            sys.exit(0 if data == ref else 1)
        print(f'{len(data)} bytes read back')


if __name__ == '__main__':
    main()
