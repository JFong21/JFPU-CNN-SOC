#!/usr/bin/env python3
"""Send a program image to the DDR2 boot loader (fw/ddrboot.c, guide 37).

A program built for DDR2 (fw/link_ddr.ld) is finished by fw/mkddrimg.py into
fw/build/<prog>.img: a 16-byte header (magic "JFPU", length, entry point, checksum), then the
program. ddrboot, in the on-chip memory, starts an image already in DDR2 if the checksum is
good; otherwise it waits for one on the UART:

    'L' + length (u32 LE) + the image   ->  'K' (stored, checksum good: it starts it)
                                            'E' (too long or bad checksum: send it again)

    python host/load_ddr.py fw/build/ddrcoremark.img                     # finds the board
    python host/load_ddr.py fw/build/ddrcoremark.img --port COM6
    python host/load_ddr.py fw/build/ddrcoremark.img --port socket://127.0.0.1:5556 --echo

--echo keeps printing what the program sends afterwards (Ctrl-C to stop). make ddr-uart-test
runs this against the Verilator model.
"""
import argparse
import os
import struct
import sys

MAGIC = 0x5550464A
IMG_MAX = 3 << 20


def check_image(data):
    """The same checks as ddrboot's image_ok(), so a bad file fails here, not on the board."""
    if len(data) < 32 or len(data) % 16:
        raise ValueError(f'{len(data)} bytes: an image is a multiple of 16, at least 32')
    magic, length, entry, csum = struct.unpack_from('<4I', data, 0)
    if magic != MAGIC:
        raise ValueError(f'no image header (magic {magic:#x}): use fw/build/<prog>.img')
    if length != len(data) or length > IMG_MAX:
        raise ValueError(f'header length {length} vs file {len(data)} bytes')
    s = 0
    for (w,) in struct.iter_unpack('<I', data[16:]):
        s = (((s << 1) | (s >> 31)) + w) & 0xFFFFFFFF
    if s != csum:
        raise ValueError('checksum does not match: rebuild with fw/mkddrimg.py')
    return entry


def wait_ready(port, secs=5.0):
    """Let ddrboot's console text go by ("... waiting on the UART"), so none of it is taken for
    its answer. A board that has been waiting a while printed it long ago: just time out."""
    old, port.timeout = port.timeout, 0.2
    seen, left = b'', secs / 0.2
    while left > 0 and b'waiting on the UART' not in seen:
        b = port.read(256)
        seen += b
        left -= 0 if b else 1
    port.timeout = old
    if seen:
        sys.stdout.write(seen.decode('latin-1'))


def send(port, data, tries=3):
    """port: anything with write(bytes) and read(n) (a pyserial port). Returns True on 'K'."""
    for _ in range(tries):
        port.write(b'L' + struct.pack('<I', len(data)))
        for i in range(0, len(data), 4096):
            port.write(data[i:i + 4096])
        while True:
            b = port.read(1)
            if not b:
                raise TimeoutError('no answer from the boot loader')
            if b in (b'K', b'E'):
                break
            sys.stdout.write(b.decode('latin-1'))      # console text before the answer
        if b == b'K':
            return True
        print('boot loader answered E (bad checksum), sending again', file=sys.stderr)
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('image', help='fw/build/<prog>.img')
    ap.add_argument('--port', help='serial port or socket://host:port (default: find the board)')
    ap.add_argument('--baud', type=int, default=1_000_000)
    ap.add_argument('--timeout', type=float, default=60)
    ap.add_argument('--echo', action='store_true', help='print what the program sends afterwards')
    a = ap.parse_args()

    data = open(a.image, 'rb').read()
    try:
        entry = check_image(data)
    except ValueError as e:
        sys.exit(f'{a.image}: {e}')

    import serial
    port = a.port
    if not port:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from detect_cam import find_port
        port = find_port()
    s = serial.serial_for_url(port, a.baud, timeout=a.timeout)
    wait_ready(s)
    print(f'{a.image}: {len(data)} bytes, entry {entry:#010x}, sending')
    if not send(s, data):
        sys.exit('the boot loader kept rejecting the image')
    print('loaded, the boot loader is starting it')
    if a.echo:
        try:
            while True:
                b = s.read(1)
                if b:
                    sys.stdout.write(b.decode('latin-1'))
                    sys.stdout.flush()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
