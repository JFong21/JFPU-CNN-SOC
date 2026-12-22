#!/usr/bin/env python3
"""Load the detector's weights into the board's DDR2 and run the golden self-test.

The WMEM=1 detector build keeps its 256 KB of weights in DDR2 (docs/learn/22-weights-in-ddr2.md).
DDR2 forgets everything at power-off, so after programming the FPGA run:

    python host/load_weights.py                  # finds the Nexys A7's USB-UART
    python host/load_weights.py --port COM6
    python host/load_weights.py --port socket://127.0.0.1:5555     # the Verilator model

It sends mem/det/weights.hex in 'W' chunks (fw/detect.c), then 'T' reruns the golden frame on
the board: LED15 lights when every layer matches, LED14 when one doesn't.

    'W' + word (u16 LE) + n (u16 LE)  ->  '+' (go ahead) or 'E' 5 (no DDR2 / bad range)
    then n*16 bytes + sum8            ->  'w', or 'E' code (1 checksum, 2 timeout, 5 write lost)
    'T'                               ->  't' + ok (1 byte) + cycles (u32 LE)
"""
import argparse
import os
import struct
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WEIGHTS = os.path.join(ROOT, 'mem', 'det', 'weights.hex')
WORD_BYTES = 16
ERRORS = {1: 'bad checksum', 2: 'timeout', 3: 'receive overrun', 4: 'unknown command',
          5: 'no DDR2, word range out of the weight space, or a DDR2 write lost'}


def read_words(path=WEIGHTS):
    """mem/det/weights.hex: one 128-bit word per line, most significant byte first. On the bus
    byte k of a word sits at byte address 16*word + k, so it goes out least significant first."""
    out = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line:
                out.append(int(line, 16).to_bytes(WORD_BYTES, 'little'))
    return out


class BoardError(RuntimeError):
    def __init__(self, code):
        super().__init__(f'board error {code}: {ERRORS.get(code, "?")}')
        self.code = code


class WeightLink:
    """Works on anything with write(bytes) and read(n) -> bytes (a pyserial port)."""

    def __init__(self, s):
        self.s = s

    def _read(self, n):
        b = self.s.read(n)
        if len(b) != n:
            raise TimeoutError(f'board sent {len(b)} of {n} bytes')
        return b

    def _reply(self, want):
        t = self._read(1)
        if t == b'E':
            raise BoardError(self._read(1)[0])
        if t != want:
            raise RuntimeError(f'unexpected reply {t!r} (wanted {want!r})')

    def write(self, word, data):
        """data: a list of 16-byte words, written from weight word `word` on."""
        n = len(data)
        self.s.write(b'W' + struct.pack('<HH', word, n))
        self._reply(b'+')
        raw = b''.join(data)
        self.s.write(raw + bytes([sum(raw) & 0xFF]))
        self._reply(b'w')

    def self_test(self):
        self.s.write(b'T')
        self._reply(b't')
        r = self._read(5)
        return bool(r[0]), struct.unpack('<I', r[1:])[0]

    def load(self, words, chunk=256, progress=None):
        for i in range(0, len(words), chunk):
            self.write(i, words[i:i + chunk])
            if progress:
                progress(min(i + chunk, len(words)), len(words))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', help='serial port or socket://host:port (default: find the board)')
    ap.add_argument('--baud', type=int, default=4_000_000)
    ap.add_argument('--hex', default=WEIGHTS)
    ap.add_argument('--chunk', type=int, default=256, help='words per W command')
    a = ap.parse_args()

    import serial
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    port = a.port
    if not port:
        from detect_cam import find_port
        port = find_port()
    s = serial.serial_for_url(port, a.baud, timeout=10)
    s.reset_input_buffer()
    s.write(b'P')
    if s.read(5) != b'pDET1':
        sys.exit('no detector on that port (is the bitstream loaded?)')

    words = read_words(a.hex)
    link = WeightLink(s)
    t0 = time.time()

    def show(done, total):
        print(f'\r  {done}/{total} words', end='', flush=True)

    print(f'loading {len(words)} words ({len(words) * WORD_BYTES // 1024} KB) from {a.hex}')
    link.load(words, a.chunk, show)
    print(f'\n  loaded in {time.time() - t0:.1f} s')
    ok, cyc = link.self_test()
    print(f'golden self-test: {"PASS" if ok else "FAIL"} ({cyc} cycles)')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
