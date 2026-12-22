#!/usr/bin/env python3
"""Every use of the firmware's UART protocol against the SoC model, over TCP.

    uart_proto_sim.py <Vsoc_top> --prog detect|infer [--div 16] [--suite main|overrun]
                      [--cov FILE] [--run NAME]

The model (sim/tb_soc.cpp, built for PROG with UART_DIV = div) runs the real firmware with
SW15 off, so it sits in its command loop like the board does. This script is the PC:

  main     ping; unknown commands; good frames / images checked bit-exact against the
           integer model (detect) or the golden scores (infer); a bad checksum, a timeout in
           the middle of a frame, a timeout waiting for the checksum byte, and the PHY read's
           timeout (detect), each answered with its 'E' code and followed by a good frame;
           commands queued while the board is busy (the receive FIFO overruns) still answered,
           and the overrun from then not blamed on the next frame; the PHY register read ('M',
           against tb_soc.cpp's clause 22 PHY model) both raw and through host/detect_cam.py's
           own UartLink; 'Z' to end.
  overrun  with a UART faster than the firmware's receive loop (a model built with a small
           UART_DIV): a frame plus trailing bytes overruns the FIFO mid-frame -> 'E' 3, and
           the board still answers afterwards.

Functional coverage goes to dv/build/fcov/<run>.json (bins proto:* in dv/tb/fcov.py).
"""
import argparse
import os
import select
import socket
import struct
import subprocess
import sys
import threading
import time

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path[:0] = [os.path.join(ROOT, 'dv', 'tb'), os.path.join(ROOT, 'ml'), os.path.join(ROOT, 'host')]
from fcov import Coverage  # noqa: E402

E_CKSUM, E_TIMEOUT, E_OVERRUN, E_UNKNOWN = 1, 2, 3, 4


def phy_reg(r):
    """what sim/tb_soc.cpp's MdioModel answers for PHY register r"""
    return (0x7C0F ^ (r * 0x1111)) & 0xFFFF


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


class Board:
    """The model with its UART on a TCP socket (tb_soc.cpp +tcp=PORT): works where ptys don't
    (WSL1 rejects tcsetattr on them), and host code reaches it as socket://127.0.0.1:PORT."""

    def __init__(self, sim, div, cov_file, wall):
        self.tcp = free_port()
        args = [sim, f'+tcp={self.tcp}', '+sw=0', f'+uart_div={div}', '+cycles=20000000000']
        if cov_file:
            args.append(f'+cov={cov_file}')
        self.p = subprocess.Popen(args, stdout=subprocess.PIPE, text=True)
        line = self.p.stdout.readline()
        assert line.startswith('UART tcp:'), line
        self.port = f'socket://127.0.0.1:{self.tcp}'
        self.out = []
        threading.Thread(target=self._drain, daemon=True).start()
        self.wall = wall
        self.buf = bytearray()
        self.connect()

    def connect(self):
        end = time.time() + 30
        while True:
            try:
                self.sock = socket.create_connection(('127.0.0.1', self.tcp), timeout=5)
                break
            except OSError:
                if time.time() > end:
                    raise
                time.sleep(0.1)
        self.sock.setblocking(False)

    def disconnect(self):
        """Let another client (the host's own UartLink) have the model's one connection."""
        self.sock.close()
        time.sleep(0.5)                    # the model notices on its next poll

    def _drain(self):
        for line in self.p.stdout:
            self.out.append(line)

    def send(self, b):
        b = bytes(b)
        while b:
            _, w, _ = select.select([], [self.sock], [], 1.0)
            if w:
                n = self.sock.send(b[:1024])
                b = b[n:]
            self._pull(0)

    def _pull(self, t):
        r, _, _ = select.select([self.sock], [], [], t)
        if r:
            d = self.sock.recv(65536)
            if not d:
                raise RuntimeError('model closed the UART connection')
            self.buf += d
            return True
        return False

    def recv(self, n, wall=None):
        end = time.time() + (wall or self.wall)
        while len(self.buf) < n:
            if self.p.poll() is not None:
                raise RuntimeError(f'model exited ({self.p.returncode}): {"".join(self.out[-5:])}')
            if time.time() > end:
                raise TimeoutError(f'got {len(self.buf)} of {n} bytes: {bytes(self.buf[:16])!r}')
            self._pull(0.05)
        out, self.buf = bytes(self.buf[:n]), self.buf[n:]
        return out

    def quiet(self, secs):
        """Drain until nothing arrives for secs of wall time; returns what arrived."""
        got = bytearray(self.buf)
        self.buf = bytearray()
        while self._pull(secs):
            got += self.buf
            self.buf = bytearray()
        return bytes(got)

    def end(self):
        self.send(b'Z')
        assert self.recv(1) == b'z', 'no reply to Z'
        out, _ = self.p.communicate(timeout=300)
        tail = ''.join(self.out) + (out or '')
        assert self.p.returncode == 0, f'model did not pass: {tail[-300:]}'
        return tail


def expect_err(b, code, what):
    r = b.recv(2)
    assert r == bytes([ord('E'), code]), f'{what}: want E{code}, got {r!r}'


# ---- the detector (fw/detect.c) -----------------------------------------------------------
def det_main(b, c, rng):
    import det_export as de
    import det_netdef as nd
    q = de.load_q()

    def frame_bytes(seed):
        f = np.random.default_rng(seed).integers(-128, 128, (nd.IMG_C, nd.IMG_H, nd.IMG_W)).astype(np.int8)
        return f, f.astype(np.uint8).tobytes()

    def good_frame(seed, tag):
        f, raw = frame_bytes(seed)
        b.send(b'F' + raw + bytes([sum(raw) & 0xFF]))
        check_reply(f, tag)

    def check_reply(f, tag):
        r = b.recv(1, wall=600)
        assert r == b'R', f'{tag}: reply {r!r} {b.recv(1) if r == b"E" else b""!r}'
        g = b.recv(nd.GRID_BYTES + 4)
        grid = np.frombuffer(g[:nd.GRID_BYTES], dtype=np.int8).reshape(nd.GRID_C, nd.GRID_H, nd.GRID_W)
        want = de.run_int(q, f)[-1]
        assert (grid == want).all(), f'{tag}: {(grid != want).sum()} grid bytes differ from the integer model'
        cyc = struct.unpack('<I', g[-4:])[0]
        assert 100000 < cyc < 100000000, f'{tag}: cycles {cyc}'
        print(f'  {tag}: grid bit-exact, {cyc} cycles', flush=True)

    b.send(b'P')
    assert b.recv(5) == b'pDET1'
    c.hit('proto:det:ping')

    for cmd in (b'X', b'\x00', b'\xff', b'f', b'I'):     # 'I' is the MNIST build's command
        b.send(cmd)
        expect_err(b, E_UNKNOWN, f'command {cmd!r}')
    c.hit('proto:det:unknown')

    for reg in (0, 1, 2, 3, 17, 31, 0x21):               # 0x21: only the low 5 bits are the register
        b.send(b'M' + bytes([reg]))
        r = b.recv(3)
        want = phy_reg(reg & 31)
        assert r[0] == ord('m') and r[1] | r[2] << 8 == want, f'PHY reg {reg}: {r!r} want {want:#06x}'
    c.hit('proto:det:phy_read')

    good_frame(1, 'frame 1')
    c.hit('proto:det:frame_ok')
    good_frame(2, 'frame 2')
    c.hit('proto:det:frame_twice')

    # bad checksum, then a good frame
    f, raw = frame_bytes(3)
    b.send(b'F' + raw + bytes([(sum(raw) + 1) & 0xFF]))
    expect_err(b, E_CKSUM, 'bad checksum')
    c.hit('proto:det:err_cksum')
    good_frame(4, 'frame after a checksum error')
    c.hit('proto:det:after_err')

    # the line goes quiet mid-frame (100 ms), then a good frame
    b.send(b'F' + raw[:1000])
    expect_err(b, E_TIMEOUT, 'timeout mid-frame')
    c.hit('proto:det:err_timeout_frame')
    # every pixel but no checksum byte
    b.send(b'F' + raw)
    expect_err(b, E_TIMEOUT, 'timeout waiting for the checksum')
    c.hit('proto:det:err_timeout_sum')
    # 'M' and no register byte
    b.send(b'M')
    expect_err(b, E_TIMEOUT, "timeout waiting for M's register")
    c.hit('proto:det:err_timeout_m')
    good_frame(5, 'frame after timeouts')

    # commands sent while the board is busy with a frame: the FIFO fills and overruns, the
    # 64 that fit are all answered, and the overrun isn't blamed on the next frame
    f, raw = frame_bytes(6)
    b.send(b'F' + raw + bytes([sum(raw) & 0xFF]) + b'P' * 100)
    check_reply(f, 'frame with 100 pings queued behind it')
    pings = b.quiet(3.0)
    n = pings.count(b'pDET1')
    assert pings == b'pDET1' * n and n == 64, f'{n} ping replies to 100 pings sent while busy (want the 64 the FIFO holds)'
    c.hit('proto:det:busy_queue')
    good_frame(7, 'frame after an overrun between frames')
    c.hit('proto:det:overrun_before_frame_ignored')

    # the host program's own UART code
    from detect_cam import UartLink
    import serial  # noqa: F401  (UartLink needs pyserial)
    b.disconnect()
    link = UartLink(b.port, 4_000_000, timeout=600)
    assert link.phy(2) == phy_reg(2)
    f, _ = frame_bytes(8)
    grid, cyc = link.infer(f)
    assert (grid == de.run_int(q, f)[-1]).all(), 'host UartLink: grid differs from the integer model'
    link.s.close()
    time.sleep(0.5)
    b.connect()
    c.hit('proto:det:host_link')
    det_weights(b, c)


def det_weights(b, c):
    """'W' and 'T': weights into DDR2 (WMEM=1 build, host/load_weights.py). The model DDR2 starts
    out holding the weights, so the self-test passes until we break a word, then again once
    the host loader has put it back."""
    from load_weights import WeightLink, read_words, BoardError
    import serial  # noqa: F401
    words = read_words()
    b.disconnect()
    s = serial.serial_for_url(b.port, 4_000_000, timeout=600)
    link = WeightLink(s)

    def selftest(want, tag):
        ok, cyc = link.self_test()
        assert ok == want and 1_000_000 < cyc < 3_000_000, f'{tag}: self-test {ok} ({cyc} cycles), want {want}'
        print(f'  {tag}: self-test {"pass" if ok else "fail"} as expected, {cyc} cycles', flush=True)

    selftest(True, 'T with the preloaded weights')
    c.hit('ddr:proto:golden_again')

    for word, n in ((16384 - 4, 8), (16384, 1), (65535, 1)):
        try:
            link.write(word, [bytes(16)] * n)
            raise AssertionError(f'W {word}+{n}: accepted past the weight space')
        except BoardError as e:
            assert e.code == 5, f'W {word}+{n}: error {e.code}'
    c.hit('ddr:proto:err_range')

    # bad checksum: the (correct) words still land, the board says E1
    s.write(b'W' + struct.pack('<HH', 100, 4))
    assert s.read(1) == b'+'
    raw = b''.join(words[100:104])
    s.write(raw + bytes([(sum(raw) + 1) & 0xFF]))
    assert s.read(2) == bytes([ord('E'), E_CKSUM]), 'W with a bad checksum'
    c.hit('ddr:proto:err_cksum')

    # break the first layer's weights: the golden frame must notice
    link.write(0, [bytes(x ^ 0x55 for x in w) for w in words[0:8]])
    selftest(False, 'T with 8 corrupted words')
    c.hit('ddr:proto:golden_bad_weights')

    # the host loader puts them (and the next 1016) back, in its own chunks
    link.load(words[:1024], chunk=200)
    c.hit('ddr:proto:load')
    selftest(True, 'T after the host loader restored them')
    c.hit('ddr:proto:restore')
    s.close()
    time.sleep(0.5)
    b.connect()


def det_overrun(b, c, rng):
    import det_netdef as nd
    raw = np.random.default_rng(9).integers(0, 256, nd.FRAME_BYTES).astype(np.uint8).tobytes()
    b.send(b'P')                            # wait for the power-up self-test to finish
    assert b.recv(5) == b'pDET1'
    b.send(b'F' + raw + bytes([sum(raw) & 0xFF]) + bytes(nd.FRAME_BYTES))   # plenty to finish the count
    r = b.recv(2, wall=600)
    assert r == bytes([ord('E'), E_OVERRUN]), f'frame faster than the firmware: want E3, got {r!r}'
    c.hit('proto:det:err_overrun')
    rest = b.quiet(3.0)                     # the leftover zero bytes: unknown commands
    assert set(rest[i:i + 2] for i in range(0, len(rest), 2)) <= {b'E\x04'}, rest[:20]
    b.send(b'P')
    assert b.recv(5) == b'pDET1'
    c.hit('proto:det:after_overrun')


# ---- MNIST (fw/infer.c) -------------------------------------------------------------------
def rom_images():
    words = [int(l, 16) for l in open(os.path.join(ROOT, 'mem', 'images.hex')) if l.strip()]
    raw = b''.join(w.to_bytes(4, 'little') for w in words)
    return [raw[i * 784:(i + 1) * 784] for i in range(len(raw) // 784)]


def golden_scores():
    txt = open(os.path.join(ROOT, 'fw', 'golden_scores.h')).read()
    body = txt[txt.index('{', txt.index('golden_scores')) + 1:]
    rows = []
    for part in body.split('{')[1:]:
        rows.append([int(x) for x in part.split('}')[0].split(',')])
    return rows


def mnist_main(b, c, rng):
    imgs, gold = rom_images(), golden_scores()

    def image(idx, tag):
        px = bytes(min(255, v << 1) for v in imgs[idx])     # the board stores pixel >> 1
        b.send(b'I' + px + bytes([sum(px) & 0xFF]))
        check(idx, tag)

    def check(idx, tag):
        r = b.recv(1, wall=600)
        assert r == b'R', f'{tag}: reply {r!r}'
        d = b.recv(57)
        pred = d[0]
        scores = list(struct.unpack('<10i', d[1:41]))
        cyc, *layers = struct.unpack('<4I', d[41:57])
        assert scores == gold[idx], f'{tag}: scores {scores} want {gold[idx]}'
        assert pred == max(range(10), key=lambda k: scores[k]), f'{tag}: pred {pred}'
        assert sum(layers) <= cyc, f'{tag}: layer cycles {layers} > total {cyc}'
        print(f'  {tag}: image {idx} scores match, pred {pred}, {cyc} cycles', flush=True)

    b.send(b'P')
    assert b.recv(5) == b'pCNN1'
    c.hit('proto:mnist:ping')
    for cmd in (b'X', b'\x00', b'\xff', b'F', b'M'):     # 'F' and 'M' are the detector's
        b.send(cmd)
        expect_err(b, E_UNKNOWN, f'command {cmd!r}')
    c.hit('proto:mnist:unknown')
    image(0, 'image')
    image(57, 'image')
    c.hit('proto:mnist:image_ok')
    px = bytes(v << 1 for v in imgs[3])
    b.send(b'I' + px + bytes([(sum(px) ^ 0x80) & 0xFF]))
    expect_err(b, E_CKSUM, 'bad checksum')
    c.hit('proto:mnist:err_cksum')
    b.send(b'I' + px[:100])
    expect_err(b, E_TIMEOUT, 'timeout mid-image')
    c.hit('proto:mnist:err_timeout_image')
    b.send(b'I' + px)
    expect_err(b, E_TIMEOUT, 'timeout waiting for the checksum')
    c.hit('proto:mnist:err_timeout_sum')
    image(3, 'image after errors')
    c.hit('proto:mnist:after_err')
    px = bytes(v << 1 for v in imgs[9])
    b.send(b'I' + px + bytes([sum(px) & 0xFF]) + b'P' * 100)
    check(9, 'image with 100 pings queued behind it')
    pings = b.quiet(3.0)
    n = pings.count(b'pCNN1')
    assert pings == b'pCNN1' * n and n == 64, f'{n} ping replies to 100 pings sent while busy'
    c.hit('proto:mnist:busy_queue')
    image(10, 'image after an overrun between images')
    c.hit('proto:mnist:overrun_before_frame_ignored')


def mnist_overrun(b, c, rng):
    px = bytes(range(256)) * 3 + bytes(16)
    b.send(b'P')
    assert b.recv(5) == b'pCNN1'
    b.send(b'I' + px + bytes([sum(px) & 0xFF]) + bytes(400))
    r = b.recv(2, wall=600)
    assert r == bytes([ord('E'), E_OVERRUN]), f'image faster than the firmware: want E3, got {r!r}'
    c.hit('proto:mnist:err_overrun')
    rest = b.quiet(3.0)
    assert set(rest[i:i + 2] for i in range(0, len(rest), 2)) <= {b'E\x04'}, rest[:20]
    b.send(b'P')
    assert b.recv(5) == b'pCNN1'
    c.hit('proto:mnist:after_overrun')


SUITES = {('detect', 'main'): det_main, ('detect', 'overrun'): det_overrun,
          ('infer', 'main'): mnist_main, ('infer', 'overrun'): mnist_overrun}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('sim')
    ap.add_argument('--prog', required=True, choices=['detect', 'infer'])
    ap.add_argument('--div', type=int, default=16)
    ap.add_argument('--suite', default='main', choices=['main', 'overrun'])
    ap.add_argument('--cov')
    ap.add_argument('--run')
    ap.add_argument('--wall', type=float, default=300, help='seconds to wait for a reply')
    a = ap.parse_args()
    run = a.run or f'proto_{a.prog}_{a.suite}'
    c = Coverage(run)
    b = Board(a.sim, a.div, a.cov, a.wall)
    print(f'{run}: model UART on {b.port}, UART_DIV {a.div}', flush=True)
    t0 = time.time()
    try:
        SUITES[(a.prog, a.suite)](b, c, None)
        b.end()
        c.hit(f'proto:{"det" if a.prog == "detect" else "mnist"}:end')
    except Exception:
        b.p.kill()
        raise
    c.save(os.path.join(ROOT, 'dv', 'build', 'fcov', f'{run}.json'))
    print(f'{run}: PASS in {time.time() - t0:.0f} s', flush=True)


if __name__ == '__main__':
    main()
