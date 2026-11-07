#!/usr/bin/env python3
"""detect_cam.UdpLink against a fake board on localhost: no hardware, no model, a few seconds.

  python host/test_udp_link.py

The reply carries no frame id, so a reply that comes in after the host gave up on its frame
must not be taken as the next frame's answer. The fake board answers frame 1 late (after the
host's timeout) and frame 2 on time; frame 2 must get its own grid, not frame 1's.
"""
import os
import socket
import struct
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import detect_cam as dc
nd = dc.nd


def fake_board(sock, delays):
    """Collect each frame's packets, reply 'R' + a grid filled with the frame's first pixel."""
    want = nd.FRAME_BYTES
    got, first = {}, {}
    k = 0
    while k < len(delays):
        b, peer = sock.recvfrom(2048)
        fid, off = struct.unpack('<HI', b[2:8])
        got[fid] = got.get(fid, 0) + len(b) - 8
        if off == 0:
            first[fid] = b[8]
        if got[fid] == want:
            grid = bytes([first[fid]]) * nd.GRID_BYTES
            reply = b'R' + grid + struct.pack('<I', 1000 + k)
            threading.Timer(delays[k], sock.sendto, (reply, peer)).start()
            k += 1


def main():
    board = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    board.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 22)
    board.bind(('127.0.0.1', 0))
    port = board.getsockname()[1]
    dc.UDP_PORT = port
    timeout = 0.3
    threading.Thread(target=fake_board, args=(board, [2 * timeout, 0.0, 0.0]), daemon=True).start()

    link = dc.UdpLink('127.0.0.1', timeout=timeout)
    frames = [np.full((nd.FRAME_BYTES,), v, dtype=np.uint8) for v in (11, 22, 33)]
    try:
        link.infer(frames[0])
        print('FAIL: frame 1 should have timed out')
        return 1
    except socket.timeout:
        pass
    time.sleep(3 * timeout)                     # frame 1's late reply is now waiting in the socket
    ok = True
    for i in (1, 2):
        grid, _ = link.infer(frames[i])
        v = int(grid.reshape(-1)[0]) & 0xFF
        want = int(frames[i][0])
        print(f'frame {i + 1}: reply grid {v}, want {want}', '' if v == want else '<- a stale reply')
        ok &= v == want
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
