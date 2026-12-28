"""The Python model (wgref.py + wgpeer.py) against an unmodified wireguard-go, over loopback,
before anything else is compared with the model. Needs root (a TUN device), wireguard-go and
wg (wireguard-tools) on the PATH; skipped otherwise.

    python3 -m pytest -q wg/model/test_peer_wggo.py

1. Linux pings the model through wireguard-go: wireguard-go starts the handshake, the model
   answers it, and answers the pings and UDP echo inside the tunnel with board_reply (what the
   board's hardware does).
2. The model starts the handshake itself (what the board's firmware does when it has something
   to send) and sends a UDP datagram that Linux receives on a normal socket.
"""
import os
import shutil
import socket
import subprocess
import sys
import threading
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import wgpeer as P   # noqa: E402
import wgref as W    # noqa: E402
import wgnet         # noqa: E402

pytestmark = pytest.mark.skipif(
    os.geteuid() != 0 or not shutil.which('wireguard-go') or not shutil.which('wg'),
    reason='needs root, wireguard-go and wg')

PEER_IP, BOARD_IP = '10.7.0.1', '10.7.0.2'


@pytest.fixture
def link():
    port = 51830
    board = P.Peer(wgnet.key('board'), W.x25519_pub(wgnet.key('peer')), bind=('127.0.0.1', port))
    wgnet.wggo_up('wgm0', listen=51831, peer_pub=board.s_pub, endpoint=f'127.0.0.1:{port}',
                  addr=PEER_IP, allowed=BOARD_IP + '/32')
    yield board
    board.close()
    wgnet.wggo_down('wgm0')


def serve_board(board, stop):
    my = int.from_bytes(socket.inet_aton(BOARD_IP), 'big')
    net = int.from_bytes(socket.inet_aton(PEER_IP), 'big')

    def on_packet(pkt, peer):
        r = P.board_reply(pkt, my, net, 0xFFFFFFFF)
        if isinstance(r, bytes):
            peer.send(r)
    while not stop.is_set():
        board.serve(time.monotonic() + 0.2, on_packet)


def test_linux_pings_model(link):
    stop = threading.Event()
    t = threading.Thread(target=serve_board, args=(link, stop), daemon=True)
    t.start()
    try:
        out = subprocess.run(['ping', '-c', '3', '-i', '0.3', '-W', '3', BOARD_IP],
                             capture_output=True, text=True, timeout=30)
        assert ' 0% packet loss' in out.stdout, out.stdout
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(3)
        s.sendto(b'hello through the tunnel', (BOARD_IP, 7))
        data, addr = s.recvfrom(100)
        assert data == b'hello through the tunnel' and addr == (BOARD_IP, 7)
    finally:
        stop.set()
        t.join()


def test_model_initiates(link):
    r = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    r.bind((PEER_IP, 5000))
    r.settimeout(5)
    link.endpoint = ('127.0.0.1', 51831)
    assert link.initiate(timeout=5)
    link.send(P.udp(BOARD_IP, PEER_IP, 4000, 5000, b'from the board'))
    data, addr = r.recvfrom(100)
    assert data == b'from the board' and addr == (BOARD_IP, 4000)
