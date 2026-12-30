"""The reference model against real memcached (1.6.24, the Ubuntu package): the same request
datagrams go to a fresh memcached over UDP on localhost and through kv_model.KVS, and the
response bytes must be the same (the payloads of each request's datagrams concatenated, since
memcached 1.6 labels every response datagram "0 of 1").

    python3 -m pytest -q kvs/dv/test_memcached.py        (make -C kvs memcached)

Not compared: the VERSION text (ours says -kvs), stats (different counters), and anything that
depends on running out of memory (memcached has 64 MB here and never evicts). cas unique values
ARE compared: both count one per stored item and one per immediate flush_all, from 1.
"""
import os
import shutil
import socket
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "model"))
sys.path.insert(0, HERE)
import kv_model as M      # noqa: E402
import mcgen              # noqa: E402


class Memcached:
    def __init__(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0))
        self.port = self.tport = s.getsockname()[1]
        s.close()
        self.p = subprocess.Popen(["memcached", "-u", "root" if os.geteuid() == 0 else os.environ.get("USER", "nobody"),
                                   "-l", "127.0.0.1", "-p", str(self.port), "-U", str(self.port), "-m", "64"],
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.started = time.time()
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rid = 0
        self.t = None
        for _ in range(50):
            time.sleep(0.05)
            if self.ask(b"version\r\n", timeout=0.1):
                return
        raise RuntimeError("memcached didn't start")

    def ask(self, text, timeout=0.15):
        self.rid = (self.rid + 1) & 0xFFFF
        self.s.sendto(M.request(text, self.rid), ("127.0.0.1", self.port))
        out = b""
        self.s.settimeout(timeout)
        try:
            while True:
                d = self.s.recv(65536)
                if d[:2] == M.request(b"", self.rid)[:2]:
                    out += d[8:]
                self.s.settimeout(0.02)                    # the rest comes right after
        except socket.timeout:
            pass
        return out

    def tcp(self, text, until_close=False):
        """the same commands over TCP, followed by memcached's meta no-op "mn" (answer "MN"),
        which marks the end of the answers; until_close: the commands end the connection (quit)
        or leave it waiting for data (the datagram ended inside a value), so read until it goes
        quiet and start a new connection"""
        if self.t is None:
            self.t = socket.create_connection(("127.0.0.1", self.tport))
        out = b""
        if until_close:
            self.t.sendall(text)
            self.t.settimeout(0.3)
            try:
                while True:
                    d = self.t.recv(65536)
                    if not d:
                        break
                    out += d
            except socket.timeout:
                pass
            self.t.close()
            self.t = None
            return out
        self.t.sendall(text + b"mn\r\n")
        self.t.settimeout(5)
        while not out.endswith(b"MN\r\n"):
            d = self.t.recv(65536)
            assert d, "memcached closed the connection"
            out += d
        return out[:-4]

    def close(self):
        self.p.kill()
        self.p.wait()


def norm(b):
    return b.replace(b"VERSION 1.6.24-kvs\r\n", b"VERSION 1.6.24\r\n")


def run(seed, n, quirky, tcp=False):
    mc = Memcached()
    kv = M.KVS(hb=16, pw=16, npages=64)
    kv.boot_unix = int(mc.started) - 2
    g = mcgen.Gen(seed, quirky=quirky)
    bad = []
    try:
        for i in range(n):
            dg = g.datagram()
            got = norm(kv.execute(dg, 2 + int(time.time() - mc.started)))
            if tcp:
                want = mc.tcp(dg, until_close=kv.stopped in ("incomplete", "quit"))
                if kv.stopped == "incomplete":
                    continue        # memcached holds its answers back while it waits for data
            else:
                want = mc.ask(dg)
            if got != want:
                bad.append((i, dg, want, got))
                if len(bad) >= 5:
                    break
    finally:
        mc.close()
    msg = "\n".join("#%d %r\n  memcached %r\n  model     %r" % b for b in bad)
    assert not bad, msg


needs = pytest.mark.skipif(not shutil.which("memcached"), reason="memcached not installed")


@needs
def test_plain():
    run(1, 1500, quirky=False)


@needs
def test_quirks():
    """over TCP: memcached 1.6.24's UDP side loses track with the odd inputs (answers come back
    under the next request's ID, plus empty "0 of 0" datagrams after a noreply), so the
    protocol's corner cases are compared on its TCP port, which runs the same parser"""
    run(2, 4000, quirky=True, tcp=True)


@needs
def test_hand_cases():
    cases = [b"set a 0 0 1\r\nx\r\nget a b a\r\n", b"gets a\r\n", b"set n 0 0 2\r\n10\r\ndecr n 1\r\nget n\r\n",
             b"incr n 18446744073709551615\r\nget n\r\n", b"set n 0 0 3\r\n 12\r\nincr n 1\r\n",
             b"append n 0 0 2\r\nab\r\ngets n\r\n", b"cas n 0 0 1 999\r\nx\r\n", b"flush_all\r\nget n\r\ngets a\r\n",
             b"set a 0 0 1 noreply\r\nxyz\r\n", b"get a\r\nquit\r\nget a\r\n",
             b"get a\r\nset b 0 0 10\r\nab", b"set " + b"k" * 251 + b" 0 0 1 noreply\r\nx\r\n",
             b"get a " + b"k" * 251 + b" a\r\n", b"delete n x noreply\r\n", b"delete noreply\r\n",
             b"set e 0 -1 1\r\nx\r\nget e\r\n", b"set e 0 99999999999 1\r\nx\r\nget e\r\n",
             b"set e 0 2000000000 1\r\nx\r\nget e\r\n", b"set e 0 3000000 1\r\nx\r\nget e\r\n",
             b"set f 4294967296 0 1\r\nx\r\ngets f\r\n", b"set a 0 0 4294967297\r\nx\r\n", b"stats x\r\n",
             b"flush_all 0 0\r\n", b"flush_all noreply x\r\n", b"verbosity x y z\r\n", b"gat 10\r\n",
             # NUL bytes: memcached reads a line as a C string, but a value may hold them
             b"set a 65\x00535 1000 1\r\n9\r\nget a\r\n", b"set v 0 0 5\r\n12\x00ab\r\nincr v 1\r\nget v\r\n",
             b"set w 0 0 3\r\n\x0012\r\nincr w 1\r\n", b"get v\x00zz\r\nget v w\r\x00\r\n", b"flush_all\x00 junk\r\n",
             b"gets \x00v\r\n", b"set n\x00 0 0 1\r\nx\r\n", b"incr v 1\x002\r\n",
             b"verbosity x\r\nverbosity -1\r\nverbosity 5x noreply\r\nverbosity noreply\r\nverbosity 1 2\r\n",
             b"verbosity 99999999999\r\nverbosity +3\r\nverbosity -0\r\n"]
    mc = Memcached()
    kv = M.KVS(hb=16, pw=16, npages=64)
    kv.boot_unix = int(mc.started) - 2
    try:
        for c in cases:                            # (over TCP, as test_quirks)
            got = norm(kv.execute(c, 2 + int(time.time() - mc.started)))
            want = mc.tcp(c, until_close=kv.stopped in ("incomplete", "quit"))
            if kv.stopped != "incomplete":
                assert got == want, (c, want, got)
    finally:
        mc.close()
