"""The PC side of the galaxy simulator: makes a starting galaxy, sends it to the board over UDP
(port 28940, gx/README.md "Protocol"), starts it, and reads stars back. Also runs the same thing
through the bit-exact model to make pictures without a board.

  python3 gx_host.py send collision --n 8192 [--board 192.168.7.10]   load a scene and run it
  python3 gx_host.py query                                            the board's counters
  python3 gx_host.py pause | go | step 100
  python3 gx_host.py check --n 512 --steps 50                         board vs model, star by star
  python3 gx_host.py model disc --n 1024 --steps 400 --out disc.gif   the model's movie (no board)
  python3 gx_host.py bench                                            steps per second vs star count

Scenes: plummer, disc, collision, toomre (model/gx_scene.py).
"""
import argparse
import os
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import numpy as np        # noqa: E402

import gx_model as M      # noqa: E402
import gx_scene as S      # noqa: E402


class UdpLink:
    """the real board: a UDP socket"""

    def __init__(self, ip="192.168.7.10", port=M.PORT):
        self.addr = (ip, port)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("", 0))

    def send(self, payload):
        self.s.sendto(payload, self.addr)

    def recv(self, timeout):
        self.s.settimeout(timeout)
        try:
            d, a = self.s.recvfrom(2048)
            return d
        except socket.timeout:
            return None


class Client:
    """the protocol over a link (UdpLink, or the simulated cable in gx/dv/test_board.py)"""

    def __init__(self, link, timeout=2.0, tries=3):
        self.link = link
        self.timeout = timeout
        self.tries = tries
        self.got = []

    def _wait(self, kind, timeout):
        t = time.monotonic() + timeout
        while time.monotonic() < t:
            d = self.link.recv(max(0.01, t - time.monotonic()))
            if d is None:
                continue
            if d[:3] == kind:
                return d
            self.got.append(d)
        return None

    def ask(self, payload, kind=b"GXS", timeout=None):
        for _ in range(self.tries):
            self.link.send(payload)
            d = self._wait(kind, timeout or self.timeout)
            if d is not None:
                return d
        raise TimeoutError("no answer to %r" % payload[:1])

    def query(self):
        return M.parse_stats(self.ask(b"Q"))

    def pause(self):
        return M.parse_stats(self.ask(b"P"))

    def go(self):
        return M.parse_stats(self.ask(b"G"))

    def set_n(self, n):
        return M.parse_stats(self.ask(M.n_dgram(n)))

    def config(self, **cfg):
        return M.parse_stats(self.ask(M.cfg_dgram(cfg)))

    def view(self, **v):
        return M.parse_stats(self.ask(M.view_dgram(v)))

    def step(self, n, timeout=60.0):
        """run n steps and wait for them (not retried: a retry would run more)"""
        self.link.send(M.step_dgram(n))
        d = self._wait(b"GXS", timeout)
        if d is None:
            raise TimeoutError("steps not done")
        return M.parse_stats(d)

    def load(self, recs, i0=0, pace=0.0):
        """send stars (the board should be paused); checks the board's load counter"""
        before = self.query()["loaded"]
        for a in range(0, len(recs), M.LMAX):
            self.link.send(M.load_dgram(i0 + a, recs[a:a + M.LMAX]))
            if pace:
                time.sleep(pace)
        st = self.query()
        if st["loaded"] - before != len(recs):
            raise IOError("board loaded %d of %d stars" % (st["loaded"] - before, len(recs)))
        return st

    def dump(self, i0, cnt):
        out = []
        for a in range(i0, i0 + cnt, M.LMAX):
            k = min(M.LMAX, i0 + cnt - a)
            i, recs = M.parse_dump(self.ask(M.dump_dgram(a, k), b"GXD"))
            assert i == a and len(recs) == k
            out += recs
        return out

    def send_scene(self, recs, cfg=None, view=None, run=True):
        self.pause()
        self.config(**(cfg or {}))
        self.set_n(0)
        self.load(recs)
        st = self.set_n(len(recs))
        if view:
            self.view(**view)
        if run:
            st = self.go()
        return st


def model_movie(name, n, steps, out, every=8, seed=1, cfg=None, view=None):
    """the bit-exact model's frames as an animated GIF (and the last frame as PNG)"""
    from PIL import Image
    c = dict(M.CFG_DEF, **(cfg or {}))
    pos, vel, m, col = S.scene(name, n, seed, c)
    sim = M.Sim()
    sim.cfg = c
    sim.load(0, S.to_recs(pos, vel, m, col, c))
    sim.set_n(n)
    v = dict(M.VIEW_DEF, **S.VIEWS.get(name, {}), **(view or {}))
    v["trails"] = 2
    fb = np.zeros(M.W * M.H, np.int64)
    frames = []
    for k in range(0, steps + 1, every):
        if k:
            sim.step(every)
        fb = M.decay(fb, v["trails"])
        fb = M.render(fb, sim.pos18(), sim.c[:n], v)
        frames.append(Image.fromarray(M.to_rgb(M.screen(fb))[::2, ::2]))
    frames[0].save(out, save_all=True, append_images=frames[1:], duration=40, loop=0)
    frames[-1].save(os.path.splitext(out)[0] + ".png")
    return sim


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["send", "query", "pause", "go", "step", "check", "model", "bench", "view"])
    ap.add_argument("arg", nargs="?", default="collision")
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--n", type=int, default=4096)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--ks", type=int, default=M.CFG_DEF["ks"])
    ap.add_argument("--ds", type=int, default=M.CFG_DEF["ds"])
    ap.add_argument("--eps2", type=int, default=M.CFG_DEF["eps2"])
    ap.add_argument("--spf", type=int, default=0)
    ap.add_argument("--out", default="galaxy.gif")
    a = ap.parse_args()
    cfg = dict(ks=a.ks, ds=a.ds, eps2=a.eps2, spf=a.spf)
    if a.cmd == "model":
        model_movie(a.arg, a.n, a.steps, a.out, seed=a.seed, cfg=cfg)
        print("wrote", a.out)
        return
    c = Client(UdpLink(a.board))
    if a.cmd == "query":
        for k, v in c.query().items():
            print("%-9s %s" % (k, v))
    elif a.cmd == "pause":
        print(c.pause())
    elif a.cmd == "go":
        print(c.go())
    elif a.cmd == "step":
        print(c.step(int(a.arg)))
    elif a.cmd == "send":
        pos, vel, m, col = S.scene(a.arg, a.n, a.seed, cfg)
        st = c.send_scene(S.to_recs(pos, vel, m, col, cfg), cfg, view=S.VIEWS.get(a.arg))
        print("running %d stars" % st["n"])
    elif a.cmd == "check":
        pos, vel, m, col = S.scene("disc", a.n, a.seed, cfg)
        recs = S.to_recs(pos, vel, m, col, cfg)
        c.send_scene(recs, cfg, run=False)
        sim = M.Sim()
        sim.cfg = dict(M.CFG_DEF, **cfg)
        sim.load(0, recs)
        sim.set_n(a.n)
        st = c.step(a.steps)
        sim.step(a.steps)
        got = c.dump(0, a.n)
        bad = sum(g != r for g, r in zip(got, sim.recs(0, a.n)))
        print("%d steps, %d clocks a step: %d of %d stars differ from the model" % (st["steps"], st["step_clk"], bad, a.n))
        sys.exit(1 if bad else 0)
    elif a.cmd == "bench":
        for n in (256, 512, 1024, 2048, 4096, 8192):
            pos, vel, m, col = S.scene("plummer", n, 1, cfg)
            c.send_scene(S.to_recs(pos, vel, m, col, cfg), cfg, run=False)
            st = c.step(8)
            print("%5d stars: %8d clocks a step = %7.1f steps/s at 100 MHz" % (n, st["step_clk"], 1e8 / st["step_clk"]))


if __name__ == "__main__":
    main()
