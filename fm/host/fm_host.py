#!/usr/bin/env python3
"""The PC side of the FM receiver board (fm/): send FM band samples, hear and read what it receives.

The board has no radio. The PC sends the band as 8-bit I/Q at 2.048 Msps (the rtl_sdr format, as
`rtl_sdr -f 98000000 -s 2048000 rec.bin` records it) over Ethernet, 512 samples a datagram, at real-time
pace. The board tunes, demodulates, decodes stereo and RDS, plays the mono mix on its audio jack and
draws the spectrum and station text on VGA; the stereo audio (32 kHz) and RDS groups come back here.

  python fm_host.py demo --seconds 20 --wav out.wav   a made-up band of 7 stations round 98.0 MHz
  python fm_host.py send rec.bin --wav out.wav        a recording (uc8 I/Q; --rate 2400000 if it
                                                      was made at another rate: resampled here)
  python fm_host.py stats                             the board's counters, signal and RDS state
  python fm_host.py config --tune -200 [--mode auto|mono|stereo --deemph off|50|75 --vol 8
                           --maxb 2 --centre 98000 --clear-rds]
  python fm_host.py demo --model                      no board: the bit-exact model receives instead
Options: --board 192.168.7.10 --speed 1.0 (x real time) --tune kHz (sent first) --seed 7
Only receives: nothing here or on the board transmits on any radio band.
"""
import argparse
import os
import socket
import sys
import time
import wave

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import fm_model as M      # noqa: E402
import fm_proto as P      # noqa: E402

PORT, CPORT = 29200, 29201
MODES = {"auto": 0, "mono": 1, "stereo": 2}
DEEMPH = {"off": 0, "50": 1, "75": 2}


def resample(u8, rate):
    """uc8 I/Q at `rate` -> uc8 I/Q at 2.048 Msps (polyphase, good to well below 8-bit noise)"""
    if rate == M.FS:
        return u8
    from fractions import Fraction
    from scipy.signal import resample_poly
    f = Fraction(M.FS, int(rate)).limit_denominator(1000)
    z = (u8[0::2].astype(float) - 127.5) + 1j * (u8[1::2].astype(float) - 127.5)
    z = resample_poly(z, f.numerator, f.denominator)
    out = np.empty(2 * len(z), np.uint8)
    out[0::2] = np.clip(np.round(z.real + 127.5), 0, 255)
    out[1::2] = np.clip(np.round(z.imag + 127.5), 0, 255)
    return out


def write_wav(path, L, R, fs=M.FS_AUD):
    fr = np.stack([np.asarray(L), np.asarray(R)], 1).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(int(fs))
        w.writeframes(fr.tobytes())
    print("wrote %s (%.1f s stereo, %d Hz)" % (path, len(fr) / fs, fs))


class RdsShow:
    """prints PS / RT / PI / PTY / CT as they change"""

    def __init__(self):
        self.dec = M.RdsDecoder()
        self.last = None
        self.n = 0

    def group(self, g):
        self.dec.group(g)
        self.n += 1
        d = self.dec
        now = (d.pi, d.pty, d.ps_text(), d.rt_text(), d.ct)
        if now != self.last:
            self.last = now
            pi = "----" if d.pi is None else "%04X" % d.pi
            ct = ""
            if d.ct:
                mjd, h, m, off = d.ct
                ct = "  CT MJD %d %02d:%02d UTC %+.1f h" % (mjd, h, m, off / 2)
            print("RDS PI %s PTY %2d PS '%s' RT '%s'%s" % (pi, d.pty, d.ps_text(), d.rt_text(), ct))


def cfg_from(a):
    c = {}
    if a.tune is not None:
        c["tune_khz"] = a.tune
    for k, tab in (("mode", MODES), ("deemph", DEEMPH)):
        if getattr(a, k) is not None:
            c[k] = tab[getattr(a, k)]
    for k in ("vol", "maxb"):
        if getattr(a, k) is not None:
            c[k] = getattr(a, k)
    if a.centre is not None:
        c["centre_khz"] = a.centre
    if getattr(a, "clear_rds", False):
        c["rds_clear"] = 1
    return c


def control(a, pl):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(1.0)
    s.sendto(pl, (a.board, CPORT))
    r, _ = s.recvfrom(2048)
    return P.parse_stats(r)


def show_stats(st):
    print("datagrams %(dgrams)d  bad %(bad)d  lost %(lost)d  resync %(resync)d  waits %(wait)d" % st)
    print("audio sent %(asent)d  dropped %(adrop)d  groups dropped %(gdrop)d  samples %(samples)d" % st)
    print("tune %+d kHz  mode %d  de-emphasis %d  volume %d  burst fix %d" %
          (st["tune_khz"], st["mode"], st["deemph"], st["vol"], st["maxb"]))
    print("pilot SNR %.1f dB  stereo %d  blend %d/16  RDS sync %d  PI %s  PTY %d  TP %d  TA %d" % (
        st["p_snr"] * 1927 / 1024 / 10, st["stereo"], st["blend"], st["rds_sync"],
        "%04X" % st["pi"] if st["pi_v"] else "----", st["pty"], st["tp"], st["ta"]))
    print("blocks ok %(blk_ok)d  bad %(blk_bad)d  groups %(groups)d  sync losses %(n_loss)d" % st)
    print("ASRC %.1f ppm  fill %d  underruns %d  resyncs %d" % (
        st["as_step"] * 238418 / 2 ** 26 / 10, st["as_fill"], st["as_under"], st["as_resync"]))


def stream(a, u8):
    """send the band at real-time pace, collect audio and groups; -> (L, R)"""
    if a.model:
        print("model: receiving %.1f s of band" % (len(u8) / 2 / M.FS))
        x = M.receive(u8, cfg_from(a))
        show = RdsShow()
        for g in x["rds"].groups:
            show.group(g)
        return x["L"], x["R"]
    if cfg_from(a):
        show_stats(control(a, P.cfg_datagram(cfg_from(a))))
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 22)
    s.bind(("", 0))
    s.setblocking(False)
    dgs = P.sample_datagrams(u8, a.seed << 20)
    per = P.DG / M.FS / a.speed
    show, Ls, Rs, last = RdsShow(), [], [], None
    t0 = time.perf_counter()

    def drain():
        nonlocal last
        while True:
            try:
                pl, _ = s.recvfrom(2048)
            except BlockingIOError:
                return
            if pl[:3] != b"FMA":
                continue
            seq, groups, L, R = P.parse_audio(pl)
            if last is not None and (seq - last) & 0xFFFF != 1:
                print("(audio datagrams %d .. %d lost)" % (last + 1, seq - 1))
            last = seq
            for g in groups:
                show.group(g)
            Ls.append(L)
            Rs.append(R)

    for k, dg in enumerate(dgs):
        while time.perf_counter() < t0 + k * per:
            drain()
        s.sendto(dg, (a.board, PORT))
    end = time.perf_counter() + 0.3
    while time.perf_counter() < end:
        drain()
    print("sent %d datagrams in %.1f s, %d audio datagrams back, %d groups" % (
        len(dgs), time.perf_counter() - t0, len(Ls), show.n))
    if not Ls:
        return np.zeros(0), np.zeros(0)
    return np.concatenate(Ls), np.concatenate(Rs)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["demo", "send", "stats", "config"])
    ap.add_argument("file", nargs="?")
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--model", action="store_true")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--rate", type=float, default=M.FS)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--wav")
    ap.add_argument("--tune", type=int)
    ap.add_argument("--mode", choices=list(MODES))
    ap.add_argument("--deemph", choices=list(DEEMPH))
    ap.add_argument("--vol", type=int)
    ap.add_argument("--maxb", type=int)
    ap.add_argument("--centre", type=int)
    ap.add_argument("--clear-rds", action="store_true")
    a = ap.parse_args()
    if a.cmd == "stats":
        show_stats(control(a, b"Q"))
        return
    if a.cmd == "config":
        show_stats(control(a, P.cfg_datagram(cfg_from(a))))
        return
    if a.cmd == "demo":
        import fm_tx as T
        print("making %.1f s of the demo band (7 stations round 98.0 MHz) ..." % a.seconds)
        _, (_, u8, _) = T.demo_band(a.seconds, seed=a.seed)
    else:
        if not a.file:
            sys.exit("send needs a file of uc8 I/Q")
        u8 = resample(np.fromfile(a.file, np.uint8), a.rate)
    L, R = stream(a, u8)
    if a.wav and len(L):
        write_wav(a.wav, L, R)


if __name__ == "__main__":
    main()
