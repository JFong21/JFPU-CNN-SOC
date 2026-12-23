#!/usr/bin/env python3
"""PC side of the acoustic modem: talk to the Nexys A7 by sound, or drive it over its UART.

The modem itself is model/ammodel.py, the same code the RTL is tested against, so what this
script sends and hears is exactly what the board sends and hears.

  am_pc.py send "hello board" [--mode 1] [--wav out.wav]   play a message (or only write a WAV)
  am_pc.py listen [--seconds 20] [--wav in.wav]           record (or read a WAV) and decode
  am_pc.py board-send "text" --port COM6                   make the board send a line by sound
  am_pc.py board-monitor --port COM6                       print what the board hears

Playing and recording need `pip install sounddevice` (and the board-* commands `pip install
pyserial`); --wav works with numpy and scipy only. The board's sample rate is 100 MHz / 2048 =
48828.125 Hz; a sound card runs at 48 kHz, so audio is resampled by 3072/3125 on the way out and
3125/3072 on the way in. A small speaker pointed at the board's microphone (the hole next to the
audio jack) from 10-30 cm works best; across a desk, use mode 2 or 3 (see docs/mer.md).
"""
import argparse
import os
import sys

import numpy as np
from scipy import signal
from scipy.io import wavfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import ammodel as M          # noqa: E402

PC_FS = 48000
UP, DOWN = 3072, 3125        # 48828.125 * 3072 / 3125 = 48000


def to_pc(x16):
    """Board-rate 16-bit samples -> float audio at 48 kHz, 0.25 s of silence around it."""
    y = signal.resample_poly(np.asarray(x16, float) / 32768, UP, DOWN)
    pad = np.zeros(PC_FS // 4)
    return np.concatenate([pad, y, pad]).astype(np.float32)


def from_pc(y, fs):
    """Recorded audio (any rate) -> what the board's front end would hand the receiver:
    board rate, the front end's ~500 Hz high-pass, 16-bit at a level the detector likes."""
    y = np.asarray(y, float)
    if y.ndim > 1:
        y = y.mean(axis=1)
    if fs != PC_FS:
        g = np.gcd(int(fs), PC_FS)
        y = signal.resample_poly(y, PC_FS // g, int(fs) // g)
    y = signal.resample_poly(y, DOWN, UP)
    b, a = signal.butter(1, 500, "highpass", fs=M.FS)
    y = signal.lfilter(b, a, y)
    peak = np.max(np.abs(y)) or 1.0
    return np.clip(np.round(y * 16000 / peak), -32768, 32767).astype(np.int64)


def cmd_send(a):
    x = M.tx(a.text.encode(), a.mode, vol=3)
    y = to_pc(x) * a.gain
    print("%d bytes, mode %d (%d copies per coded bit): %d symbols, %.2f s"
          % (len(a.text.encode()), a.mode, M.REPS[a.mode], len(x) // M.SYM, len(x) / M.FS))
    if a.wav:
        wavfile.write(a.wav, PC_FS, (y * 32767).astype(np.int16))
        print("wrote", a.wav)
        return
    import sounddevice as sd
    sd.play(y, PC_FS, blocking=True)


def decode(x16):
    for e in M.rx(x16):
        if e["ok"]:
            print("message (mode %d): %r" % (e["mode"], e["data"].decode("utf-8", "replace")))
        elif e["hdr_ok"]:
            print("a frame of %d bytes, mode %d: CRC failed" % (e["len"], e["mode"]))
        elif a_verbose:
            print("preamble at sample %d, %s" % (e["det"], "no header" if e.get("ver", (1,))[0]
                                                  else "failed the frame check"))


def cmd_listen(a):
    if a.wav:
        fs, y = wavfile.read(a.wav)
        if y.dtype.kind == "i":
            y = y / float(np.iinfo(y.dtype).max)
    else:
        import sounddevice as sd
        print("listening for %g s ..." % a.seconds)
        fs = PC_FS
        y = sd.rec(int(a.seconds * fs), samplerate=fs, channels=1, blocking=True)[:, 0]
    decode(from_pc(y, fs))


def cmd_board_send(a):
    import serial
    data = a.text.encode()[:M.MAXLEN]
    with serial.Serial(a.port, 115200, timeout=1) as s:
        s.write(data + b"\n")
    print("sent %d bytes to the board; it plays them in the mode on SW3..2" % len(data))


def cmd_board_monitor(a):
    import serial
    with serial.Serial(a.port, 115200, timeout=0.5) as s:
        print("listening to the board on %s (Ctrl-C to stop)" % a.port)
        while True:
            line = s.readline()
            if line:
                print(line.decode("utf-8", "replace").rstrip("\r\n"))


a_verbose = False


def main():
    global a_verbose
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-v", "--verbose", action="store_true")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("send")
    p.add_argument("text")
    p.add_argument("--mode", type=int, default=1, choices=range(4))
    p.add_argument("--gain", type=float, default=0.8)
    p.add_argument("--wav")
    p.set_defaults(fn=cmd_send)
    p = sub.add_parser("listen")
    p.add_argument("--seconds", type=float, default=15)
    p.add_argument("--wav")
    p.set_defaults(fn=cmd_listen)
    p = sub.add_parser("board-send")
    p.add_argument("text")
    p.add_argument("--port", required=True)
    p.set_defaults(fn=cmd_board_send)
    p = sub.add_parser("board-monitor")
    p.add_argument("--port", required=True)
    p.set_defaults(fn=cmd_board_monitor)
    a = ap.parse_args()
    a_verbose = a.verbose
    a.fn(a)


if __name__ == "__main__":
    main()
