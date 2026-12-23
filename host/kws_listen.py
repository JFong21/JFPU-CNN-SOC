#!/usr/bin/env python3
"""Print the words the keyword spotter (fw/kws.c on the KWS bitstream) hears.

  python host/kws_listen.py --port COM6            (Windows; /dev/ttyUSB1 on Linux)

The board sends each detected word as a line of text at 1 Mbaud. With SW1 up it also sends every
window's 12 scores as "s <silence> <unknown> <yes> ... <go>"; --scores prints those too.
"""
import argparse
import time

import serial

CLASSES = ["silence", "unknown", "yes", "no", "up", "down", "left", "right", "on", "off", "stop", "go"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=1_000_000)
    ap.add_argument("--scores", action="store_true", help="also print the score lines (board SW1 up)")
    a = ap.parse_args()
    with serial.Serial(a.port, a.baud, timeout=0.5) as s:
        print("listening; say yes, no, up, down, left, right, on, off, stop or go")
        while True:
            line = s.readline().decode("ascii", "replace").strip()
            if not line:
                continue
            if line.startswith("s "):
                if a.scores:
                    v = [int(x) for x in line.split()[1:]]
                    top = max(range(len(v)), key=v.__getitem__)
                    print("   scores: top %-8s %s" % (CLASSES[top], " ".join("%7d" % x for x in v)))
                continue
            print(time.strftime("%H:%M:%S"), line.upper())


if __name__ == "__main__":
    main()
