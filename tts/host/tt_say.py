#!/usr/bin/env python3
"""Talk to the talking keyboard from a PC, or hear what it would say without a board.

    python3 tts/host/tt_say.py COM6 "Hello there. How are you?"       type the text over the USB-UART
    python3 tts/host/tt_say.py --model "Hello there." --wav hello.wav the bit-exact model instead, to a WAV
    options: --word / --spell (as SW0 / SW1), --speed 6|8|10|12, --pitch 100|125|160|200 (model only:
             on the board these are the switches), --gap 0.0 seconds between characters (board),
             --textbook (model only: the first, hand-written voice instead of the tuned one)

On the board the UART is 115,200 baud 8N1, receive only (the board never answers). Enter (CR) ends a
sentence; this script adds one at the end. Esc (\\x1b) stops the speech at once.
"""
import argparse
import os
import sys
import time
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "model"))


def model_wav(text, path, word=False, spell=False, spd=8, f0top=125):
    import numpy as np
    import tts_model as M
    import ui as U
    ed = U.Editor()
    for ch in text + "\r":
        ed.key(ord(ch), word=word, spell=spell)
    f = M.Front()
    for b in ed.out:
        if b != "abort":
            f.feed(b)
    x, _ = M.render(f.out, spd=spd, f0top=f0top)
    y = M.up48(x)
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(round(M.FS * 3)))
        w.writeframes(np.asarray(y, np.int16).tobytes())
    return len(y) / (M.FS * 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", help="serial port of the board (COM6, /dev/ttyUSB1)")
    ap.add_argument("text")
    ap.add_argument("--model", action="store_true")
    ap.add_argument("--wav", default="say.wav")
    ap.add_argument("--word", action="store_true")
    ap.add_argument("--spell", action="store_true")
    ap.add_argument("--speed", type=int, default=8)
    ap.add_argument("--pitch", type=int, default=125)
    ap.add_argument("--gap", type=float, default=0.0)
    ap.add_argument("--textbook", action="store_true")
    a = ap.parse_args()
    if a.textbook:
        os.environ["TTS_VOICE"] = "textbook"         # read when the model's tables load
    if a.model or not a.port:
        s = model_wav(a.text, a.wav, a.word, a.spell, a.speed, a.pitch)
        print("wrote %s (%.1f s, 48.8 kHz)" % (a.wav, s))
        return
    import serial                                    # pip install pyserial
    with serial.Serial(a.port, 115200) as p:
        for ch in a.text.encode("ascii", "replace") + b"\r":
            p.write(bytes([ch]))
            if a.gap:
                time.sleep(a.gap)
        p.flush()
    print("sent %d characters" % (len(a.text) + 1))


if __name__ == "__main__":
    main()
