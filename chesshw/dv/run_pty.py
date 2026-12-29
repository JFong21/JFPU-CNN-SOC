#!/usr/bin/env python3
"""Build and run the whole board in simulation with its UART on a pseudo-terminal.

    python3 chesshw/dv/run_pty.py            (make -C chesshw pty)

It prints the device name (e.g. /dev/pts/3); then, in another shell:
    python3 chesshw/host/ch_uci.py --port /dev/pts/3
speaks UCI to the simulated board, or put that command in a chess GUI. The simulation runs
about 1/2000 of real time, so use small node limits (go nodes 2000) rather than clock time.
"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from test_engine import BUILD            # noqa: E402

SRCS = [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "board.f")) if l.strip()] + \
    [os.path.join(ROOT, "board", "nexys_a7_chess_top.sv"), os.path.join(HERE, "tb", "chess_pty_tb.sv"),
     os.path.join(HERE, "tb", "uart_pty.c")]


def build():
    obj = os.path.join(BUILD, "obj_pty")
    exe = os.path.join(obj, "Vchess_pty_tb")
    deps = SRCS + [os.path.join(ROOT, "rtl", "ch_tables.svh"), os.path.join(ROOT, "rtl", "ch_art.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    cmd = ["verilator", "--binary", "--timing", "-j", "0", "-O3", "-Wno-fatal", "-Wno-lint", "-Wno-style",
           "-Wno-UNOPTFLAT", "-Wno-INITIALDLY", "-I" + os.path.join(ROOT, "rtl"), "--top-module", "chess_pty_tb",
           "--Mdir", obj, "-o", "Vchess_pty_tb"] + SRCS
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


if __name__ == "__main__":
    exe = build()
    sys.stdout.flush()
    os.execv(exe, [exe] + sys.argv[1:])
