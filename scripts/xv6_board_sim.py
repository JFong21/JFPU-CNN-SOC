#!/usr/bin/env python3
"""xv6 on the board top, end to end (guide 67): board/nexys_a7_xv6_top.sv with only its pins driven
(sim/tb_xv6_board.cpp): the card model in the slot holds a bootable card (os/xv6/mksdimg.py
--kernel), DDR2 starts empty, and the PHY's RMII pins go to a Linux TAP device.

    sudo xv6_board_sim.py <Vxv6_board_tb> [--port 5591] [--tap xv6tap0] [--uart-div 32] [--log FILE]

Needs root (the TAP device), iproute2, iputils ping. Linux is 192.168.7.1; xv6 192.168.7.2.

Boot 1, a fresh copy of the card image:
  card boot     fw/sdboot.c finds the card, the kernel partition, reads the kernel into DDR2
                (checksum good) and starts it; xv6 finds the card's file system and the NIC
  shell         scripts/xv6_sim.py's shell steps (pipes, files, fork, stressfs) on the card
  keep          a file written for after the reset
  network       udpsend xv6 -> Linux and back (ARP first), Linux pings xv6 (small and 1472 bytes),
                udpecho, xv6 pings Linux
  reset         the CPU reset button (CPU_RESETN): the boot loader reads the card again, xv6
                comes back with the file still there and answers ping again (the NIC and the
                PHY reset with the SoC; DDR2 and the MIG don't)
Boot 2, the slot empty: the boot loader says so and waits for the kernel on the UART.
After boot 1 the card image is checked on the host (os/xv6/fsck.py) and the file read off it.
Exit code 0 when every step passed.
"""
import argparse
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
XV6 = os.path.join(ROOT, "os", "xv6")
sys.path.insert(0, HERE)
from xv6_net_sim import PC_IP, Console, Udp, ping, setup_tap   # noqa: E402
from xv6_sim import STEPS                                      # noqa: E402

BUILD = os.path.join(XV6, "build", "board_test")
IMAGE = os.path.join(XV6, "build", "sd_board.img")
KEEP = "made on the board top"


def start(exe, a, plus, log):
    sim = subprocess.Popen([exe, f"+tcp={a.port}", f"+uart_div={a.uart_div}"] + plus,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    first = ""
    while not first.startswith("UART tcp:"):
        first = sim.stdout.readline()
        if not first:
            sys.exit("xv6-board: the model did not open its UART socket")
    threading.Thread(target=lambda: [print("[model] " + ln, end="") for ln in sim.stdout], daemon=True).start()
    return sim, Console(a.port, log)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sim")
    ap.add_argument("--port", type=int, default=5591)
    ap.add_argument("--tap", default="xv6tap0")
    ap.add_argument("--uart-div", type=int, default=32)
    ap.add_argument("--log", default=None)
    a = ap.parse_args()
    if os.geteuid() != 0:
        sys.exit("xv6-board: needs root for the TAP device (sudo make xv6-board-test)")
    setup_tap(a.tap)
    os.makedirs(BUILD, exist_ok=True)
    card = os.path.join(BUILD, "card.img")
    shutil.copy(IMAGE, card)
    log = open(a.log or os.path.join(BUILD, "uart.txt"), "w")
    results = []

    def step(name, ok, detail=""):
        results.append((name, ok))
        print(f"\n[{'PASS' if ok else 'FAIL'}: {name}{' - ' + detail if detail else ''}]")
        return ok

    t0 = time.time()
    sim, con = start(a.sim, a, [f"+sd_image={card}", f"+tap={a.tap}"], log)
    try:
        boot = con.wait("$ ", 1800)
        ok = boot is not None
        step("card boot: the boot loader read the kernel off the card",
             ok and "sdboot: loading" in boot and "sdboot: kernel from the card" in boot)
        step("card boot: xv6 found the card's file system", ok and "file system at sector 10240" in boot)
        step("card boot: xv6 found the NIC", ok and "nic: 2:4a:46:50:0:2" in boot,
             f"shell after {time.time() - t0:.0f} s")
        if not ok:
            raise SystemExit

        good = True
        for cmd, want in STEPS:
            if cmd.startswith("cat README | grep"):
                continue                         # needs the README's count: xv6-test covers it
            out = con.cmd(cmd, 1800)
            if out is None or (want is None and " f " in " " + out.replace("\n", " ") + " ") or \
                    (want and want not in out):
                good = step(f"shell: {cmd}", False, repr(out))
                break
        if good:
            step("shell steps on the card", True)
        out = con.cmd(f"echo {KEEP} > keep", 600)
        step("keep: a file for after the reset", out is not None)

        ls = __import__("socket").socket(2, 2)          # AF_INET, SOCK_DGRAM
        ls.bind((PC_IP, 9000))
        ls.settimeout(900)

        def answer():
            try:
                d, addr = ls.recvfrom(2000)
                ls.sendto(b"pong:" + d, addr)
            except OSError:
                pass
        threading.Thread(target=answer, daemon=True).start()
        out = con.cmd(f"udpsend {PC_IP} 9000 hello-from-the-board", 900)
        step("network: xv6 udp to linux and back", out is not None and "pong:hello-from-the-board" in out)
        step("network: linux pings xv6", ping("-c 3 -i 0.2 -W 10", 3) == 3)
        step("network: linux pings xv6, 1472 bytes", ping("-c 2 -i 0.2 -W 10 -s 1472 -M do", 2) == 2)
        con.cmd("udpecho 7 &", 60)
        con.wait("listening on port 7", 300)
        u = Udp()
        u.s.settimeout(60)
        step("network: udp echo", all(u.echo(f"echo {k} from linux".encode()) for k in range(3)))
        out = con.cmd(f"ping {PC_IP} 3", 900)
        step("network: xv6 pings linux", out is not None and "3 sent, 3 received" in out)

        # the CPU reset button
        mark = con.mark()
        t1 = time.time()
        sim.send_signal(signal.SIGUSR2)
        again = con.wait("init: starting sh", 1800)
        if again is not None:
            again = con.wait("$ ", 300)
        txt = con.since(mark)
        step("reset: the boot loader read the card again",
             again is not None and "sdboot: kernel from the card" in txt, f"shell after {time.time() - t1:.0f} s")
        out = con.cmd("cat keep", 600) if again is not None else None
        step("reset: the file is still there", out is not None and KEEP in out)
        step("reset: linux pings xv6 again", again is not None and ping("-c 3 -i 0.2 -W 10", 3) == 3)
    finally:
        sim.kill()
        sim.wait()

    # the card, read on the host
    p = subprocess.run([sys.executable, os.path.join(XV6, "fsck.py"), card, "--cat", "/keep"],
                       capture_output=True, text=True)
    step("card image: fsck clean and keep holds the text", p.returncode == 0 and KEEP in p.stdout,
         (p.stdout + p.stderr).strip()[-300:])

    # boot 2: no card in the slot
    sim, con = start(a.sim, a, ["+nocard"], log)
    try:
        out = con.wait("waiting on the UART", 900)
        step("no card: the boot loader says so and waits on the UART",
             out is not None and "sdboot: no card in the slot" in out)
    finally:
        sim.kill()
        sim.wait()

    bad = [n for n, ok in results if not ok]
    print(f"\nXV6-BOARD {'PASS' if not bad else 'FAIL'}: {len(results) - len(bad)}/{len(results)} steps"
          f" in {time.time() - t0:.0f} s" + ("" if not bad else "; failed: " + ", ".join(bad)))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
