#!/usr/bin/env python3
"""The language model on the whole SoC (make llm-test, guide 46).

  llm_soc_test.py <Vsoc_top> <model.hex> [n_soft]

1. The matrix-engine run: the simulated SoC generates until its 128-character context is full;
   the bytes are read off its UART (a pseudo-terminal) and must equal, character for character,
   the PC reference (llm/model/llm_ref.c: fw/llm_model.h compiled for the PC) and the Python
   integer model (llm/model/llmint.py).
2. The software-only run (SW0 = 1, the core's own nn.mac, n_soft characters, default 16): the
   same text's start, and its cycles per token.
Prints both runs' numbers and the tokens per second they mean at 100 MHz.
"""
import os
import re
import select
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
PROMPT = "JULIET:\n"


def run_soc(sim, sw):
    p = subprocess.Popen([sim, "+pty", "+sw=0x%x" % sw, "+cycles=2000000000"], stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True)
    line = p.stdout.readline()
    assert line.startswith("UART pty:"), line
    fd = os.open(line.split(":", 1)[1].strip(), os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    import termios
    import tty
    tty.setraw(fd)
    uart = b""
    out = ""
    os.set_blocking(p.stdout.fileno(), False)
    while True:
        r, _, _ = select.select([fd, p.stdout], [], [], 1.0)
        if fd in r:
            try:
                uart += os.read(fd, 4096)
            except OSError:
                pass
        if p.stdout in r:
            chunk = p.stdout.read()
            if chunk:
                out += chunk
        if p.poll() is not None:
            break
    rest = p.stdout.read()
    out += rest or ""
    try:
        while True:
            b = os.read(fd, 4096)
            if not b:
                break
            uart += b
    except OSError:
        pass
    os.close(fd)
    del termios
    if p.returncode or "SIM PASS" not in out:
        print(out)
        sys.exit("SoC run failed")
    m = re.search(r"llm: chars (\d+) cycles (\d+) prompt\+first (\d+) per_token (\d+) engine_busy (\d+) "
                  r"ddr_words (\d+) errors (\d+)", out)
    stats = dict(zip(("chars", "cycles", "first", "per_token", "engine", "words", "errors"), map(int, m.groups())))
    return uart.decode(), out, stats


def main():
    sim, hexf = sys.argv[1], sys.argv[2]
    n_soft = int(sys.argv[3]) if len(sys.argv) > 3 else 16
    ref_bin = os.path.join(REPO, "build", "llm_ref")
    os.makedirs(os.path.dirname(ref_bin), exist_ok=True)
    subprocess.run(["cc", "-O2", "-Wall", "-I" + os.path.join(REPO, "fw"),
                    os.path.join(REPO, "llm", "model", "llm_ref.c"), "-o", ref_bin], check=True)
    ref = subprocess.run([ref_bin, hexf, "0"], check=True, capture_output=True, text=True).stdout.rstrip("\n")
    py = subprocess.run([sys.executable, os.path.join(REPO, "llm", "model", "llmint.py"), "gen", "0"],
                        check=True, capture_output=True, text=True).stdout.rstrip("\n")
    assert py == ref, "the Python integer model and the C reference disagree:\n%s\n---\n%s" % (py, ref)

    uart, out, hw = run_soc(sim, 0)
    print("SoC UART, matrix engine:\n" + uart)
    assert uart == ref, "the SoC's UART text differs from the PC reference:\n%r\n%r" % (uart, ref)
    assert hw["errors"] == 0 and hw["chars"] == 128 - (len(PROMPT) - 1)
    print("== identical to the PC reference and the Python integer model (%d characters)" % hw["chars"])

    uart_s, out_s, sw = run_soc(sim, 1 | n_soft << 8)
    assert uart_s == ref[:len(PROMPT) + n_soft], "the software-only run's text differs:\n%r" % uart_s
    print("== software-only run: the same first %d characters" % n_soft)
    _, _, hw16 = run_soc(sim, n_soft << 8)

    def tps(c):
        return 100e6 / c
    print("cycles per token at 100 MHz (after the prompt):")
    print("  matrix engine, whole context (positions 8-127): %8d  = %6.1f tokens/s  (engine busy %d%%)"
          % (hw["per_token"], tps(hw["per_token"]), round(100 * hw["engine"] / hw["cycles"])))
    print("  matrix engine, first %d characters:            %8d  = %6.1f tokens/s" % (n_soft, hw16["per_token"], tps(hw16["per_token"])))
    print("  software only, first %d characters:            %8d  = %6.1f tokens/s" % (n_soft, sw["per_token"], tps(sw["per_token"])))
    print("  speed-up over the same characters: %.1fx" % (sw["per_token"] / hw16["per_token"]))
    print("LLM-TEST PASS")


if __name__ == "__main__":
    main()
