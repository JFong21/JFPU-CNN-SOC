#!/usr/bin/env python3
"""Send a signed image to the secure boot ROM (fw/sboot.c, guide 49) over the UART.

    python sboot/host/sb_load.py fw/build/ddrcoremark.signed --port COM6
    python sboot/host/sb_load.py IMG --port socket://127.0.0.1:5557       (the simulation, +tcp=)

The ROM waits for 'L' + length (u32 LE) + the signed file when the image in DDR2 is missing or
refused, checks it, and answers 'K' (good: it starts it) or 'E' and a reason digit:
  1 no image or a bad header        2 no signature block, or the length doesn't add up
  3 signed with another key         4 the signature doesn't match      5 rollback (old version)
"""
import argparse
import struct
import sys

REASONS = {b"1": "no image or a bad header", b"2": "no signature block, or the wrong length",
           b"3": "signed with another key", b"4": "the signature does not match",
           b"5": "older than the board's minimum security version"}


def send(port, blob):
    """port: anything with write() and read(n). Returns (True, None) on 'K', (False, reason) on 'E'."""
    port.write(b"L" + struct.pack("<I", len(blob)))
    for i in range(0, len(blob), 4096):
        port.write(blob[i:i + 4096])
    while True:
        b = port.read(1)
        if not b:
            raise TimeoutError("no answer from the secure boot ROM")
        if b == b"K":
            return True, None
        if b == b"E":
            r = port.read(1)
            return False, REASONS.get(r, "reason %r" % r)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("image", help="a signed image (sboot/host/sbsign.py sign)")
    ap.add_argument("--port", required=True, help="serial port, or socket://host:port")
    ap.add_argument("--baud", type=int, default=1_000_000)
    ap.add_argument("--timeout", type=float, default=60)
    a = ap.parse_args()
    import serial
    s = serial.serial_for_url(a.port, a.baud, timeout=a.timeout)
    ok, why = send(s, open(a.image, "rb").read())
    if not ok:
        sys.exit("refused: " + why)
    print("verified: the ROM is starting it")


if __name__ == "__main__":
    main()
