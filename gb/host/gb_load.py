#!/usr/bin/env python3
"""Load a cartridge image into the FPGA console over the Nexys A7's USB-UART, then print what the
console sends on its serial port (link cable bytes) until Ctrl+C.

  python gb_load.py catcher.gb --port COM6        (Windows)
  python gb_load.py hello.gb --port /dev/ttyUSB1  (Linux)
  python gb_load.py --reset --port COM6           restart the cartridge already loaded

Protocol (gb/rtl/gb_board.sv, gb_loader), 1 Mbaud 8N1:
  PC -> board  'L', length (3 bytes, little endian), the ROM bytes, 8-bit sum of the bytes
  board -> PC  'K' good, 'E' bad sum, 'T' bytes stopped for 100 ms
  'R' resets the console only (reply 'K').
The board holds up to 256 KiB of ROM (ROM_AW=18 in board/nexys_a7_gb_top.sv) and 32 KiB of
cartridge RAM; a bigger image is refused here. Needs pyserial (pip install pyserial).
"""
import argparse
import sys
import time

ROM_MAX = 1 << 18


def find_port():
    from serial.tools import list_ports
    for p in list_ports.comports():
        # the Nexys A7's FTDI chip shows two ports; the UART is the second (B) one
        if p.vid == 0x0403 and (p.location or "").endswith(".1"):
            return p.device
    ports = [p.device for p in list_ports.comports() if p.vid == 0x0403]
    return ports[-1] if ports else None


def reply(ser, what):
    r = ser.read(1)
    if r != b"K":
        sys.exit(f"{what}: board answered {r!r} (K = good, E = bad sum, T = timeout, nothing = no board)")


def load(ser, rom):
    if len(rom) > ROM_MAX:
        sys.exit(f"ROM is {len(rom)} bytes; the board holds {ROM_MAX}")
    ser.reset_input_buffer()
    n = len(rom)
    ser.write(b"L" + bytes([n & 255, (n >> 8) & 255, n >> 16]))
    for i in range(0, n, 4096):           # chunks keep the gap between bytes far below 100 ms
        ser.write(rom[i:i + 4096])
    ser.write(bytes([sum(rom) & 255]))
    ser.flush()
    reply(ser, "load")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("rom", nargs="?", help=".gb file")
    ap.add_argument("--port", help="serial port (default: find the board)")
    ap.add_argument("--baud", type=int, default=1000000)
    ap.add_argument("--reset", action="store_true", help="only restart the console")
    ap.add_argument("--quiet", action="store_true", help="exit after loading")
    a = ap.parse_args()
    if not a.rom and not a.reset:
        ap.error("give a .gb file or --reset")
    import serial
    port = a.port or find_port()
    if not port:
        sys.exit("no board found: give --port")
    ser = serial.Serial(port, a.baud, timeout=2)
    t = time.time()
    if a.reset:
        ser.write(b"R")
        reply(ser, "reset")
    else:
        rom = open(a.rom, "rb").read()
        load(ser, rom)
        title = rom[0x134:0x143].split(b"\0")[0].decode("ascii", "replace")
        print(f"loaded {len(rom)} bytes in {time.time() - t:.1f} s; cartridge type {rom[0x147]:02x}, title {title}")
    if a.quiet:
        return
    print("serial port output (Ctrl+C to stop):")
    ser.timeout = 0.2
    try:
        while True:
            d = ser.read(256)
            if d:
                sys.stdout.write(d.decode("latin-1"))
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
