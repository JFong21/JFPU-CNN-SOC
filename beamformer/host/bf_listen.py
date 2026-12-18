#!/usr/bin/env python3
"""Listen to the beamformer board: direction on a text "radar", optional WAV of the beam audio.

  python3 host/bf_listen.py                 # show the direction live
  python3 host/bf_listen.py --wav beam.wav  # also record the steered audio
  python3 host/bf_listen.py --count 50      # stop after 50 packets

The board broadcasts UDP to port 5006 (255.255.255.255) from 192.168.1.50. Give the PC's
Ethernet port an address in 192.168.1.0/24 (e.g. 192.168.1.10; Linux may drop packets from a
subnet it has no route to) and allow UDP 5006 through the firewall.

Packet layout: see rtl/bf_pkt.sv (and parse() below).
"""
import argparse
import socket
import struct
import sys
import wave

NBEAM = 37
AUDIO_N = 256
FS = 48828.125
PAY_LEN = 16 + 4 * NBEAM + 2 * AUDIO_N


def parse(p):
    """Payload bytes -> dict. Raises ValueError on anything that isn't a beamformer packet."""
    if len(p) != PAY_LEN or p[:2] != b"BF" or p[2] != 1:
        raise ValueError("not a beamformer v1 packet (%d bytes)" % len(p))
    nbeam = p[3]
    seq, blocks = struct.unpack_from("<II", p, 4)
    doa, ang, flags, abeam = struct.unpack_from("<BbBB", p, 12)
    powers = list(struct.unpack_from("<%dI" % nbeam, p, 16))
    audio = list(struct.unpack_from("<%dh" % AUDIO_N, p, 16 + 4 * nbeam))
    return dict(seq=seq, blocks=blocks, doa=doa, angle=ang, quiet=bool(flags & 1),
                manual=bool(flags & 2), raw=bool(flags & 4), audio_beam=abeam,
                powers=powers, audio=audio)


def radar(pkt, width=37):
    """One text line: a bar per beam (-90 left .. +90 right), the loudest marked."""
    shades = " .:-=+*#%@"
    top = max(pkt["powers"]) or 1
    bar = ""
    for b, pw in enumerate(pkt["powers"]):
        bar += "^" if (b == pkt["doa"] and not pkt["quiet"]) else shades[min(9, pw * 9 // top)]
    where = "quiet" if pkt["quiet"] else "%+3d deg" % pkt["angle"]
    mode = " (manual)" if pkt["manual"] else ""
    if pkt["raw"]:
        mode += " (audio: raw mic %d)" % (pkt["audio_beam"] & 7)
    return "-90 [%s] +90  %s%s  blk %d" % (bar, where, mode, pkt["blocks"])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=5006)
    ap.add_argument("--wav", help="write the beam audio to this WAV file")
    ap.add_argument("--count", type=int, default=0, help="stop after this many packets")
    a = ap.parse_args()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("", a.port))
    w = None
    if a.wav:
        w = wave.open(a.wav, "wb")
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(round(FS)))
    n, last_seq, lost = 0, None, 0
    try:
        while not a.count or n < a.count:
            data, _ = s.recvfrom(2048)
            try:
                pkt = parse(data)
            except ValueError:
                continue
            if last_seq is not None and pkt["seq"] != (last_seq + 1) & 0xFFFFFFFF:
                lost += (pkt["seq"] - last_seq - 1) & 0xFFFFFFFF
            last_seq = pkt["seq"]
            n += 1
            if w:
                w.writeframes(struct.pack("<%dh" % AUDIO_N, *pkt["audio"]))
            sys.stdout.write("\r" + radar(pkt) + "  lost %d " % lost)
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        if w:
            w.close()
        print()


if __name__ == "__main__":
    main()
