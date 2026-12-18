# 5. Network and display

## What goes out on the wire

Every 256 audio samples (5.24 ms, ~191 packets/s) the board broadcasts one UDP packet:

| layer | bytes | content |
|---|---|---|
| preamble + SFD | 8 | 7 x `55`, `D5`: lets the receiver lock on |
| Ethernet | 14 | to `ff:ff:ff:ff:ff:ff` (everyone), from `02:4a:46:00:00:bf`, type IPv4 |
| IPv4 | 20 | from 192.168.1.50 to 255.255.255.255, UDP, don't-fragment, checksum |
| UDP | 8 | port 5006 -> 5006, length, checksum 0 (= "none", allowed in IPv4) |
| payload | 676 | see below |
| FCS | 4 | CRC-32 of everything from the Ethernet header on |

Payload (little-endian, `rtl/bf_pkt.sv` and `host/bf_listen.py: parse()`):

| offset | type | field |
|---|---|---|
| 0 | 2 chars | `BF` |
| 2 | u8 | version 1 |
| 3 | u8 | number of beams, 37 |
| 4 | u32 | packet sequence number (gaps = lost packets) |
| 8 | u32 | blocks completed so far (0 = no estimate yet) |
| 12 | u8 | direction: index of the loudest beam |
| 13 | i8 | its angle, degrees |
| 14 | u8 | flags: bit 0 quiet, bit 1 manual steering, bit 2 raw mic audio |
| 15 | u8 | beam the audio comes from, or 0x80 + mic number in raw mode |
| 16 | 37 x u32 | mean power of every beam over the last block |
| 164 | 256 x i16 | audio of that beam, 48828 Hz |

That's ~1 Mbit/s, 1% of a 100 Mbit/s link.

**Why broadcast?** Sending to one PC would need its MAC address, which means ARP (asking
"who has 192.168.1.10?" and parsing the reply), which means a receiver. Broadcast needs none of
that: the hardware is transmit-only, and every PC on the cable sees the packets.

**Why every header byte is a constant.** The length, addresses and ports never change, so the
IP header checksum never changes either. `udp_tx.sv: make_hdr()` builds all 42 header bytes,
checksum included, as a constant function at elaboration. Only the payload and the CRC are
computed at run time. `model/bfmodel.py: eth_frame()` builds the same frame independently
(with Python's `zlib.crc32`) and the tests compare every byte.

## RMII and the CRC

The Nexys A7's LAN8720A PHY talks RMII: 2 data bits per clock at 50 MHz = 100 Mbit/s, each byte
least-significant pair first. `udp_tx` sends one dibit per clock: a byte takes 4 clocks; the
next payload byte is fetched from the RAM during the current one.

Ethernet's FCS is CRC-32 (polynomial 0x04C11DB7, processed bit-reversed as 0xEDB88320, start
value all ones, final value inverted). Since data leaves LSB first, the CRC is updated two bits
per clock as the dibits go out, and after the last payload dibit its inverted value is sent.

The PHY needs a reset pulse after power-up (the board top holds `ETH_RSTN` low for 10 ms) and
then auto-negotiates by itself. No MDIO setup is needed for 100 Mbit/s full duplex.

## On the PC

```sh
python3 host/bf_listen.py                  # live text radar
python3 host/bf_listen.py --wav beam.wav   # and record the steered audio
```

```
-90 [ ..::-=+*#^#*+=-::..            ] +90  -25 deg  blk 512  lost 0
```

Give the PC's wired port an address (e.g. 192.168.1.10/24) so it brings the link up, and let
UDP 5006 through the firewall (Windows asks the first time python listens).

## LEDs and 7-segment

- **LED15..LED0**: one LED under the direction, LED15 (left) = -90 deg (mic 0's end),
  LED0 = +90 deg. All off when quiet.
- **Right 4 digits**: the angle, e.g. ` -45°` (the degree sign is segments a, b, f, g), or
  `----` when quiet.
- **Left 4 digits**: `P` and log2 of the loudest beam's mean power, e.g. `P 25`. Set
  **SW4..0** a few counts above what the display shows in a quiet room, and it blanks
  until something louder speaks up. `P-` (a dash) marks manual steering.
- **SW15** on: audio, LEDs and display follow beam **SW13..8** (clamped to 36) instead.
- **SW14** on (wiring check): the packets' audio is one raw microphone, **SW10..8**, right after
  its filters, instead of a beam. Direction finding carries on as usual.
