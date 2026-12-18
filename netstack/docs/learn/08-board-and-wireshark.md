# 08 On the board, with Wireshark

## What you need

* The Nexys A7-100T, its USB cable, and an Ethernet cable.
* A PC with an Ethernet port (or a USB Ethernet adapter). A direct cable works: every modern
  port swaps the pairs itself (auto MDI-X). A switch in between works too.
* Vivado 2023.2 to build (or a bitstream someone built), and
  [Wireshark](https://www.wireshark.org) to watch.

## 1. Build and program

```
cd netstack
vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
```

That writes `build/nexys_a7_net.bit` and the reports (`timing_summary.txt` has one line with
the worst setup and hold slack; both must be positive). Program it with the Hardware Manager,
or with the repo's `scripts/program.tcl`:

```
vivado -mode batch -source ../scripts/program.tcl -tclargs build/nexys_a7_net.bit
```

The Ethernet jack's LEDs should light within a second or two: the PHY has negotiated a link.
LED15..8 show `00001010` = 10, the last number of the board's IP.

## 2. Give the PC an address on the same subnet

The board is 192.168.7.10. Put the PC's Ethernet port on 192.168.7.1, mask 255.255.255.0, no
gateway, so it doesn't try to send internet traffic through the board.

* **Windows:** Settings, Network & internet, Ethernet, IP assignment, Edit, Manual, IPv4 on:
  IP `192.168.7.1`, subnet mask `255.255.255.0` (prefix length 24), leave the gateway and DNS
  empty. Or as administrator:
  `netsh interface ip set address "Ethernet" static 192.168.7.1 255.255.255.0`
  (use the adapter's name from `netsh interface show interface`).
* **Linux:** `sudo ip addr add 192.168.7.1/24 dev eth0` (your interface name from `ip link`).
* **macOS:** System Settings, Network, the Ethernet adapter, Details, TCP/IP, Configure IPv4:
  Manually.

If the detector SoC's setup is still on that port, it already is 192.168.7.1.

## 3. Ping it

```
ping 192.168.7.10
```

```
Reply from 192.168.7.10: bytes=32 time<1ms TTL=64
```

TTL=64 is the value the board puts in every IP header (chapter 04). LED0 flashes for each
frame received, LED1 for each sent, and the 7-segment display's left four digits count pings
answered (SW15 and SW14 down).

Try the edges: `ping -l 1472 192.168.7.10` (Windows; `-s` on Linux) is the biggest that fits
in one packet. `-l 1473` makes the PC fragment it, and the board, which doesn't reassemble,
stays silent: that's correct, not a bug.

## 4. Echo UDP

```
python3 netstack/host/udp_echo_test.py
```

```
200/200 echoed, 0 wrong, 0 lost (0 came late); round trip min 96 us, median 140 us, max 512 us
```

Most of that time is the PC's network stack, not the board: the board turns a small datagram
around in a few microseconds. The right four digits of the display count UDP datagrams sent (with SW15..14 = 00).

Or by hand, with netcat (`ncat` on Windows, from the Nmap installer):

```
nc -u 192.168.7.10 7
hello          <- type this
hello          <- the board's echo
```

## 5. Watch it in Wireshark

Start a capture on the Ethernet adapter connected to the board. Display filters that help:

| filter | shows |
|---|---|
| `eth.addr == 02:4a:46:50:00:0a` | everything to or from the board |
| `arp` | the ARP request from the PC and the board's reply |
| `icmp` | pings |
| `udp.port == 7` | the echo |
| `ip.checksum.status == "Bad" or udp.checksum.status == "Bad"` | checksum errors (turn on checksum validation first, below) |

Things to look for:

1. **The ARP exchange.** The first ping is preceded by "Who has 192.168.7.10? Tell 192.168.7.1"
   and "192.168.7.10 is at 02:4a:46:50:00:0a". Click the reply and expand *Address Resolution
   Protocol*: every field from chapter 03. Run `arp -d 192.168.7.10` (Windows, as admin) or
   `ip neigh flush 192.168.7.10` and ping again to see it again.
2. **The padding.** Click the ARP reply and look at the bytes pane: the 42 bytes of headers and
   18 bytes of zeros. Wireshark shows "Padding" under the Ethernet layer.
3. **Every field of the echo reply.** Expand *Internet Protocol Version 4*: version 4, header
   length 20, total length, identification counting up by one per packet the board sends,
   flags "Don't fragment", TTL 64, protocol ICMP, the header checksum, the addresses.
4. **Checksums.** Wireshark always checks the ICMP checksum, but not the IPv4 and UDP ones by
   default. Turn those on: Edit, Preferences, Protocols, IPv4, "Validate the IPv4 checksum if
   possible"; the same under UDP. Now
   every reply from the board shows `[Checksum Status: Good]`. (Packets the *PC* sends may show
   "unverified" or even bad: most network cards compute checksums in hardware after Wireshark
   has captured the packet. That's "checksum offload", and it's the PC side, not the board.)
5. **The FCS.** Most PCs strip it before Wireshark sees it, so you usually can't see it at all.
   The board checks every one.
6. **Timing.** Set View, Time Display Format, "Seconds Since Previous Displayed Packet" and
   filter `icmp`: the gap between a request and its reply is mostly the PC.

You can also feed the board traffic it should ignore and watch nothing come back, e.g. with
scapy (Linux, as root, or Windows with Npcap):

```python
from scapy.all import *
sendp(Ether(dst="02:4a:46:50:00:0a")/IP(dst="192.168.7.10", ihl=6, options=[IPOption(b"\x01\x01\x01\x00")])/ICMP(), iface="eth0")   # IP options: dropped
sendp(Ether(dst="02:4a:46:50:00:0a")/IP(dst="192.168.7.10", flags="MF")/ICMP(), iface="eth0")   # a fragment: dropped
```

With SW15..14 = 10 the display's left four digits count frames ignored (`rx_drop`).

## 6. Switches, LEDs and the display

| control | effect |
|---|---|
| SW7..0 | the IP's last octet, when not 0 (default 10). The MAC's last byte follows it, so two boards on one network don't clash |
| SW15..14 | which counters the display shows: `00` pings answered / UDP sent, `01` good frames / bad FCS, `10` ignored frames / ARP sent, `11` UDP received / UDP dropped |
| LED0 / LED1 | a 50 ms flash per frame received with a good FCS / sent |
| LED15..8 | the IP's last octet |
| CPU_RESET button | resets the stack and the PHY |

## Troubleshooting

| symptom | likely cause |
|---|---|
| no link light on the jack | cable, or the bitstream isn't loaded; the PHY is held in reset until the FPGA is configured |
| `Destination host unreachable` | the PC has no address on 192.168.7.x on that adapter, or Windows picked another adapter: `route print` |
| ARP request in Wireshark, no reply | wrong IP (check LED15..8 and SW7..0), or the frames aren't reaching the FPGA: does the "good frames" counter (SW15..14 = 01) go up? |
| "good frames" stays at 0, "bad FCS" counts up | RMII timing: the bitstream must be built with `nexys_a7_net.xdc` (check `timing_summary.txt`) |
| ping works, UDP echo doesn't | the PC's firewall dropping the echo coming *back*: allow UDP from 192.168.7.10, or test with Wireshark which sees it either way |
| replies stop after a while | look at `rx_drop` and `udp_drop` on the display; and see chapter 07 about bursts |
