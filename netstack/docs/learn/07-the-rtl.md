# 07 The RTL, block by block

Everything runs on one clock: the 50 MHz RMII clock. At 100 Mbit/s a byte takes 4 clocks on
the wire, so the logic has time to spare: no pipelining tricks, no clock crossings.

```
 rmii_crs_dv, rmii_rxd                                                    rmii_tx_en, rmii_txd
        │                                                                          ▲
   ┌────▼────┐ bytes  ┌────────┐ writes ┌───────────┐ reads ┌────────────┐ writes ┌───────────┐ reads ┌─────────┐
   │ rmii_rx ├───────►│ net_rx ├───────►│ RX buffer ├──────►│ net_engine ├───────►│ TX buffer ├──────►│ rmii_tx │
   └─────────┘ eof,   └───┬────┘        │ 2 x 2 KB  │       └──┬──────▲──┘        │ 2 x 2 KB  │       └────┬────┘
               fcs_ok     │ pend,       └───────────┘          │      │           └───────────┘            │
                          │ desc ─────────────────────────────►│      │◄──── start, len / busy ────────────┘
                          ◄──────────────── rel ───────────────┘      │
                                                             m_* ▼    │ s_*   (AXI-Stream + addresses)
                                                             ┌────────┴───┐
                                                             │  udp_echo  │
                                                             └────────────┘
```

Files: `rtl/net_pkg.sv` (CRC, checksum, constants, types), `rmii_rx.sv`, `net_rx.sv`,
`net_engine.sv`, `rmii_tx.sv`, `net_ram.sv`, `net_stack.sv` (wires them up), `udp_echo.sv`,
`net_echo.sv` (stack + echo: what the board runs).

## rmii_rx: dibits to bytes

A three-state machine: `IDLE` (CRS_DV low), `PRE` (in the preamble, waiting for `01` then
`11`), `DATA`. In `DATA` it shifts each dibit into the top of a byte; on every fourth it puts
the byte on `bd` with `bv` for one clock and `bn` = its offset in the frame, and runs it
through the CRC. Two clocks of CRS_DV low end the frame: `eof` with `fcs_ok` if the CRC
register holds the residue `DEBB20E3` and the length is 64..1522.

The input flops have `(* IOB = "TRUE" *)` so Vivado puts them in the pad's own flip-flop:
that fixes the pin-to-flop delay, which is what the RMII timing constraints are about.

## net_rx: parse while it streams

The key idea: **a header field is at a fixed offset, so you can grab it as it goes by.** A
macro does that for every field:

```systemverilog
`NET_CAP(tot_len, 16, 2)   // bytes 16 and 17 shift into tot_len
`NET_CAP(sip,     26, 4)   // bytes 26..29 shift into sip
```

The same bytes are captured into ARP's fields and IP's fields at once (they overlap: offset 28
is ARP's sender IP and also the middle of IP's source address). Which set is meaningful is only
decided at the end, from the EtherType.

Two checksums are summed on the fly (chapters 04 and 06): `ip_acc` over bytes 14..33, and
`l4_acc` over the ICMP message or the UDP datagram plus its pseudo header. `in_l4` is the
condition "this byte is inside the ICMP/UDP part": at or past 34, before the end of the IP
packet (IP total length), and for UDP before the end of the UDP length.

At `eof` a block of combinational logic gives the verdict (`is_arp`, `is_icmp`, `is_udp`)
from all those fields, and builds a **descriptor**: the kind of job, the sender's MAC, IP and
ports, and the length. If the frame is accepted its slot is marked pending.

**Two slots.** The 4 KB receive buffer is two 2 KB halves. At `sof` (start of frame) net_rx
picks a free one and writes the frame there; a frame that is dropped simply leaves the slot
free. `older` remembers which pending slot came first, so frames are handled in order.

## net_engine: one job at a time

The engine's states:

| state | does |
|---|---|
| `IDLE` | picks the next job (below) |
| `HDR` | writes the frame's first 34 or 42 bytes into the TX buffer, one per clock, from a 42-byte vector `hv` assembled from the job's fields; sums the IP header (and the UDP header and pseudo header) as it goes |
| `COPY` | ping: copies the ICMP message from the RX buffer to the TX buffer, type and checksum zeroed, summing it |
| `PAY` | UDP out: takes the app's bytes into the TX buffer at offset 42, summing them, until `tlast` |
| `PATCH` | writes the two checksums it summed into bytes 24-25 and 36-37 (ICMP) or 40-41 (UDP) |
| `SEND` | waits until rmii_tx is free, starts it, swaps TX buffer halves |
| `DELIV_F`, `DELIV_V` | UDP in: reads the payload out of the RX buffer to the app, a byte every clock (`DELIV_F` waits one clock for the first byte; on each taken byte `rb_addr` already points at the next one) |
| `SINK` | the app's datagram has nowhere to go (no ARP answer): read and drop it |

Notice that building a frame **writes the headers before the checksums are known** and then
goes back to patch them. That's easy because the frame sits in RAM. (A design that streams
straight to the wire can't do that, which is why streaming UDP senders often send checksum 0,
or compute the checksum in advance from a precomputed payload sum.)

**Choosing a job** (`IDLE`): the app's outgoing datagram and the received frames take turns:
after each app datagram, a waiting received frame goes first once (`prio_rx`), so an app that
sends nonstop can't starve ping. Among received frames, an ARP packet goes first (it has its
own descriptor, so an ARP request is answered even when both RX slots are full of UDP waiting
for a slow app; and a waiting ARP reply is learned before the engine asks again or gives up),
then the others oldest first, but skipping a received UDP datagram while the app is waiting
to send. The UDP rule is
what lets `udp_echo` (which can only hold one datagram) never deadlock: if the engine handed it
a second datagram while it was trying to send the first, each would wait for the other forever.
`formal/engine` proves related safety rules (only the owner releases a slot, the streams obey
AXI-Stream); the deadlock freedom itself is a liveness property, which these proofs don't
cover: the simulations check it (`test_arp_reply_buffers_full`, `test_app_cannot_starve_rx`).

**The ARP cache** is 4 registers of {valid, IP, MAC}, searched in parallel every clock (four
32-bit compares). The `learn` signal writes the sender of every ARP packet addressed to us, unless its IP is
0.0.0.0, multicast or reserved (224.0.0.0 and up, broadcast included) or our own, or its MAC
is zero, a group (multicast or broadcast) address or our own: a forged reply can't make the
board send to a broadcast MAC or to itself. A datagram to 255.255.255.255 always goes to the
broadcast MAC, whatever the cache holds.

**Two TX halves.** Like the RX side, the 4 KB TX buffer is two halves: while rmii_tx sends
one, the engine builds the next reply in the other. Without that, the engine would sit idle
while a reply goes out and fall behind at full line rate; with it, `test_line_rate` shows
every request answered back to back. `formal/engine` proves the engine never writes into the
half being sent (`p_half`).

### Why a burst of small frames after a big one gets dropped

A 1472-byte ping reply takes 120 us on the wire. In that time 18 minimum-size frames can
arrive, and there are only two RX slots. Real NICs have the same problem and solve it with
more buffer (tens of KB) and DMA rings. Here a slot is a 2 KB block RAM half; lab 3 asks you
to make the number of slots a parameter.

## rmii_tx: bytes to dibits

States `IDLE`, `PRE` (31 x `01`, then `11`), `BODY`, `FCS`, `GAP`. In `BODY` it reads byte n
from the buffer, sends it a dibit per clock, and feeds it to the CRC on the fourth dibit; past
`len` it sends zeros until 60 bytes. In `FCS` it sends `~crc` LSB first. `GAP` is 48 idle
clocks. The read address runs one byte ahead on the last dibit, so the RAM's one-clock read
latency is hidden:

```systemverilog
assign rd_addr = (st != BODY) ? 11'd0 : (d == 2'd3) ? n + 11'd1 : n;
```

## udp_echo: an app

Stores the payload of each datagram to port 7 in a 2 KB RAM, then sends it back with
`dip = sip`, `dport = sport`, `sport = 7`. The interesting part is keeping `s_tvalid` high
from the first byte to the last with a RAM that has read latency: byte 0 comes from a register
captured on the way in, and the RAM reads one byte ahead whenever a beat moves. `formal/echo`
proves the echo is the datagram, byte for byte.

## Size

From the real build (Vivado 2023.2, Artix-7 100T): 1687 LUTs and 2069 flip-flops, about 2% of
the chip, and 2.5 block RAM tiles. Timing closes at 50 MHz with 3.2 ns to spare; the tightest
path is an RMII input pin into its IOB flip-flop, not the logic. The two 4 KB
buffers are two block RAMs each, the echo buffer one; the logic is a few hundred flip-flops
(most of them captured header fields) and under a thousand LUTs.
