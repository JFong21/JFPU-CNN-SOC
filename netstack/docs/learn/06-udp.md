# 06 UDP

UDP (RFC 768) adds two things to IP: **ports**, so a datagram reaches one program on a host,
and an optional **checksum** over the data. No connections, no acknowledgements, no
retransmission, no ordering: a datagram arrives whole, or not at all. That makes it the easy
protocol to do in hardware, and the one used for streaming sensor data, video, DNS, DHCP,
games and NTP.

## The header

8 bytes at frame offset 34, then the payload at 42:

| frame offset | bytes | field | in the example | meaning |
|---|---|---|---|---|
| 34 | 2 | **Source Port** | `c3 50` = 50000 | the sender's port, where replies go. A client usually lets the OS pick a high "ephemeral" one |
| 36 | 2 | **Destination Port** | `00 07` = 7 | the receiving program. 7 is the standard echo service (RFC 862) |
| 38 | 2 | **Length** | `00 0a` = 10 | header + payload, in bytes (so at least 8) |
| 40 | 2 | **Checksum** | `44 bd` | over a pseudo header, the UDP header and the payload; `00 00` means "not computed" |
| 42 | any | **Payload** | `68 69` ("hi") | up to 1472 bytes in one unfragmented 1500-byte packet |

The datagram from the PC to the board's echo port:

```
0000  02 4a 46 50 00 0a a4 bb 6d 12 34 56 08 00 45 00    Ethernet, IPv4
0010  00 1e 00 01 00 00 40 11 eb 72 c0 a8 07 01 c0 a8    total length 30, protocol 17 = UDP
0020  07 0a c3 50 00 07 00 0a 44 bd 68 69|00 00 00 00    50000 -> 7, length 10, checksum, "hi"
0030  00 00 00 00 00 00 00 00 00 00 00 00                padding
```

and the echo the board sends back, ports swapped:

```
0000  a4 bb 6d 12 34 56 02 4a 46 50 00 0a 08 00 45 00
0010  00 1e 00 01 40 00 40 11 ab 72 c0 a8 07 0a c0 a8
0020  07 01 00 07 c3 50 00 0a 44 bd 68 69|00 00 00 00    7 -> 50000, same length, checksum, "hi"
0030  00 00 00 00 00 00 00 00 00 00 00 00
```

The UDP checksum came out the same both ways. That's not a coincidence: the ones' complement
sum doesn't care about order, and swapping both IPs and both ports swaps words around without
changing any of them.

## The pseudo header

The UDP checksum doesn't only cover the UDP datagram. It also covers a **pseudo header**, 12
bytes that are never sent but that both ends can build from the IP header:

```
| source IP (4) | destination IP (4) | zero (1) | protocol = 17 (1) | UDP length (2) |
```

This protects against a datagram being delivered to the wrong host or as the wrong protocol
because an IP header got corrupted. (It's also why NAT routers have to fix up UDP and TCP
checksums when they rewrite addresses.)

The example, summed (checksum field as zero):

```
  c0a8 0701    source IP 192.168.7.1          (pseudo header)
  c0a8 070a    destination IP 192.168.7.10    (pseudo header)
  0011         zero, protocol 17              (pseudo header)
  000a         UDP length                     (pseudo header)
  c350 0007    ports                          (UDP header)
  000a 0000    length, checksum zeroed        (UDP header)
  6869         "hi"                           (payload; an odd last byte is padded with 00)
  ---------
  2bb40  ->  fold: bb40 + 2 = bb42  ->  complement: 44bd
```

**Zero means "none".** In IPv4 the checksum is optional, and `00 00` means the sender didn't
compute it. So if a real checksum happens to come out as `0000`, it's sent as `ffff` instead
(the same number in ones' complement). `net_engine` does that (`l4_c` in the RTL), and
`test_udp_checksum_ffff` searches for a payload that hits this case to prove it.

## How the RTL does the pseudo header without building it

Look at where the pseudo header's words are in the frame:

* the source and destination IPs are bytes 26..33 of the IP header, at the same even/odd
  positions as in the pseudo header;
* `00 11` is exactly the 16-bit word made by a zero high byte and the protocol byte at offset
  23 (odd, so it's the low half);
* the UDP length is bytes 38-39, already in the UDP header.

So `net_rx` just adds bytes 23 and 26..33 into the UDP checksum as they stream past, then the
UDP datagram (header and payload), and adds the length bytes a second time on the clock after
they arrive. No 12-byte buffer, no extra state. The transmit side does the same while it writes
the headers, adding the length word once more at the start (`i == 0` in `HDR`).

## The app interface

The stack hands UDP to your logic as an **AXI-Stream** of bytes, the standard way to pass a
stream between blocks:

* `tvalid` = "this beat holds a byte", `tready` = "I'll take it"; the byte moves on a clock
  where both are high. Once `tvalid` is up it stays up, with the same data, until `tready`.
* `tlast` marks the last byte of a datagram.
* `tuser` carries the addresses alongside the bytes, the same on every beat of a datagram:

```systemverilog
typedef struct packed {          // received: m_tuser
    logic [31:0] sip;  logic [15:0] sport;  logic [15:0] dport;  logic [10:0] len;
} udp_rx_meta_t;
typedef struct packed {          // to send: s_tuser
    logic [31:0] dip;  logic [15:0] dport;  logic [15:0] sport;
} udp_tx_meta_t;
```

To send, put the destination in `s_tuser` and stream the payload with `tlast` on the last byte;
the stack counts the length, finds the MAC (ARP if it must), and builds the headers. Send to
`255.255.255.255` to broadcast to the whole LAN without ARP. `udp_echo.sv` is a complete
example in 100 lines: it stores a datagram, then sends it back to `sip:sport` from its own port.
