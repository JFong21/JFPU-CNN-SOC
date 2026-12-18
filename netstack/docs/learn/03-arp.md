# 03 ARP: from IP address to MAC address

IP addresses are what programs use; Ethernet only delivers to MAC addresses. **ARP** (Address
Resolution Protocol, RFC 826) connects them: a host broadcasts "who has IP *x*?" and the owner
answers "*x* is at MAC *y*". Every host keeps the answers in an **ARP cache** (`arp -a` on
Windows, `ip neigh` on Linux) for a few minutes.

## The packet

ARP sits directly in an Ethernet frame (EtherType `08 06`), no IP header. It is 28 bytes, at
frame offsets 14..41:

| offset | bytes | field | value for Ethernet + IPv4 | meaning |
|---|---|---|---|---|
| 14 | 2 | hardware type (HTYPE) | `00 01` | 1 = Ethernet |
| 16 | 2 | protocol type (PTYPE) | `08 00` | the addresses being resolved are IPv4 (same numbers as EtherType) |
| 18 | 1 | hardware length (HLEN) | `06` | a MAC is 6 bytes |
| 19 | 1 | protocol length (PLEN) | `04` | an IPv4 address is 4 bytes |
| 20 | 2 | operation (OPER) | `00 01` / `00 02` | 1 = request, 2 = reply |
| 22 | 6 | sender hardware address (SHA) | | the sender's MAC |
| 28 | 4 | sender protocol address (SPA) | | the sender's IP |
| 32 | 6 | target hardware address (THA) | | request: unknown, all zeros. Reply: the asker's MAC |
| 38 | 4 | target protocol address (TPA) | | request: the IP being asked about. Reply: the asker's IP |

HTYPE/PTYPE/HLEN/PLEN exist because ARP was designed for any pair of network and protocol.
For us they are constants, and `net_rx` checks all four: a packet with other values isn't one
it can answer.

## A request and its reply

The PC asks for the board (padding to 60 bytes shown after `|`):

```
0000  ff ff ff ff ff ff a4 bb 6d 12 34 56 08 06 00 01    dst = broadcast, src = PC, ARP, HTYPE 1
0010  08 00 06 04 00 01 a4 bb 6d 12 34 56 c0 a8 07 01    PTYPE IPv4, 6, 4, REQUEST, SHA = PC, SPA = 192.168.7.1
0020  00 00 00 00 00 00 c0 a8 07 0a|00 00 00 00 00 00    THA = ?, TPA = 192.168.7.10
0030  00 00 00 00 00 00 00 00 00 00 00 00
```

The board answers, to the PC's MAC only:

```
0000  a4 bb 6d 12 34 56 02 4a 46 50 00 0a 08 06 00 01    dst = PC, src = board, ARP
0010  08 00 06 04 00 02 02 4a 46 50 00 0a c0 a8 07 0a    REPLY, SHA = board, SPA = 192.168.7.10
0020  a4 bb 6d 12 34 56 c0 a8 07 01|00 00 00 00 00 00    THA = PC, TPA = 192.168.7.1
0030  00 00 00 00 00 00 00 00 00 00 00 00
```

Notice the reply needs nothing from the request except SHA and SPA. That's why the engine's
"ARP request" job never reads the receive buffer: `net_rx` already pulled those two fields out
as they went by and put them in the descriptor.

## What the board does with ARP

**Answers** a request whose TPA is its IP, sent to broadcast or to its own MAC (Linux sends
unicast requests to check a cache entry is still good).

**Learns** the sender's IP and MAC from every request or reply addressed to it. RFC 826 says to
do exactly this: if someone is asking for you, you'll probably talk to them next. The cache in
`net_engine` has 4 entries; a new host replaces the oldest one (round robin). A sender IP of
0.0.0.0 (an "ARP probe", RFC 5227, a host checking nobody else has the address it wants) is
answered but not learned, and neither are 224.0.0.0 and up (multicast, reserved, broadcast),
the board's own IP, or a sender MAC that is zero, a group address or the board's own. ARP packets have their own one-entry buffer, so a request is answered even
when both receive buffers hold UDP waiting for the app.

**Asks** when the app wants to send a UDP datagram to an IP it has no entry for: it broadcasts
its own request, keeps serving other traffic, and sends the datagram when the reply arrives. If
none comes in 100 ms it asks again; after 3 tries the datagram is dropped and `udp_drop`
counts it. (An ICMP echo reply never needs this: it goes to the source MAC of the request.)

**Ignores** requests for other IPs (counted in `rx_drop`), and never answers for anyone else.

## Gratuitous ARP and spoofing

A host can send a reply nobody asked for ("gratuitous ARP") to announce itself, e.g. after its
address changes. Nothing checks that an ARP reply is honest, which is how "ARP spoofing"
attacks redirect traffic on a LAN. The board only learns from packets with its own IP as the
target, which makes it a bit harder to poison than a host that learns from everything.
Lab 4 asks you to send it a gratuitous ARP with scapy and see what happens.
