# 01 The big picture

## Layers are just headers in front of headers

A packet on an Ethernet cable is a set of nested envelopes. Each protocol adds its own header
in front of what it carries, and knows nothing about the layers inside:

```
| Ethernet header | IPv4 header | UDP header | your data ............ | FCS |
   14 bytes          20 bytes      8 bytes     0..1472 bytes            4 bytes
   "which box on     "which host   "which      the payload              Ethernet's
    this cable"       on the        program                             check of
                      internet"     on it"                              everything
```

* **Ethernet** moves a frame from one network card to another on the same cable or switch.
  It addresses network cards by **MAC address** (48 bits, burned in at the factory).
* **IP** (version 4) moves a packet from one host to another, possibly across many networks.
  It addresses hosts by **IP address** (32 bits, assigned by you or by DHCP).
* **UDP** delivers a datagram to a **port** on that host: a number that picks the program.
* **ICMP** is IP's own control messages. Ping is ICMP "echo request" and "echo reply".
* **ARP** is the glue: before a host can send an IP packet to 192.168.7.10 on its Ethernet, it
  has to find out which MAC address has that IP. ARP asks the whole network.

Real hosts also have TCP (reliable streams), DHCP (getting an address), DNS (names) and much
more. This stack does the minimum that makes the board a good citizen on a LAN and lets it
talk UDP: answer ARP, answer ping, send and receive UDP.

## What happens when you type `ping 192.168.7.10`

1. **ARP.** The PC has never talked to 192.168.7.10, so it doesn't know its MAC. It broadcasts
   an ARP request to `ff:ff:ff:ff:ff:ff`: "who has 192.168.7.10? tell 192.168.7.1".
   Every device on the cable receives it. The board sees its own IP in it and sends an ARP
   reply straight back: "192.168.7.10 is at 02:4a:46:50:00:0a". It also remembers the PC's
   IP and MAC from the request, so it won't need to ask later.
2. **Echo request.** Now the PC sends an Ethernet frame to `02:4a:46:50:00:0a` holding an IPv4
   packet to 192.168.7.10 holding an ICMP echo request: type 8, an identifier, a sequence
   number, and some data (56 bytes on Linux, 32 on Windows).
3. **Echo reply.** The board checks every layer (FCS, IP header checksum, it's for my IP, ICMP
   checksum, type 8) and sends back the same ICMP message with type 0 and a new checksum,
   inside a new IP header from 192.168.7.10 to 192.168.7.1, inside an Ethernet frame to the
   PC's MAC.
4. The PC matches the reply to its request by identifier and sequence number and prints the
   round-trip time.

Here are steps 2 and 3 as bytes (8 bytes of data, `abcdefgh`), FCS left off. The colours you
would see in Wireshark are written as brackets:

```
request   [02 4a 46 50 00 0a][a4 bb 6d 12 34 56][08 00]                      Ethernet
          [45 00 00 24 00 01 00 00 40 01 eb 7c c0 a8 07 01 c0 a8 07 0a]       IPv4
          [08 00 66 68 00 01 00 01][61 62 63 64 65 66 67 68]                  ICMP + data

reply     [a4 bb 6d 12 34 56][02 4a 46 50 00 0a][08 00]                      MACs swapped
          [45 00 00 24 00 00 40 00 40 01 ab 7d c0 a8 07 0a c0 a8 07 01]       IPs swapped, new id/flags/checksum
          [00 00 6e 68 00 01 00 01][61 62 63 64 65 66 67 68]                  type 0, new checksum
          [00 00 00 00 00 00 00 00 00 00]                                     padding to 60 bytes
```

By the end of chapter 06 you'll be able to read every one of those bytes.

## Where each byte comes from in the RTL

```
 PHY pins ──► rmii_rx ──► net_rx ──► RX buffer ──► net_engine ──► TX buffer ──► rmii_tx ──► PHY pins
 (dibits)     bytes,      fields,    2 frames      decides,       2 frames      preamble,
              FCS check   checksums,              builds the      (one sends,   padding, FCS,
                          verdict                 reply           one fills)    gap
                                                     │ ▲
                                                     ▼ │ AXI-Stream bytes + addresses
                                                   udp_echo (or your app)
```

Chapter 07 walks through each block. The short version: **receive is parsed on the fly**
(each header field is grabbed at its byte offset as it streams past, and both checksums are
summed as the bytes go by), and **transmit is built in a buffer** (the engine writes the
headers, copies or streams the payload, then goes back and patches in the checksums it summed
along the way).

## What this stack does not do

Knowing the limits is part of understanding the protocols:

* **100 Mbit/s full duplex only.** RMII at 10 Mbit/s repeats each dibit ten times; the PHY
  negotiates 100 with any modern PC.
* **No IP options, no fragments.** A header longer than 20 bytes, or a packet split into
  fragments, is dropped. Nothing on a LAN sends those to a ping or a small UDP datagram.
* **No VLAN tags, no IPv6, no DHCP.** The address is static (switches pick the last
  octet). Frames it doesn't understand are counted and ignored. TCP came later, for one
  thing only: a web server with one short page per connection (chapter 12).
* **No routing.** The board can only talk to hosts on its own subnet: it ARPs for every
  destination directly, there's no gateway. (Lab 7 adds one.)
* **Two receive buffers.** If two frames are waiting and a third arrives, the third is
  dropped. At full line rate with equal-size requests it keeps up (the tests check this);
  a big reply followed by a burst of small requests drops some (chapter 07 explains why).
