# 05 ICMP echo: ping

ICMP (RFC 792) is IP's messaging protocol: "destination unreachable", "time exceeded" (what
`traceroute` reads), "redirect" and, the one everybody uses, **echo request** and **echo
reply**. It rides inside IP with Protocol = 1.

## The echo message

At frame offset 34, right after the 20-byte IP header:

| frame offset | bytes | field | in the request | meaning |
|---|---|---|---|---|
| 34 | 1 | **Type** | `08` | 8 = echo request, 0 = echo reply (3 unreachable, 11 time exceeded, ...) |
| 35 | 1 | **Code** | `00` | sub-type; 0 for echo |
| 36 | 2 | **Checksum** | `66 68` | Internet checksum of the whole ICMP message (header + data), no pseudo header |
| 38 | 2 | **Identifier** | `00 01` | picked by the pinging program (Linux: its process id) so it can tell its replies from another ping's |
| 40 | 2 | **Sequence number** | `00 01` | 1, 2, 3 ... one per request, so it can match replies and spot losses |
| 42 | any | **Data** | `61 62 ... 68` ("abcdefgh") | anything; Linux puts a timestamp and a byte pattern, 56 bytes by default; Windows sends 32 bytes of the alphabet |

The reply must carry the same identifier, sequence number and data. So an echo reply is the
request with:

* the type changed from 8 to 0,
* the checksum recomputed,
* and new Ethernet and IP headers going back the other way.

## The checksum, worked

Sum the message as 16-bit words with the checksum field as zero:

```
  0800   type 8, code 0
+ 0000   checksum (zero while summing)
+ 0001   identifier
+ 0001   sequence
+ 6162   "ab"
+ 6364   "cd"
+ 6566   "ef"
+ 6768   "gh"
------
 19996   fold: 9996 + 1 = 9997, complement: 6668   <- the request's checksum
```

For the reply, the only word that changes is the first, `0800` becomes `0000`, so the sum drops
by `0800`: 9997 - 800 = 9197, complement 6e68. You'll see `6e 68` in the reply. (Real routers
update checksums this way, by adjusting for the changed word; RFC 1624 has the details.)

The board doesn't use the shortcut, though: it **recomputes** the checksum. While
`net_engine` copies the ICMP message from the receive buffer to the transmit buffer (state
`COPY`), it writes `00` for the type and for both checksum bytes and adds every byte it writes
into `l4_acc`. When the copy is done it writes `~l4_acc` into the checksum field (state
`PATCH`). This works for any length of data, odd lengths included: an odd last byte is the
high half of a word whose low half is zero.

## Checking the request

Before it answers, `net_rx` has summed the request's ICMP message as it arrived, *checksum
included*, from offset 34 to the end of the IP packet (IP total length, not frame length: the
padding isn't part of it). A correct message sums to `ffff`. It also checks type 8, code 0,
and that the message is at least the 8-byte header.

## Things worth knowing

* `ping -s 1472 192.168.7.10` (Linux) or `ping -l 1472` (Windows) sends the largest echo that
  fits in one 1500-byte packet: 1472 + 8 ICMP + 20 IP. One byte more and the PC fragments it,
  and the board (correctly, for a stack without reassembly) ignores the fragments.
* `ping -s 0` sends no data at all, and the frame is padded: tested in `test_ping_sizes`.
* A broadcast ping (`ping -b 192.168.7.255`) isn't answered: the destination IP isn't the
  board's. Many hosts ignore those too, because "smurf" attacks used them.
* Windows' firewall blocks incoming pings by default, which matters if you ever want the
  *board* to ping the PC (lab 6).
