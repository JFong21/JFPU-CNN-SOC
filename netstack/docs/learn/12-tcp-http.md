# 12. A web page from logic: TCP and HTTP with no CPU

Type `http://192.168.7.10/` into a browser and the board answers with a page of live numbers
(uptime, frame counters, the PTP offset, the switches) that refreshes every second. There is
still no CPU: the TCP server is a four-state machine and the page is a ROM with holes where
the digits go. This chapter explains TCP from the bytes up, the trick that lets a server
keep **no connection state at all** (SYN cookies), HTTP in five minutes, and the RTL.

Files: `rtl/tcp_server.sv`, `rtl/http_status.sv`, `rtl/http_rom_pkg.sv` (generated),
`http/*.http` (the page templates), `http/gen_rom.py`, and the TCP parts of `rtl/net_rx.sv`
and `rtl/net_engine.sv`.

## What TCP adds

UDP (chapter 06) hands a datagram to a port and forgets it. TCP gives two programs a
**reliable, ordered byte stream** each way, over an IP layer that loses, duplicates and
reorders packets. It does that with three ideas:

* **Sequence numbers count bytes.** Each side picks a starting number (the ISN) and numbers
  every byte it sends from there. A segment carries the number of its first byte (`seq`).
* **Acknowledgments say "I have everything before this byte"** (`ack`). Whatever isn't
  acknowledged in time is sent again.
* **A connection is opened and closed explicitly**, so both sides agree on the ISNs and on
  when the stream ends. SYN and FIN each count as one byte of sequence space.

The header is 20 bytes (plus options) right after the IP header, at frame offset 34:

| frame offset | field | bytes | here |
|---|---|---|---|
| 34 | source port | 2 | |
| 36 | destination port | 2 | 80 for the web server |
| 38 | sequence number | 4 | |
| 42 | acknowledgment number | 4 | valid when ACK is set |
| 46 | data offset (4 bits) + reserved | 1 | header length in 32-bit words: 5 = 20 bytes, up to 15 = 60 |
| 47 | flags | 1 | CWR ECE URG **ACK PSH RST SYN FIN** |
| 48 | window | 2 | how many more bytes the sender of this segment can take |
| 50 | checksum | 2 | like UDP's, pseudo header included (below) |
| 52 | urgent pointer | 2 | unused |
| 54 | options, then the payload | | MSS, window scale, SACK, timestamps... |

The checksum is the same ones' complement sum as IP's and UDP's (chapter 04), over the TCP
header and payload and a **pseudo header**: source IP, destination IP, a zero byte, the
protocol (6) and the **TCP length**. UDP's pseudo header repeats the UDP length field; TCP
has no length field, so the receiver works it out: IP total length - 20. `net_rx` adds it to
its running sum at byte 24, a byte where nothing else is summed (the protocol arrived at 23,
the total length at 16 and 17).

A real SYN from a PC, its TCP part (scapy, as everywhere in this guide):

```
c7 38 00 50 00 00 03 e8 00 00 00 00 60 02 fa f0 42 69 00 00 02 04 05 b4
port 51000 -> 80, seq 1000, ack 0, data offset 6 (24 bytes), flags 02 = SYN,
window 64240, checksum 4269, urgent 0, option 02 04 05b4 = MSS 1460
```

and the board's SYN+ACK:

```
00 50 c7 38 5c 0f fe e5 00 00 03 e9 60 12 0b 68 d6 eb 00 00 02 04 05 b4
port 80 -> 51000, seq 5c0ffee5 (the cookie), ack 1001 (1000 + the SYN), offset 6,
flags 12 = SYN+ACK, window 2920, option 02 04 05b4 = MSS 1460 (its only option)
```

### Opening and closing

```
  PC (client)                                      board (server)
  SYN            seq=x                    ──►
                                          ◄──      SYN+ACK   seq=C   ack=x+1
  ACK            seq=x+1  ack=C+1          ──►
  "GET / ..."    seq=x+1  ack=C+1  (n bytes) ──►
                                          ◄──      page + PSH + FIN   seq=C+1  ack=x+1+n
  ACK            ack=C+L+2                 ──►      (L page bytes, +1 for the FIN)
  FIN            seq=x+1+n  ack=C+L+2      ──►
                                          ◄──      ACK   seq=C+L+2  ack=x+2+n
```

The server closes first (it sends its FIN with the page), so HTTP's `Connection: close`
tells the browser that the end of the stream is the end of the page.

## Why a normal TCP needs memory, and why this one doesn't

A TCP implementation keeps a **TCB** (transmission control block) per connection: both
sequence numbers, the state (LISTEN, SYN-RECEIVED, ESTABLISHED, FIN-WAIT...), unacknowledged
data for retransmission, timers, windows. Linux keeps a few hundred bytes of it per socket,
and a SYN flood works by making a server allocate them for handshakes that never finish.

This server is simpler than any TCB because of what it serves: **one response that fits in
one segment**. Then the only thing it needs to know about a connection is "has this client
finished the handshake with me, and how far along my one response is it?", and it can read
both out of the client's own segment, if it chooses its ISN cleverly.

### SYN cookies

The ISN the server sends in its SYN+ACK is a **cookie**: a hash of the client's address,
port and a secret, plus a coarse clock:

```
H = CRC-32 of {secret, client IP, client port}          (10 bytes, one a clock)
C = H + (epoch << 24)                                   epoch = time / 2^31 clocks (43 s)
```

Every segment the client sends after its SYN acknowledges some byte of the server's stream:
`ack = C + 1 + offset`. So the server recomputes H for the segment's address and port and
works out

```
d      = ack - H - 1
epoch' = d[31:24]   must be this epoch or the one before (the connection is 43..86 s old at most)
offset = d[23:0]    how many of the server's bytes the client has: 0 = none (only the SYN)
```

A segment that passes is from a client that really got this server's SYN+ACK (a stray or
forged ACK would have to guess H), and `offset` is the state a TCB would have kept. D. J.
Bernstein invented SYN cookies in 1996 to survive SYN floods; Linux switches to them when its
SYN queue overflows. Here they are the whole design.

### The rules, every case

`tcp_server` answers every segment from that segment alone:

| segment | answer | why |
|---|---|---|
| RST | nothing | never answer a RST (RFC 9293) |
| to another port, with ACK | RST, seq = its ack | "no such connection" (RFC 9293 3.10.7.1) |
| to another port, no ACK | RST+ACK, seq 0, ack = its end | the same, acknowledging what it sent |
| SYN | SYN+ACK, seq = C, ack = seq+1 | a handshake; data on a SYN isn't taken |
| SYN+ACK | RST | a server never sent a SYN |
| no ACK, no SYN | nothing | not a valid segment of any connection |
| ACK, cookie fails | RST, seq = its ack | not a handshake this server answered (or too old) |
| ACK, offset 0, with data | **the page**, PSH+FIN, seq = C+1 | the request |
| ACK, offset 0, FIN, no data | FIN+ACK | the client closed without asking |
| ACK, offset > 0, data or FIN | ACK | after the page: acknowledge, so the client can close |
| ACK, nothing else | nothing | the handshake's last step, or the client acknowledging the page |

### What happens when packets get lost

* **SYN or SYN+ACK lost:** the client sends its SYN again; it gets the same cookie (same
  epoch).
* **The request lost:** the client sends it again (offset still 0): answered.
* **The page lost:** the client never sees its request acknowledged, so it sends it again:
  answered again, with the same sequence number. The numbers might have changed in between,
  so every number is printed in a **fixed width**: the page has the same length either way,
  and a client that got the first copy drops the second as a duplicate.
* **The client's FIN lost, or our ACK of it:** the client sends the FIN again: ACKed again.
* **The board is busy:** with both receive slots full a frame is dropped (chapter 07); the
  client's retransmission covers it. `make web`'s eight-client test shows it happening.

### What it can't do (and the labs that fix it)

* **The request must be in the client's first data segment.** Browsers and curl send the
  whole request in one, and the SYN+ACK's MSS option (1460, what a receive slot holds) and
  window of 2920 let a request of up to 1460 bytes do that. Without the option the client
  would assume 536 (RFC 9293's default), and with a window of only 1460 Linux would cut its
  segments to 730 (half the biggest window it was offered); either way a browser's request
  (500..700 bytes with its User-Agent and Accept lines) would arrive in two segments, and
  the second, not starting with `GET`, would be answered with a duplicate 404. Only the request line's start (`GET / ` or `GET /json `) is read.
* **The page must fit one segment of 536 bytes.** The client's own MSS option says how much
  it takes, but the server keeps nothing from the SYN, so it can only count on RFC 9293's
  536. `gen_rom.py` refuses a template that's longer.
* **The cookie hash is a CRC**, which is linear: someone who sees many cookies can work out
  the secret. Linux uses SipHash. Fine on a bench, not on the internet.
* **No window scaling, SACK or timestamps:** the SYN+ACK carries only the MSS option, which
  tells the client none of the others are in use.

## HTTP in five minutes

HTTP/1.1 (RFC 9112) is text. A browser sends:

```
GET / HTTP/1.1\r\n
Host: 192.168.7.10\r\n
User-Agent: ...\r\n
Accept: text/html,...\r\n
\r\n
```

a request line (method, path, version), header lines, a blank line. The board reads the
first 6 or 10 bytes and ignores the rest. Its answer (`http/index.http`):

```
HTTP/1.1 200 OK\r\n
Content-Type: text/html\r\n
Refresh: 1\r\n              the browser reloads every second: the numbers move
Connection: close\r\n       the server closes; the end of the stream ends the page
\r\n
<!DOCTYPE html><title>JFPU board</title><pre>
...
```

With `Connection: close` and no `Content-Length`, the body is everything up to the server's
FIN: simple, and allowed. `/json` serves the same numbers as JSON (leading spaces in front of
a number are JSON whitespace, so the fixed widths parse), and anything else gets a 404.

## The RTL

```
 net_rx ── TCP to my_ip, checksum right ──► slot ──► net_engine ── tm_* ──► tcp_server ── req_* ──► http_status
                                                         ▲                    │   ▲                  │
 rmii_tx ◄── TX buffer ◄── IP + TCP header, checksum ────┴──── ts_* ──────────┘   └──── rsp_* ───────┘
```

**net_rx** (TCP_EN = 1) catches the sequence and acknowledgment numbers, the data offset and
the flags as they stream past, checks the checksum, and hands the engine a descriptor with
them and the payload length (IP length - 20 - 4 x data offset).

**net_engine** treats TCP like UDP: a segment's payload is streamed to the TCP app on `tm_*`
(starting after the header and its options; a segment without payload is one beat) with the
header fields in `tm_tuser`, and a segment the app streams on `ts_*` is built in the transmit
buffer with a 20-byte header from `ts_tuser`. It goes straight back to the MAC in `tuser`:
the server replies to whoever sent the segment, so it needs no ARP. One new rule: the engine
only starts handing over a segment if `tm_tready` is up, so the server can hold the next one
off while it works out its answer.

**tcp_server** has four states: `S_RX` (take a segment, pass its payload to http_status),
`S_HASH` (10 clocks of CRC), `S_DEC` (the table above, all combinational), `S_TX` (send the
answer: one beat for a bare SYN+ACK/ACK/RST, or the page from http_status).

**http_status** matches the request line as it goes by (two compare-as-you-go flags), and on
`go` converts all 16 numbers to decimal (double dabble: shift left, add 3 to every digit
that's 5 or more, 32 times; 16 x 33 = 528 clocks, about 10 us), then streams the page's ROM
entries. An entry is either a literal byte or "digit d of field f", which becomes that digit,
or a space if it's a leading zero, or a `-` just before the first digit of a negative number.
`http/gen_rom.py` turns the templates into that ROM: `{rx_ok:5}` is five digit entries.

**Change the page:** edit `http/index.http` (any field from `gen_rom.py`'s FIELDS), run
`python3 netstack/http/gen_rom.py`, rebuild. `make -C netstack/dv` checks the ROM is current.

## Try it

On the board (after chapter 08's setup): open `http://192.168.7.10/` in a browser, or

```
curl -i http://192.168.7.10/
curl http://192.168.7.10/json
```

SW12 up shows pages served | connections on the display, and LED5 flashes for each page. In
Wireshark, filter `tcp.port == 80` and follow a connection: seven or eight segments, the
SYN+ACK with only an MSS option, the page in one segment with FIN set.

Without a board, two ways in simulation:

```
make -C netstack/dv web         # a scapy client, every segment byte for byte (~20 s)
sudo make -C netstack/dv tap    # Linux's own TCP against the RTL through a TAP device
```

The second is the closest thing to the real board: `tap0` gets 192.168.7.1, the test moves
frames between it and the simulated RMII pins, and then runs `ping`, `curl` (one at a time and
five at once) and Python's `http.client` against 192.168.7.10. Linux's timers run on the wall
clock, the board's on simulated time (about 1/200 of real time here); TCP doesn't mind.

## How it's verified

* `make -C netstack/dv http`: http_status alone, every page byte against `gen_rom.render()`
  for numbers of every length and sign, the extremes of 32 bits, and request near misses.
* `make -C netstack/dv web`: the board's design against a scapy client: the handshake, each
  page, closing, a lost page, every RST case, segments that must be ignored, options in the
  SYN and the request, the cookie epoch running out, bad checksums, a split request, and
  eight clients at once mixed with ping and UDP echo.
* `make -C netstack/dv stack`: the engine's TCP streams driven directly: every header length
  and payload size in and out, the two apps taking turns, a busy TCP app.
* `make -C netstack/formal`: `tcpsrv` proves tcp_server's AXI-Stream rules, one answer per
  segment back to its sender, never answering a RST, the page only on a good cookie, and the
  cookie round trip; `engine` now proves the TCP streams' bytes and lengths too. Mutants in
  `formal/mutate.py` (srv_*, eng_tcp_*) check the proofs catch the bugs they should.

## Labs

1. **Add `Content-Length`.** The page length is fixed: put it in the header (gen_rom.py knows
   it). Then try keeping the connection open: what would the server need to remember?
2. **Remember the client's MSS in the cookie**, as Linux does: 3 bits of the cookie pick one
   of 8 MSS values, so a page can be as big as the client takes. Where do the bits go?
3. **A page bigger than one segment.** The offset in the client's ACK says where it is: send
   the next segment from there. What happens when an ACK is lost? (Hint: duplicate ACKs.)
4. **A form that sets the LEDs:** `GET /led?5` lights LED 5. Where does the parser go?
5. **A real cookie hash.** Replace the CRC with a few rounds of SipHash (it's adds, rotates
   and XORs). What does it cost in LUTs and clocks?
