# 76. A memcached server in hardware

`kvs/` turns the Nexys A7 into a small in-memory database: a key-value store that speaks
**memcached's** protocol over Ethernet. A program on a PC can `set` a value under a key, `get`
it back, `delete` it, add to a counter with `incr`, and the usual memcached clients work
against the board unchanged. The values live in the board's 128 MB DDR2. When it is full the
store throws out items nobody has asked for lately, and items with an expiry time disappear
when it passes. Everything from the Ethernet pins to the DDR2 is RTL: the UDP/IP stack in
`netstack/`, the protocol engine, the hash index, the memory allocator, the DDR2 bridge and
Xilinx's memory controller. No CPU runs any code.

What you'll meet:

- what memcached is, its text protocol, and its UDP framing
- a reference model that copies a real server down to its oddities, and how to check it
- a hash table in DRAM: two-choice hashing with 4-entry buckets, no chains
- slab allocation and the CLOCK algorithm instead of a least-recently-used list
- lazy expiry, and `flush_all` without touching memory
- parsing text in hardware: a tokenizer, C's `strtoull` rules, decimal printing with double dabble
- the rules between an app and a network stack, and the bottleneck they hid
- what happens when a client restarts
- latency in clock cycles against memcached on a PC, and why the two numbers aren't the same kind

## 76.1 memcached

memcached is the cache that sits in front of most large websites' databases. A web server
that needs a user's profile first asks memcached for `user:1234`; only on a miss does it ask
the database, and then it stores the answer in memcached for next time. memcached is just a
big hash table in RAM with a network port. It forgets things when it runs out of room (the
least recently used first) or when they expire, and that's fine, because the database still
has them.

The protocol is lines of text. A client sends

```
set greeting 0 300 5
hello
get greeting
```

and the server answers `STORED`, then `VALUE greeting 0 5`, `hello`, `END`. The numbers after
the key are *flags* (32 bits the client can use as it likes), the *expiry* in seconds (300 =
five minutes, 0 = never) and the value's length in bytes. Every line ends in `\r\n`. Other
commands: `add` (only if absent), `replace` (only if present), `append`/`prepend`, `cas`
(compare and swap: store only if nobody changed the item since my `gets`), `incr`/`decr`
(the value is a decimal number), `touch` (new expiry), `gat` (get and touch), `delete`,
`flush_all`, `stats`, `version`, `verbosity`, `quit`.

memcached listens on TCP and, if asked, on **UDP** port 11211. A UDP request is one datagram:
an 8-byte header (request ID, sequence number, total datagrams, reserved; 16 bits each) and then
the text. The answer comes back with the same request ID, cut into pieces of at most 1,400
bytes, each labelled "piece *n* of *total*". There is no connection and no retransmission: a
lost datagram is a lost request, and the client asks again after a timeout. That makes UDP a
good fit for hardware: no TCP state machine, no per-client memory.

## 76.2 The reference model is a copy of real memcached

`kvs/model/kv_model.py` is the specification. For the same request datagrams and the same clock
it gives the same answer bytes and leaves the same bytes in DDR2 as the RTL, and the tests
check both. But a model of my own idea of memcached would only prove that the RTL matches my
idea. So the model was first checked against **memcached 1.6.24** itself (`make -C kvs
memcached`): thousands of random commands, valid and broken, go to both, and every answer must
match byte for byte.

That turned up behaviour no documentation mentions. Some examples, all kept in the model and
the RTL because a client could depend on them:

- flags, expiry and length are parsed as 64-bit numbers and then silently cut to 32 bits, so
  `set k 4294967297 0 1` stores flags 1
- `incr` of a value with room to spare rewrites it in place, padded with spaces: `set n 0 0 2`
  `10`, `decr n 1` leaves the value `9 ` (two bytes). (memcached makes a new, shorter item
  instead if one of its background threads holds the item at that moment, for example within
  about a second of a `get` that queued it for an LRU move; the board always rewrites in place)
- in `get a b c` with a key longer than 250 bytes, memcached throws away every answer since
  the last one it finished, and prints only the error
- `flush_all` with no delay changes the cas counter; with a delay it doesn't
- a NUL byte ends a command line (memcached reads it as a C string: `get k\0zz` asks for `k`),
  while a value may contain NULs (`incr` on `12\0ab` gives 13)
- numbers follow C's `strtoull`: leading spaces and a `+` are fine, `-1` is "negative unsigned"
  and rejected, `18446744073709551616` is out of range

Some odd inputs make memcached's UDP side lose track of itself: answers come back under the
*next* request's ID, and empty "0 of 0" datagrams appear after a `noreply`. Those cases are
compared over memcached's TCP port instead, which runs the same parser. The board doesn't copy
the UDP bugs.

Where the board is deliberately different (the model's docstring has the full list): items up
to 2,048 bytes (memcached: 1 MB), at most 8 KB of answers per request datagram, CLOCK instead of
LRU, and `stats` prints its own set of counters (`evictions`, `reclaimed`, `pages_used`,
`conflict_evictions`, `rx_dropped`, ...). `version` answers `1.6.24-kvs`.

## 76.3 The pieces

```
  RMII pins -> netstack (UDP/IP, 50 MHz)
                 |  datagrams to port 11211
               kv_rx      8 request slots x 2 KB, header checked, full slot = dropped and counted
                 |
               kv_cmd     the protocol: tokenizer, number parser, key hashing, command FSMs,
                 |  ops   printer (strings, decimal numbers, keys, values)
               kv_store   the database: index lookups, slab allocator, CLOCK hand, item writes
                 |  16-byte words
               ddr_bridge (rtl/ddr, guide 22) -> MIG -> DDR2 (81.25 MHz)
               kv_tx      2 answer buffers x 8 KB, cut into <= 1,400-byte datagrams -> netstack
```

`kv_engine` wires them up and keeps the `stats` counters. The board top
(`kvs/board/nexys_a7_kv_top.sv`) adds the clocks, the PHY reset, the IP address (192.168.7.10,
or `192.168.7.SW[7:0]`), LEDs and the 7-segment display.

## 76.4 The index: a hash table in DRAM

DDR2 is big but slow to start a read: from the engine's side a word comes back a few dozen
clocks after it was asked for (a clock-domain crossing each way and the controller's own
pipeline).
So the index is designed around *how many reads* a lookup takes, not how many compares.

The first 2^HB words of DDR2 (16 MB on the board, HB = 20) are the index: 2^20 **buckets**, each
one 16-byte word holding four 32-bit entries. An entry is a valid bit, an 8-bit *tag* and the
address of the item. A key gets two hashes, CRC-32 and CRC-32C (different polynomials, so
independent enough), and each picks a bucket. A lookup reads both buckets (two reads, issued
back to back), and for each entry whose tag matches the key's tag it reads the item and
compares the whole key. The tag makes a wasted item read rare: 1 in 256 per occupied entry.

This is **two-choice hashing**: a new key goes in whichever of its two buckets has room. With
one choice, some bucket fills up long before the table does; with two, the table can get very
full before a key finds all eight of its entries taken. When that does happen the store evicts
one of the eight (counted as `conflict_evictions`). No chains, so a lookup is always at most 2
bucket reads plus one item read per tag match.

## 76.5 Memory for the values: slabs and a clock hand

The rest of DDR2 is 112 **pages** of 1 MB. Like memcached, the store has **slab classes**:
slots of 64, 96, 128, 192, ... 2,048 bytes (each 1.5 times the last). An item (32-byte header,
key, value) goes in the smallest class it fits. Each class takes a page when it needs one and
carves it into slots. Pages are never given back. This wastes some space inside slots but
never fragments: any free slot of a class fits any item of that class.

When a class needs a slot and there are no pages left, it must evict. memcached keeps a doubly
linked LRU list per class and moves an item to the front on every hit. In DRAM that would
cost two or three extra writes per `get`. The store uses **CLOCK** instead: every item has a
`ref` byte, set by a hit (one masked write, and only when it was clear). Each class has a clock
hand that walks its slots in address order. A free slot, an expired item or a flushed item is
taken at once. An item with `ref` set gets its `ref` cleared and a second chance; one with
`ref` clear is evicted. After `SWEEP` second chances in one allocation the next item is evicted
anyway, so a set can't wait forever. CLOCK approximates LRU closely with one write per hit
instead of a list.

**Expiry is lazy.** Nothing scans memory for expired items. A `get` that finds one unlinks it
and answers as a miss, and the clock hand takes expired items first. **`flush_all` touches
nothing:** it notes the current cas counter, and every item whose cas is not larger counts as
dead from then on. Every stored item gets a new cas, so items set after the flush are alive.

## 76.6 Parsing text in hardware

`kv_cmd` reads the request one byte per clock from `kv_rx`'s slot. For each line it first
**tokenizes**: find the `\n`, remember where the first eight tokens start and how long they
are, count the tokens, keep the first 10 bytes of the command word and the last token's first
bytes (to spot `noreply`). Then the command's state machine runs, calling small shared
routines:

- *key copy*: the key goes byte by byte into a key buffer (for `kv_store`'s compares) and the
  build buffer (the new item's bytes), through CRC-32 and CRC-32C on the way
- *number parse*: C's `strtoull`/`strtol` as memcached calls them, a byte a clock: leading
  whitespace, sign, digits with an overflow check (`x * 10 + d`), the end of the token
- *printer*: answers are small programs of steps (a constant string from a ROM, a decimal
  number, the key, the value streamed out of DDR2). Decimal output uses **double dabble**:
  shift the binary number into a BCD register one bit at a time and add 3 to every digit that
  is 5 or more before each shift; after 64 shifts the BCD register holds the decimal digits.

The printer writes into one half of `kv_tx`'s answer buffer. If an answer would pass the half's
8 KB, the command's output is replaced by `SERVER_ERROR out of memory writing get response`,
as memcached does when it runs out of buffer.

## 76.7 The rules between the engine and the stack

`netstack`'s app ports have rules (guide 69.7): the stack never waits for the app to take a
received byte, and an app sending a datagram must keep its data steady until it's taken. The
store follows them by *buffering at both ends*: a received datagram goes into one of
`kv_rx`'s 8 slots at line rate, whatever the engine is doing, and an answer is complete in
`kv_tx` before its first byte is offered to the stack.

The whole-board simulation still lost requests at first, for two reasons inside the stack:

1. **The stack has only two receive slots**, allocated at the start of a frame. While a long
   request is being delivered, two more short frames arriving at full line rate fill both, and
   a third is lost.
2. While the stack is waiting to *send* (both its transmit halves busy, or a frame going out on
   the wire), it doesn't deliver received frames either. An answer handed over at the wrong
   moment made the stack sit in that state while requests piled up.

The fix for the second: the stack now tells the app when it is sending (`tx_wire`, next to
`rx_pend`, which says received frames are waiting), and `kv_tx` starts an answer only when
neither is set. Answers can always wait a little in `kv_tx`; received frames can't. The first
is a limit of `netstack`, not of the store, so it is written down rather than fixed: with at most
two requests in flight at a time the board drops nothing, and under a full-rate burst of tiny
requests a few are lost in the stack (see 76.10). memcached's UDP protocol expects that, which
is why clients time out and retry.

## 76.8 When a client restarts

memcached keeps no state per client on UDP: no connection, no session, no memory of request
IDs. Neither does the board. A client that crashes and starts again, with a new socket and its
request IDs counting from 0 again, is answered at once (`test_restart`, `test_client_restart`).
The only thing to watch is on the client's side: an answer to a request sent just before the
restart can still arrive afterwards, possibly with an ID the new client is now using. A client
must check that an answer's ID is the one it is waiting for and that its pieces add up, and
`kvs/host/kv_client.py` does. (Real memcached sends every answer piece labelled "0 of 1", even
`END` after a big `get`, so the client also waits a moment for more "0 of 1" datagrams.)

## 76.9 How it's tested

| | what | checked against |
|---|---|---|
| `make -C kvs memcached` | the model, 1,500 random plain commands over UDP and odd inputs over TCP, plus hand-picked cases | memcached 1.6.24, byte for byte |
| `make -C kvs test` | `kv_engine` + `ddr_bridge` + a DDR2 model: random traffic with and without odd inputs, eviction with 300 keys, hash conflicts (8 buckets), cas, expiry, 8 KB answers, stalls everywhere, restarts, broken frames, bursts, and a fuzzer (bytes flipped, inserted, cut; NULs, hundreds of keys, 600-byte keys, lines with no end) | the model: every answer datagram *and every word of DDR2* |
| `make -C kvs board` | the whole board top, a Python PC on the RMII pins (ARP, UDP): 150 mixed requests, `noreply`, 1,400-byte values, a client restart, latency and throughput | the model; no drops with up to 2 requests in flight |
| `sudo make -C kvs tap` | the board simulation behind a TAP device, so Linux's real network stack and real clients talk to it: `kv_client.py`, libmemcached's `memccp --udp` and `memcaslap -U` | the same commands sent to a real memcached; files read back; no client errors |
| `make -C kvs formal` | `kv_tx`: each answer cut into the right pieces with the right headers, offered only when allowed, steady until taken; `kv_rx`: every datagram to 11211 kept or counted as dropped, requests out in order, the stack never held (k-induction) | properties; `formal/mutate.py` checks 10 planted bugs are all caught |

A soak run of 18,000 datagrams across 12 seeds and different index sizes and stall patterns
also matched the model everywhere.

## 76.10 Numbers

Measured in the whole-board simulation, from the request's first byte on the RMII pins to the
answer's first byte, in 20 ns clocks. **These are simulated**, with a DDR2 model whose delay is
close to, but not exactly, the real MIG's.

| request | wire to wire | after the request's last byte |
|---|---|---|
| `get` hit, 10-byte value | 633 clocks (12.7 us) | 377 clocks (7.5 us) |
| `get` miss | 464 (9.3 us) | 204 (4.1 us) |
| `set`, 10-byte value | 648 (13.0 us) | 320 (6.4 us) |
| `get`, 1,000-byte value | 2,685 (53.7 us) | 2,429 (48.6 us) |

A burst of 200 `get` requests back to back at full line rate (148,000 frames a second, the most
100 Mbit Ethernet carries) was answered at **107,000 requests a second**; 37 were dropped
because all 8 request slots were full, 10 inside the stack.

The same kind of measurement for real memcached 1.6.24 on a PC (in the build container, over
the loopback interface, one request at a time): a `get` round trip from Python takes a median
**44 us**, about 22,000 requests a second; `memcaslap` with one connection reached 22,800 a
second. That is not a fair race in either direction. The PC number includes Python, two trips
through the kernel's network stack and no wire at all; the board number includes receiving the
whole frame at 100 Mbit (256 clocks for the smallest frame) but no PC. What the numbers do say:
the board's own work for a hit is about 7.5 us, including the stack's checks and DDR2 reads
that depend on each other (the buckets, then the item),
and it answers small requests about as fast as 100 Mbit Ethernet can bring them. A 1,000-byte
value is slow because the whole answer is built before it is sent and the value is copied a
byte a clock.

Size and timing from Vivado are in 76.12.

## 76.11 On the board

Program `kvs/build/nexys_a7_kv.bit` (built with `kvs/scripts/build.tcl`), connect the board's
Ethernet to a PC with the address 192.168.7.1 / 255.255.255.0, and:

```
python3 kvs/host/kv_client.py --host 192.168.7.10 set greeting hello
python3 kvs/host/kv_client.py --host 192.168.7.10 get greeting
python3 kvs/host/kv_client.py --host 192.168.7.10 stats
python3 kvs/host/kv_client.py --host 192.168.7.10 bench
```

Any memcached client that speaks UDP works too, for example libmemcached's
`memccp --udp --servers=192.168.7.10 file` and `memcaslap -s 192.168.7.10:11211 -U`. LEDs: LED0/1
frames in/out, LED2 the store is ready (index cleared after DDR2 calibration), LED3 blinks on
each answered request, LED4 on an eviction, LED15..8 the address's last octet. `SW[12:11]`
picks the 7-segment display: requests / datagrams sent, items stored, get hits / misses, or
evictions.

**Keep it on a private cable or LAN.** Like any memcached on UDP, the board has no access
control and answers whatever address a request claims to come from. A forged 20-byte
`get k k k k` can make it send 8 KB to someone else, which is the reflection attack that made
memcached turn UDP off by default in 1.5.6 (2018). The hashes (CRC-32 and CRC-32C) have no secret
key either, so anyone who can send requests can pick keys that all land in the same two buckets
and push other keys out (`conflict_evictions`). Neither matters on a cable to your own PC.

## 76.12 Vivado

Vivado 2023.2, commit 024f6f1 (the reviewed RTL, `kvs/scripts/build.tcl`): **50 MHz met**, WNS
+1.316 ns (a path inside the MIG), WHS +0.024 ns. The whole design takes 12,532 LUTs (927 as
memory), 11,163 flip-flops, 12 block RAMs (RAMB36) and no DSPs, which is 20% of the XC7A100T's
LUTs.

| block | LUT | LUT RAM | FF | RAMB36 |
|---|---|---|---|---|
| `kv_cmd` (protocol) | 4,766 | 274 | 1,857 | 2 |
| `kv_store` (database) | 1,993 | 86 | 2,300 | 0 |
| `kv_rx` | 276 | 0 | 628 | 4 |
| `kv_tx` | 170 | 0 | 202 | 4 |
| `net_stack` | 1,615 | 0 | 1,710 | 2 |
| `ddr_bridge` | 286 | 198 | 115 | 0 |
| MIG (Xilinx DDR2 controller) | 3,385 | 354 | 3,162 | 0 |

(`net_stack` and `ddr_bridge` rows are from the first build, 5854332, which met timing with
12,457 LUTs.) Every memory went where it was meant to: the 16 KB request and answer buffers 4 RAMB36 each,
the build buffer 2 RAMB36, the key buffer and the DDR2 read FIFO LUT RAM, the printer's string
ROM LUTs. Nothing became thousands of flip-flops, as happened to the gzip compressor's first
build (guide 65). The open-source estimate (`make -C kvs est`, MIG not counted) said 8.9k LUTs,
7.2k FFs and 12 block RAMs; Vivado without the MIG is 9.1k LUTs and 8.0k FFs (5854332), so this time the
two agree.

The slowest path in the engine has 6.1 ns to spare at 20 ns: a key-buffer lane select into the
number parser's 64-bit multiply-by-ten carry chain, 25 logic levels (at 5854332 it was the
parser's value into a compare, +5.4 ns). (The estimate's worst, 12.5 ns, was a similar chain.) Vivado's DRC
warns (REQP-1839) that registers with an asynchronous reset drive block RAM address pins.
That matters only if the reset arrives while a RAM is being written; the store's buffers are
rewritten before they are read after a reset, so it is harmless here, as for the gzip
compressor. The critical warnings all come from the MIG: when it is generated, its 199.995 MHz input clock
rounding and a constraint for a clock the configuration doesn't have; on every build, the black
box the script fills in after synthesis.

## 76.13 Things to try

1. **More slots in the stack.** Give `netstack` four receive slots, or allocate them at the end
   of a frame. Does the burst in 76.10 still lose anything?
2. **Send while building.** Start sending the first 1,400-byte piece of a big answer while the
   rest is still being copied. What does that do to the stack rules in 76.7?
3. **A cache in front of the DDR2.** Keep the most used buckets in block RAM. How many clocks
   does a hit save, and what happens to the DDR2 contents check in the tests?
4. **Meta commands.** memcached 1.6's `mg`/`ms` commands are shorter and binary-safe. Which
   parts of `kv_cmd` would they reuse?
5. **Watch CLOCK work.** Run `test_evict` with different `SWEEP` values and plot the hit rate of
   a skewed key mix (some keys asked for much more often). How close is it to true LRU?
