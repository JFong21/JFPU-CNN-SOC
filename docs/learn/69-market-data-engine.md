# 69. A market data engine in hardware

`mde/` turns the Nexys A7 into the first stage of a trading system's data path: it reads a
stock exchange's order feed off Ethernet, keeps the live order book of a few stocks, and sends
out the best bid and best ask every time one of them changes. It also measures, in clock
cycles, how long each of those takes from the first byte of the incoming packet to the first
byte of the outgoing one. Everything between the Ethernet pins and the outgoing update is RTL:
the UDP/IP stack in `netstack/` (its own guide is in `netstack/docs/learn/`) and the engine. No
CPU runs any code.

All of it is a learning model. The feed is synthetic (random stock names, prices and orders
from a simulated exchange), the board never connects to a real exchange, and nothing trades.

What you'll meet:

- what an order book is, and how an exchange's feed describes it message by message (the
  public Nasdaq ITCH 5.0 layout, carried in MoldUDP64 packets)
- sequence numbers on UDP: noticing a lost packet and asking for it again
- finding an order by its 64-bit reference in a hash table, in a fixed number of clocks
- finding the best price among 1,024 levels with a bitmap and two priority encoders
- conflation: how an output that can be slower than its input still never falls behind
- deadlock rules between an app and a network stack
- measuring latency with hardware timestamps, and what the number really contains
- a bottleneck in the stack that only a whole-board simulation at line rate showed

## 69.1 Order books

People who want to buy a stock send *bids* (buy 100 shares at $10.01 or less), people who want
to sell send *asks* (sell 200 at $10.04 or more). Orders that don't trade at once rest on the
exchange's **order book**: per stock, a list of price levels on each side, each with the total
shares resting there.

```
        bids                    asks
   shares   price          price   shares
      300   10.01   best   10.04      200
     1200   10.00          10.05      500
      100    9.98          10.07     1000
```

The **top of book** is the highest bid and the lowest ask (10.01 x 300, 10.04 x 200 here). Most
programs that watch a market care first about that line, and about seeing it change quickly.

An exchange publishes every change to its books as a stream of small binary messages. This
design uses the layout of Nasdaq's public ITCH 5.0 specification, which has seven messages that
change a book:

| type | name | says |
|---|---|---|
| `A` | add order | new order: reference, side B/S, shares, stock, price |
| `F` | add order (attributed) | the same, plus the firm's id |
| `E` | executed | `n` shares of order `ref` traded |
| `C` | executed with price | the same at a stated price |
| `X` | cancel | `n` shares of order `ref` withdrawn |
| `D` | delete | order `ref` withdrawn entirely |
| `U` | replace | order `ref` replaced by a new reference, shares and price |

Every message starts with its type, a *stock locate* code (a small number for the stock), a
tracking number and a timestamp; numbers are big-endian and prices have 4 implied decimals
(10.01 is 100100). Execute, cancel and delete messages carry only the order's reference, not its
stock, side or price: the receiver has to remember every resting order to know which level to
change. That is the job that makes this hard, and it is most of `md_book.sv`.

## 69.2 Sequence numbers over UDP

ITCH messages travel in **MoldUDP64** packets: a 20-byte header (a 10-byte session name, the
64-bit sequence number of the first message, a 16-bit message count) and then the messages,
each with a 2-byte length in front. The sequence numbers count messages, not packets, so a
packet with seq 1000 and 5 messages is followed by seq 1005.

UDP can lose packets, and a book that misses one message is wrong from then on. So the
receiver keeps `expected`, the next sequence number it needs:

- seq < expected: a duplicate (or partly one). Messages already applied are skipped.
- seq == expected: applied, `expected += count`.
- seq > expected: a **gap**. The packet is dropped (its messages can't be applied before the
  missing ones) and a re-request goes to the exchange's re-request server: the same 20-byte
  header with seq = expected and count = how many are missing. The server answers with the
  missing messages, repacked into packets as it likes; the receiver treats them like any other
  packet.

A heartbeat (count 0) carries the next sequence number, so even a lost *last* packet is noticed
at the next heartbeat. Count 0xFFFF means end of session. A re-request can be lost too, so the
engine asks again when a gap packet arrives and either `expected` moved since the last request
or `REQ_WAIT` clocks (5 ms on the board) passed. `md_rx.sv` does all of this as the bytes arrive.

## 69.3 The pieces

```
 RMII pins ── netstack (MAC, ARP, IPv4, UDP) ──m_*──> md_rx ──message──> md_book
                    ^                                  │ end of datagram     │ best levels
                    └────────────────s_*──── md_engine (snapshot, update, re-request, replies)
```

- **md_rx** parses each datagram byte by byte: the MoldUDP64 header, the sequence check, each
  message's length and the fields the book needs. For the 7 book types it hands `md_book` one
  decoded message (op, slot, reference, new reference, side, shares, price); other types are
  counted and skipped. It also takes the control datagrams on port 26401: `C` configures up to 8
  stock slots (locate code and base price each, where to publish, where to send re-requests)
  and starts everything over; `Q` asks for the 35 counters.
- **md_book** keeps the order table and the price ladders, and after each message the best bid
  and ask of the book it changed (69.4, 69.5).
- **md_engine** takes a snapshot of the tops at the end of each feed datagram and sends the
  update, the re-request or the control reply on the stack's send stream (69.6), and keeps the
  counters and the latency statistics (69.8).

The reference is `mde/model/md_model.py`. Its docstring is the specification (every counter,
every rejection rule), it builds the feed (encoders for each message, a simulated exchange with
a drifting price and a realistic mix of adds, executions, cancels, replaces and other message
types) and it computes exactly the datagrams the hardware must send.

## 69.4 Finding an order in a fixed number of clocks

An execute message says "order 81,234,551 traded 100 shares". To change the right level, the
engine needs that order's stock slot, side, price level and remaining shares. The board keeps
up to 4,096 resting orders in a **hash table** with 1,024 buckets of 4 ways:

- the bucket is a hash of the 64-bit reference: XOR of its 10-bit pieces (`fold_hash`). Exchange
  references mostly count up, so neighbouring orders land in neighbouring buckets.
- each way is its own block RAM, so one read returns all 4 entries of a bucket at once, and
  four comparators find the order (or the first free way for a new one) in one clock.
- an entry is {valid, reference, slot, side, level, shares}: 1+64+3+1+10+32 bits.

A full bucket drops the new order and counts `table_full`. A real system would size the table
for the market (millions of orders) or add an overflow area; here the counter makes the loss
visible and the tests check that the book is still exactly the model's for every order that
fit.

## 69.5 The best price among 1,024 levels

Each stock slot has a window of 1,024 one-cent levels above its base price (from the `C`
config) on each side. A level's total shares live in a RAM word, so an add is "read, add,
write". The trouble is the top of book: when the best bid's last order is executed, the engine
needs the *next* best level, which may be any distance away.

The answer is a two-level **bitmap**: one bit per level, set while the level holds shares, 32
bits to a RAM word, and per book a 32-bit summary register with one bit per bitmap word that
has any bit set. The best bid is the highest set bit: a priority encoder on the summary picks
the word, one RAM read, a priority encoder on the word picks the level (for asks, the lowest
set bit). Three clocks, whatever the book looks like. A ladder word is only trusted while its
bit is set, so clearing all the books (a `C`) clears only the bitmaps, 32 words a book, not
16,384 ladder words.

Turning a price into a level needs a division by 100. `md_book` multiplies instead:
`level = (x * 5243) >> 19` is exact for every multiple of 100 below 102,400, and the result is
accepted only if `level * 100 == x`, which also rejects prices that aren't on the cent grid.
One message takes 6 to 13 clocks; the shortest book message is 19 bytes (plus its 2-byte
length), so the book is always ready before the parser has the next message.

## 69.6 Publishing, and conflation under load

At the end of each feed datagram the engine compares every slot's top (bid price and shares,
ask price and shares) with what it last published, and sends one `T` datagram to the multicast
group 239.7.7.2, port 26402, listing the slots that changed:

```
'T'  pub_seq u32  feed_seq u64  rx_ts u32  n u8  then n x (slot u8, locate u16,
                                                  bid_px u32, bid_qty u32, ask_px u32, ask_qty u32)
```

`feed_seq` is the sequence number the snapshot reflects, so a receiver knows exactly which state
of the market it is looking at.

What if feed datagrams arrive faster than updates can leave? A short feed datagram can arrive in
about 400 clocks; an update with all 8 slots is a 170-byte payload, about 230 bytes on the wire. An output queue would
grow without limit. Instead, a datagram's end only marks the tops as **dirty**. The update
starts when the output is free, the previous update has left the wire, and the parser sits
between datagrams. At light load that is the clock after the datagram ends; under load, several
feed datagrams fold into one update (conflation), and each update is still exactly right for the
`feed_seq` it carries. The amount of folding grows with the load by itself, so the output can
never fall behind.

## 69.7 Deadlock rules with the stack

netstack's app contract (from its guide) has two rules that matter here: the stack never starts
handing a datagram to the app while the app's `s_tvalid` is up, and once it has started the app
must take the whole datagram. If the parser ever waited for the output inside a datagram while
the output waited for the stack, which waits for the parser, nothing would move. So:

- nothing on the input side ever waits for the output. md_rx waits only for md_book, for a
  bounded number of clocks, and only at a message's end or a datagram's end.
- every answer (update, re-request, control reply) is only marked pending at the datagram's end
  and sent when the output is free; a `C` that arrives while an update waits can't change it,
  because the update keeps its own copy of the locate codes and base prices.
- once the output starts, `s_tvalid` stays up without a gap until its last datagram is taken.

The formal proof in `mde/formal/rx` shows md_rx's half for any input, and the block testbench
checks every clock that the parser never holds a datagram for anything else.

## 69.8 Measuring latency

The stack takes a timestamp input; here it is a free-running clock counter. The stack stamps
each received frame at its first byte after the start-of-frame delimiter (`m_tts`), and for an
update sent with `s_tsreq`, the first byte of the outgoing frame on the wire (`tx_ts`). The
difference is the **wire-to-wire latency**, in 20 ns clocks. The engine keeps min, max, sum
and count, and a 16-bin histogram of the *reaction* time: the latency minus the time the
incoming frame itself took on the wire (4 clocks a byte at 100 Mb/s).

The reaction time is the honest number, because the stack is store-and-forward: it can't hand
over a frame until the frame check sequence at its end has been checked, so the whole incoming
frame is always part of the wire-to-wire time.

## 69.9 The bottleneck only the board simulation found

The block tests drive md_engine directly and passed. The whole-board test (`make board`:
the real board top with a Python exchange on the RMII pins, `mde/dv/test_board.py`) sent the
feed at full line rate and lost 17 to 29 packets per run to the stack: `rx_drop` counted up and
the engine had to re-request.

A clock-by-clock trace showed why. netstack keeps two receive slots, and a slot is only taken
when a frame starts. Its delivery to the app went `DELIV_F`, `DELIV_V`, `DELIV_F`, ...: one byte
every 2 clocks, because the receive buffer's RAM answers one clock after the address. A
300-byte frame took ~600 clocks to hand over, while the next short frame arrived in ~380; a
third frame found both slots full and was dropped. The engine was idle the whole time.

The fix is in `netstack/rtl/net_engine.sv`: on a byte the app takes, the RAM address already
looks one byte ahead (`rb_addr = i + 1`), so `DELIV_V` hands over a byte every clock and
`DELIV_F` only waits for the first one. netstack's own 37 tests and 15 quick proofs pass (one
helper assertion, `h_dlv2`, now relates `rb_data` to `{j_slot, i}`), and every design built on
the stack gets the faster delivery (lab 9 in `netstack/docs/learn/10-labs.md` was this
exercise). With it, the line-rate test has no gaps, and the idle wire-to-wire latency dropped
from 561-690 to 522-630 clocks.

## 69.10 How it's tested

- `make -C mde model`: the model's self-test. 3,000 packets from the simulated exchange; the
  model's books must equal the exchange's own list of resting orders level by level.
- `make -C mde test`: 15 block tests (`mde/dv/test_mde.py`, Verilator testbench
  `mde/dv/tb/md_tb.sv`). Every outgoing datagram must equal the model's byte for byte, every
  counter must match. The testbench emulates the stack's handshakes with random gaps and stalls,
  checks the stack contract every clock, and starts all RAMs as random noise
  (`+verilator+rand+reset+2`): without that, a planted bug where the ladder ignored its bitmap
  bit passed every test.
  Tests cover duplicates, repacked re-sends, heartbeats, end of session, lost packets and lost
  answers, malformed datagrams of every kind, hand-made book cases (the best level emptying
  across bitmap words, over-size executions, replaces out of the window), a tiny table that
  overflows, other sizes (1 slot with 32 levels, 2 with 64), a `C` in the middle, and level
  sums that wrap past 2^32 shares (the review found the model and the RTL disagreed there).
- `make -C mde board`: the whole board top with `mde/dv/simnet.py` as exchange and PC (ARP,
  multicast, re-requests answered by the simulated server): full line rate with no gaps,
  paced packets for the idle latency, and 10% of packets lost with recovery.
- `make -C mde formal`: md_rx proved by k-induction (one message handed over per message, in
  sequence order, `expected` only moves forward, the parser never holds a datagram except
  for the book), and md_book checked by BMC to depth 20 on a small configuration (bitmap,
  summary, live entries and tops stay consistent for any message sequence). BMC found a real
  bug: with one bitmap word per book, the bitmap address lost the book bit and two books shared
  a word. The book's full induction proof didn't finish in 30 minutes, so it stays bounded.
  Know what depth 20 buys: from reset the book spends 2 clocks clearing and 8-11 per message,
  so the check covers every sequence of **at most 2 messages** into a 4-order table. A third
  order in a bucket (`table_full`), a level holding three orders, a reduce after a replace, a
  `clear` after activity: none of those is in reach. Deeper runs don't help (step 20 already
  takes minutes with Yices and with ABC's bmc3, even with references, shares and prices drawn
  from small ranges). Those cases rest on the simulation tests above, which run thousands of
  random messages byte-exact against the model in small configurations that force full buckets
  and bitmap-word crossings.

## 69.11 Numbers

| | |
|---|---|
| clock | 50 MHz (the RMII clock), 20 ns |
| capacity | 8 stocks, 1,024 one-cent levels a side, 4,096 resting orders (1,024 x 4) |
| book message | 6-13 clocks |
| idle wire-to-wire | 522-630 clocks (10.4-12.6 us), most of it the incoming frame itself |
| under full load | 671-1,713 clocks wire-to-wire; reaction 192-447 clocks |
| Vivado 2023.2 | 50 MHz met: WNS +1.885 ns, WHS +0.015 ns, no critical warnings |
| size | 7,681 LUTs, 9,425 flip-flops, 32.5 block RAMs, 12 DSPs (stack included); the order table ways, ladders and bitmaps all became block RAM |
| worst path | an order table way's block RAM read, through the hit compare and the shared write data, to another way's write port |

## 69.12 On the board

The board answers ping at 192.168.7.10 (or `.SW[7:0]`). On a PC at 192.168.7.1 on the same
cable:

```
python3 mde/host/md_watch.py --iface 192.168.7.1          # prints every top-of-book update
python3 mde/host/md_feed.py --board 192.168.7.10 --iface 192.168.7.1 --rate 2000 --drop 0.05
```

`md_feed.py` configures the board, multicasts the synthetic feed, answers re-requests (with
`--drop` it skips some packets on purpose) and prints the board's counters and latency at the
end. LEDs: LED0/1 frames in/out, LED2 waiting for a gap to fill, LED3 an update, LED4 a
re-request. `SW[12:11]` picks the 7-segment display: messages applied, updates / re-requests,
latency min / max, or the best bid price of the slot in `SW[10:8]`.

The PC tools have run unchanged against the simulated board over Linux's own network stack:
`sudo make -C mde tap` makes a TAP device (192.168.7.1) the PC's Ethernet port and the board
testbench the cable, then runs `md_watch.py` and `md_feed.py` with 10% of packets dropped. The
feed catches up by re-request and `md_watch.py` gets every update the board counted. They
haven't run on Windows or on the real cable yet. On a Windows PC: give the Ethernet adapter the
static address 192.168.7.1 / 255.255.255.0, run them with `py` instead of `python3`, and allow
Python through Windows Defender Firewall when it asks (the board's re-requests to port 26403 and
the multicast updates are unsolicited inbound UDP, which the firewall drops otherwise).

## 69.13 Things to try

1. **Cut the reaction time.** The update is built only after the datagram ends. Could the
   engine start sending the header while the last message is still in the book? What does
   that do to the deadlock rules in 69.7?
2. **Cut-through receive.** Store-and-forward puts the whole frame in the latency. What would
   delivering bytes before the FCS check need, and how would the app undo a bad frame?
3. **More orders.** Put the order table in the DDR2 (guide 22) with an on-chip cache. How many
   clocks does a miss cost, and how does the conflation hide it?
4. **Depth of book.** Publish the best 5 levels per side. The bitmap already finds the next
   level: how many encoder steps is that?
5. **A trade feed.** Count shares traded per stock from `E`, `C` and the `P` (trade) messages
   and publish them with the top of book.
6. **Prove the book unbounded.** Find the invariant that lets `book.sby prove` finish: which
   facts about the table entries and the ladders does induction need?
