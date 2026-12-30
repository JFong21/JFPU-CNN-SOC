# 79. A network threat detector in hardware

`ids/` turns the Nexys A7 into a small **network intrusion detection sensor**: a box that
watches a copy of the traffic on a network and raises an alert whenever a packet carries
something that matches one of its rules. Think of a smoke detector for a network. It doesn't
block anything and it never answers the traffic it watches; it just reports "rule 1002 matched
in the TCP stream from 10.0.0.5:51000 to 10.0.0.9:80, at byte 4,113".

The board checks every TCP and UDP payload against up to 256 rules written as regular
expressions, all of them at once, one byte per clock, which is four times faster than 100 Mb/s
Ethernet brings the bytes in. A pattern split across two TCP segments still matches, because
the board keeps the match state of each TCP stream. Rules are loaded over the network while it
runs, without rebuilding the FPGA. There is no CPU: Ethernet pins to alerts, it's all RTL.

Everything here is defensive and synthetic. The rules in `ids/rules/demo.rules` are made-up,
harmless test patterns (a canary token, a fake beacon, the middle of the EICAR antivirus test
string), and the traffic comes from a generator on the PC. Keep the board on a cable between
it and your PC.

What you'll meet:

- what an intrusion detection system does, and what a "rule" is
- regular expressions as automata, and why software matchers can't simply be copied into RTL
- **shift-and**: running every rule in parallel as one long bit vector, including `?`, `*`
  and `{m,n}` with a subtraction trick
- following TCP streams: sequence numbers, retransmits, holes, a flow table
- loading new rules safely while traffic flows: double banking and generations
- checking the hardware against two independent matchers, Hyperscan and Suricata
- proving the matcher's step equal to the textbook automaton, for every input, with formal tools

## 79.1 What an IDS does

A network switch can **mirror** a port: send a copy of every frame on it to another port.
Plug a sensor into that mirror port and it sees all the traffic without being in its way.
If the sensor is slow or broken, the network carries on; this is why such sensors are passive.

The sensor's knowledge is its **rule set**. Snort and Suricata, the two well-known open-source
ones, have rules like

```
alert tcp any any -> any 80 (msg:"admin page probe"; pcre:"/GET \/admin[0-9]+/i"; sid:1001;)
```

which says: in TCP traffic to port 80, if the data contains `GET /admin` followed by digits
(any case), report rule 1001. Real rule sets have tens of thousands of these, mostly plain
strings with some regular expressions. Our rule file keeps only what matters for the hardware:

```
# <id> <proto> <port> /<regex>/<flags> [message]
1001 tcp 80    /GET \/admin[0-9]+/i              test: admin page probe
1006 tcp 21    /^USER anonymous/i                test: anonymous FTP login (start of stream)
1007 tcp any   /(cmd|exec)\.(exe|sh)\?arg=/      test: script with an argument
```

The port matches if it is the packet's source **or** destination port, so one rule covers both
directions of a conversation. `^` means "at the start of the stream" (or of the UDP payload).

Two things make the job hard. First, speed: every byte of every packet must be checked
against every rule before the next bytes arrive. Second, TCP: an application's data is a
stream of bytes cut into segments wherever the sender's network stack likes. An attacker who
knows the sensor looks at packets one at a time simply cuts the stream in the middle of the
pattern. A sensor that is worth anything must **reassemble** the stream, or at least carry
its matching state from one segment to the next. Ours does the second.

## 79.2 Regular expressions are automata

A regular expression describes a set of strings, and every regular expression can be turned
into a **finite automaton**: a set of states, with arrows labelled by characters. For
`ab*c`:

```
   start --a--> (1) --c--> ((3))       (1) --b--> (2), (2) --b--> (2), (2) --c--> ((3))
```

A **deterministic** automaton (DFA) is in exactly one state at a time and moves along one arrow
per byte: a table lookup per byte, as fast as it gets. The catch is size: combining many rules
into one DFA can multiply the number of states, and `.*` in the middle of patterns makes it
explode. A **non-deterministic** automaton (NFA) can be in many states at once; it has about
one state per character of the pattern, so its size is easy to predict, but software has to
track a whole set of active states per byte, which is slow.

Hardware turns this around. A set of active states is just a bit vector, one bit per state,
and updating all bits in one clock costs only wires and gates. That is the idea behind this
whole project.

## 79.3 Shift-and

Number the characters of a pattern 0, 1, 2... One bit per character: bit p of the state `D`
is 1 when "the pattern's first p+1 characters match the text ending at the current byte". For
each possible byte value c, a mask `B[c]` has bit p set when character p accepts c. For a plain
string the step per byte is

```
D' = ((D << 1) | 1) & B[c]
```

Shift moves every partial match one character further; the `| 1` starts a new attempt at every
byte; the `& B[c]` keeps only attempts whose next character accepts this byte. When the last
character's bit is 1, the pattern has just matched. That is the classic **shift-and**
(Baeza-Yates and Gonnet). A character class like `[0-9]` costs nothing extra: it just sets bit
p in ten of the `B` rows.

Many patterns? Put them end to end in one long vector. Pattern 2's first bit gets its own
"start" bit instead of receiving pattern 1's last bit. In general: a mask `I` of start
positions, a mask `M` of match positions, and

```
D' = ((D << 1) | I) & B[c]
```

With 1,024 positions, one step is 1,024 two-input ANDs and ORs plus a read of a 1,024-bit row
of `B` from block RAM. That is easy in an FPGA and runs at one byte per clock no matter how
many patterns there are, as long as they fit.

### Repeats and optional characters

`x+` is a self-loop: bit p may also stay set if the byte is accepted again. Add a mask `R`:

```
E = (((D << 1) | I) & B[c]) | (D & R & B[c])
```

`x?` (and so `x*` = `x+` made optional, and `{m,n}` = m copies plus n-m optional copies) is
harder: when bit p-1 becomes set, every optional position after it must count as passed too,
in the same clock, as far as the run of optional characters goes. Navarro and Raffinot found a
way with one subtraction. Mark the optional positions in mask `A`. For each run of optional
positions, `F` marks the top of the run and `L` the position just below it (both are derived
from `A`, so the board stores only `A`). Then

```
Df = E | F
X  = Df - L
D' = E | (A & (~X ^ Df))
```

The subtraction's borrow runs up through the run of optional bits and stops at the first set
bit, exactly like "fill every optional bit above a set bit, up to the end of its run". It is
the same carry chain an adder uses, which FPGAs have in hardware. Section 79.8 shows how this was
checked, because a trick like this is easy to get slightly wrong.

A 1,024-bit subtraction would be slow. The compiler keeps a rule that makes it unnecessary:
**a run of optional positions plus the position under it never crosses a 64-bit boundary**.
Then the borrow never leaves its 64-bit segment and the hardware does 16 independent 64-bit
subtractions. The formal check proves that, with this rule, segmented subtraction equals the
real automaton; and that without it, it doesn't (79.8).

### Which regexes fit

The compiler (`ids/model/ids_rules.py`) accepts literals, `.`, escapes like `\x07` and `\d`,
classes, `?` `*` `+` `{m}` `{m,}` `{m,n}` on single characters or classes, groups with `|`
inside, top-level `|`, `^`, and the `i` flag. A group with alternatives is **expanded**:
`(cmd|exec)\.(exe|sh)` becomes four plain patterns all reporting the same rule, so a group may
take `?` or `{m}` but not `*` (that would expand forever). Shift-and can do much more
(Glushkov's construction handles any regex with one bit per character), but the masks get
messier; this subset covers the kind of patterns in real rule sets and keeps every piece
checkable.

The meaning is precisely Hyperscan's with its DOTALL flag (`.` matches every byte, newlines
included): a rule matches at every byte where some substring ending there matches. That
choice lets Hyperscan act as an independent judge (79.7).

## 79.4 The pieces

```
RMII pins -> netstack (rmii_rx, unchanged MAC) ---- tap: every received byte
                                                        |
   ids_cap: ring buffer (16 KB) + frame descriptors  <--+   frames to the board's own MAC are
        |                                                   left to the stack (control)
   ids_parse: Ethernet / VLAN / IPv4 / TCP / UDP, flow table, stream offsets
        |   one payload byte per clock
   ids_match: B rows (block RAM) -> ids_step -> hits -> rule table -> alerts
        |
   ids_ctl: rule writes, commit, counters (UDP 9300) | alert FIFO -> datagrams -> netstack TX
```

- **netstack** (guides in `netstack/docs/learn/`) is the board's UDP/IP stack. The IDS needs
  only two things from it: a copy of every byte that arrives (`net_stack` got seven extra
  output ports, `rx_sof ... rx_len`, a "tap" straight from its RMII receiver), and a way to send
  the alert datagrams and control replies.
- **ids_cap** stores each frame in a ring buffer as it arrives, and only after its FCS
  (checksum) is good does it add a descriptor to a queue. A frame with a bad FCS is simply
  forgotten. If the ring is too full for a maximum-size frame when one starts, that frame is
  dropped and counted (`ring_drop`).
- **ids_parse** reads the headers by byte index, checks the IPv4 header checksum and (reading
  the segment a second time) the TCP or UDP checksum, decides whether the payload is to be
  matched, looks up the TCP flow, and then streams the payload bytes to the matcher.
- **ids_match** holds the rule image and runs the step. A hit stops the byte stream for a clock
  per hit while the reporter looks up which rule the matching position belongs to, checks the
  rule's protocol and port, and makes sure each rule is reported once per packet.
- **ids_ctl** handles control datagrams and packs alerts, up to 32 per datagram, into a FIFO
  and out to the collector.

Everything runs on the 50 MHz clock that RMII already needs. 100 Mb/s is 12.5 MB/s, one byte
every 4 clocks; the matcher takes one per clock, so it keeps up with a full wire even with
the per-packet work (header parsing, the checksum pass that reads each segment a second time,
flow state load and store) and a few hits.

## 79.5 Following TCP streams

TCP numbers every byte. Each segment carries the sequence number of its first byte, and the
receiver puts the stream back together. A sensor sees the same segments, but it also sees
retransmits (the same bytes again), reordering, and holes where a segment was lost or went
another way.

The board keeps a **flow table**: 256 entries in 64 sets of 4 ways, the set picked by a hash
of the 4-tuple (source and destination address and port), each entry holding the full 4-tuple as a tag, the sequence number of
the next byte expected, the sequence number of stream offset 0, and the 1,024-bit match state
`D` of that stream (in block RAM: 16 words of 64 bits). Each direction of a connection is its
own stream. When a segment arrives:

- **SYN** starts a stream; its sequence number + 1 is offset 0, and `^` rules may match at
  the start. A data segment for a stream the table doesn't know is picked up mid-stream (the
  sensor may have started late), but `^` can't match there. A SYN that repeats the stream's
  own SYN (same sequence number) changes nothing. A SYN with another sequence number restarts
  the stream; if the stream was still open, that is reported as a gap alert at offset 0.
- The bytes the stream already had (a **retransmit**, or the overlapping part of a segment)
  are skipped: the first copy wins. They are counted as `trimmed`.
- A segment that starts after the next byte expected leaves a **hole**. The sensor can't know
  what was in it, so the match state is reset and a "gap" alert says where it happened.
- **FIN** or **RST** only marks the entry closed: its state stays until a new SYN or another
  flow needs the way. A new flow takes a free way, else the least recently used one, closed
  ways first; taking an open one is counted as `evict`.
- A packet whose IPv4 header checksum or TCP/UDP checksum is wrong (UDP checksum 0 means
  "none") is counted as `malformed` and ignored, as the receiving host ignores it.

Then the payload is matched starting from the stored `D`, and `D` is stored back. A pattern
cut in two by segment boundaries therefore matches exactly as if the stream were one piece,
which `demo_split` in the tests checks byte by byte.

Those last three rules are about **evasion**. An attacker who controls one end of a
connection can send extra packets that the sensor sees but the receiver throws away, so the
sensor's idea of the stream differs from the receiver's (Ptacek and Newsham, *Insertion,
Evasion, and Denial of Service*, 1998). The first version of this design missed a pattern
split in two with one such packet between the halves: a RST with a wrong sequence number (the
receiver ignores it, the sensor forgot the stream), a forged SYN (the sensor moved its
sequence numbers and then trimmed the real data as "already seen"), or a copy of the first
half with garbage data and a bad checksum (the receiver drops it, the sensor scanned it and
trimmed the real half). `test_evasion` sends each of these; now the pattern is found, or for
the forged SYN a gap alert says the sensor lost its place.

This is still a simplified version of what Suricata does, and these limits remain:

- **Out of order**: a segment that arrives before the one in front of it makes a hole (gap
  alert, state reset), and the late segment is then trimmed as already seen: its bytes are
  never matched. A full sensor would buffer and reorder.
- **Overlaps** with different data: the first copy wins. Receivers differ on this (by OS, and
  by whether the first copy was still in the out-of-order queue).
- **Packets the host drops for other reasons**: a TTL too small to reach the host, a data
  segment without the ACK flag, an ACK or sequence number outside the window, an old PAWS
  timestamp. The sensor accepts them, so they can still be used to insert data.
- **IP fragments** are not reassembled: each is counted (`frag`), and the first fragment of a
  TCP or UDP packet raises a "frag" alert (kind 2, its ports if it carries them), so a
  fragmented attack is at least visible.
- **IPv6**, double VLAN tags and other EtherTypes are not inspected (`skipped`).
- **Many flows**: more than 4 open streams in one set push the least recently used one out,
  and a pushed-out stream restarts mid-stream (a pattern across that point is missed;
  `evict` counts it). With the traffic generator, 20 connections at once never evicted
  (direct mapping, the first version, evicted 16 times), 60 evicted twice (79), and beyond
  ~120 connections (240 directions in 256 entries) evictions are common either way.
- The set hash has no secret key, so someone who knows the design can make flows collide;
  the control port (UDP 9300) has no authentication, so anyone who can reach it can load
  rules. Both are good reasons to keep the board on a private cable.

## 79.6 Loading rules while it runs

The PC tool `ids/host/ids_load.py` compiles a rule file into a byte image: the 256 `B` rows,
the five masks `I IA R A M`, a "posmap" byte per position (which rule slot it belongs to), and
the rule table (id, protocol, port). It sends the image to UDP port 9300 in `W` (write)
datagrams. Every region of the image is **double banked**: writes go to the shadow bank, which
the matcher doesn't use. A `C` (commit) datagram then swaps the banks at a frame boundary,
clears every flow (old match states mean nothing under new rules), and tells the board where
to send alerts from now on.

A commit carries a **generation** number, which must be the current one plus one. Commands go
over UDP, which can lose or duplicate datagrams; the tool retries until it gets an answer. A
repeated commit with the current generation is only answered, so a retry can't swap the banks
back. Load from one PC at a time: a write that arrives after a commit was asked for but before
the swap lands in the rule set being committed. Before the swap the board waits until the alert FIFO is empty, so every alert is sent to
the collector of the rule set that produced it. The formal proof of `ids_ctl` checks the
datagram framing and that a reply or an alert is never mixed up while the stack waits.

```
python3 ids/host/ids_load.py ids/rules/demo.rules          # compile, write, commit (board 192.168.7.10)
python3 ids/host/ids_alerts.py ids/rules/demo.rules        # print alerts as they come (UDP 9301)
python3 ids/host/ids_load.py --stats                       # the 16 counters
```

## 79.7 How it's tested

The model `ids/model/ids_model.py` is the specification: given the frames on the wire it
produces the exact alerts, replies and counters. The RTL must match it alert for alert, in
order. The model itself is checked first, against two matchers it shares no code with:

- `make model`: 1,000 random regexes in the subset against Python's `re` (by brute force over
  every substring), and 150 random rule sets against **Hyperscan**, Intel's production regex
  engine, at every match end.
- `make test`: the engine (`ids_engine`, without the stack) in Verilator against the model:
  the split-pattern demo, random traffic with retransmits, reordering, losses, overlaps,
  VLAN tags, fragments, ARP and IPv6 noise, malformed headers; the evasion packets above
  (RST, FIN, forged and repeated SYN, bad TCP and IP checksums, fragments, UDP without a
  checksum); a 4-entry table with its LRU and closed-way order; 60 connections in a 64-entry
  table; frames with random header bytes changed (half with their checksums fixed again); a
  4-entry flow table full of collisions; a commit in the middle of traffic; bad control datagrams; a slow stack
  (backpressure); an alert flood that overflows the FIFO; a 256-position build; a ring so
  small it overflows.
- `make oracle`: the RTL against **Hyperscan** fed with streams put back together by an
  independent reassembler, and against **Suricata 7**, the real open-source IDS, reading the
  same pcap with the rules translated into its own format. Both agree on every alert (104,
  173, 95 and 238 alerts on four Hyperscan seeds; 59 rule/flow pairs with Suricata).
- `make board`: the whole board top on its RMII pins in simulation, with a Python "PC" on the
  wire: load rules over UDP, send traffic, collect alerts. The line-rate test sends 400
  back-to-back frames (200 full-size, 200 minimum-size) and checks that none is dropped, every
  byte is scanned and every copy alerts.
- `make tap` (as root): the real PC tools on Linux's network stack, talking through a TAP
  device to the board simulation, with `tcpreplay` playing a pcap onto the wire.

A test that only compares the RTL to a model written by the same person can share the same
misunderstanding. That's why two outside judges matter. Hyperscan caught one such mistake
while the model was being written: `^` had been applied to the whole alternation instead of
each alternative.

## 79.8 Formal proofs

`make formal` runs three SymbiYosys checks.

- **The step** (`formal/step`): for any state `D`, any byte, any masks that obey the layout
  rule, one step of `ids_step` (segmented subtraction) equals one step of a plain reference
  NFA written the obvious way: a loop that sets every optional bit reachable through optional
  bits. Proved for 64 positions in 16-bit segments, 128 in 32-bit and 64 in one segment. The
  `broken` task drops the layout rule and the tool finds a counterexample: the rule is needed.
  Two hand-made bugs (forgetting `F`, subtracting 1 instead of `L`) fail the proof.
- **The capture ring** (`formal/cap`, k-induction): no write ever lands on a frame the parser
  is reading, and the queued descriptors tile the ring's used bytes exactly.
- **The control block** (`formal/ctl`, k-induction): every reply and alert datagram has the
  right length and beat count, the bytes a waiting stack sees never change, and alerts leave
  in the order they came in. A cover shows a full one-record alert datagram is reachable.

Formal found two real bugs here that no simulation had hit: the header's "alerts lost" count
and the counter snapshot could change while the stack was holding a datagram half sent.

## 79.9 Numbers

| | |
|---|---|
| rules | 256 slots, 1,024 positions in total (a 20-character rule takes about 20) |
| throughput | 1 payload byte per clock at 50 MHz = 400 Mb/s; the wire brings 100 Mb/s |
| flows | 256 streams (64 sets x 4 ways, LRU) with full 1,024-bit state each |
| alerts | 24 bytes each, up to 32 per datagram |
| capture | 16 KB ring: about ten full-size frames of slack |

The open-source estimate (`make est`, Yosys 0.60 + depth.py, docs/learn/31; an estimate, not
Vivado) for the whole board top, netstack included: about 18.8k LUTs, 16k flip-flops (5,120 of
them the five position masks the step reads every clock), 34 RAMB36 + 6 RAMB18 and 832 carry
blocks (the 64-bit subtractions). The worst path is estimated at 15.6 ns against the 20 ns of
50 MHz: the flow table's tag read into the parser's compare. The step itself, a 64-bit
subtraction and a few gates per bit, is 13.6 ns. After the review's parser changes the
estimate is about 19.5k LUTs and 37 RAMB36 + 1 RAMB18; the parser's worst path dropped to
12.4 ns (the hit way's flags and the SYN check are registered one clock before they're used),
so the matcher's step (13.6 ns) is the estimated worst path.

Vivado 2023.2 on the reviewed RTL (commit 8170571) met 50 MHz with WNS +3.197 ns and WHS +0.034
ns, no critical warnings: 15,402 LUTs (582 of them LUT RAM: the mask image), 16,355
flip-flops, 37 RAMB36 + 2 RAMB18 and no DSPs. The worst slack is the RMII input pin, set by
the I/O constraint; the worst internal path (+3.645 ns) loads the alert collector address in
ids_ctl. Before the review (554b727) it was 15,045 LUTs and the matcher's hit vector, a
32-level carry chain, at +2.832 ns; the parser's changes cost 327 LUTs and half a block RAM.
The estimate was close on everything except LUTs (19.5k est against 15.4k).

Nothing here limits the rule count but the masks: 2,048 positions would double the step's
flip-flops and LUTs and the B-row RAMs, and still run at one byte per clock.

## 79.10 On the board

PC steps: `/mnt/project-files/ids/pc-steps.md` in the project files. In short: build with
`ids/scripts/build.tcl` in Vivado, program the board, connect it to the PC with a cable, give
the PC 192.168.7.1, then load rules, start the collector, and play `make pcap`'s
`build/demo.pcap` onto the cable (`tcpreplay` on Linux, scapy's `sendp` on Windows). The LEDs show frames sniffed, datagrams sent, rules
loaded, an alert, and alerts lost; the display shows the alert count (switches pick other
counters).

## 79.11 Things to try

- Load a rule set that is too big (more than 1,024 positions): the compiler refuses it and
  says by how much.
- Cut a pattern across three segments with `ids_traffic.py` and watch it still match; then drop
  the middle segment and see the gap alert instead.
- Write a pattern with `{2,40}` and look at how the compiler lays it out so the run doesn't
  cross a 64-bit boundary.
- Make the flow table smaller (`FB`) and count evictions with the same traffic.
- Read Navarro and Raffinot, *Flexible Pattern Matching in Strings* (2002), chapter 4, and add
  `*` on groups with Glushkov's construction.
