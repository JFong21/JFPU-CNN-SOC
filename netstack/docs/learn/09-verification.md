# 09 How it's verified

Two independent kinds of evidence: **simulation against an independent implementation**
(scapy), and **formal proofs** (SymbiYosys). They catch different things.

## Simulation: cocotb + scapy

```
make -C netstack/dv          # all three suites, about 2 minutes
make -C netstack/dv net TESTCASE=test_ping_sizes SEED=7
make -C netstack/dv net TRACE=1 TESTCASE=test_burst    # log the engine's state changes
make -C netstack/dv WAVES=1 net                        # FST waveform in sim_build/net/
```

The testbench (`dv/netbfm.py`) has two models of the PHY:

* **PhyDriver** turns a frame into dibits on CRS_DV/RXD the way the LAN8720 does: optional
  `00` lead-in, preamble, SFD, the frame, CRS_DV toggling over the last dibits if asked.
* **PhyMonitor** collects what the DUT drives on TX_EN/TXD and checks every frame: preamble
  and SFD exact, whole bytes, at least 60 bytes before the FCS, FCS right (Python's
  `zlib.crc32`), and at least 48 idle clocks between frames.

Every request is built with **scapy**, and every reply is compared **byte for byte** with the
reply scapy builds. Scapy fills in its own checksums and lengths, so if the bytes match, the
stack's FCS, IP checksum, ICMP/UDP checksum, lengths and every header field are right. That's
much stronger than checking a few fields: one wrong bit anywhere fails the test, and the
reference was written by other people from the RFCs.

| suite | toplevel | tests |
|---|---|---|
| `test_net.py` | `net_echo` (stack + echo app) | ARP (broadcast, unicast, other hosts, not-for-us, malformed); ping with 0..1472 data bytes; UDP echo 1..1472 bytes with and without checksum; a UDP checksum that computes to 0 (sent as FFFF); ARP resolution when the board doesn't know the sender; an ARP request still answered while both receive buffers hold UDP; ARP replies to other hosts or from unusable addresses (IP 0.0.0.0, broadcast, multicast, the board's own; MAC broadcast, multicast, zero, the board's own) never enter the cache; ARP timeout (3 tries, drop, recover); 17 kinds of frame that must be ignored, each followed by a good ping; UDP to a port with no echo; PHY variants (lead-in, short preamble, CRS_DV toggling); line rate with equal-size replies (nothing dropped); bursts with mixed sizes (drops counted, replies in order except that ARP replies may overtake); random mixed traffic from 6 hosts against a Python model of the ARP cache; false carrier and a jabber frame; one bad header field at a time (and a group source or ARP sender MAC); the board with every address bit flipped and eight complement-pair peers through the cache and both slots |
| `test_stack.py` | `net_stack`, app streams driven directly | send to broadcast; ARP then cached; a payload over 1472 bytes is cut; a slow app (tready random) gets every datagram whole and the stream obeys AXI-Stream; sending while receiving; an app that sends nonstop can't starve ping and ARP; a ping overtaking a UDP datagram held while the app waits for ARP; an ARP reply learned before a timed-out request repeats; fifteen give-ups in a row |
| `test_board.py` | the Nexys A7 top, Xilinx primitives stubbed | MMCM clock, PHY reset pulse, ping and echo through the pins, LEDs, display counter selection, address switches; the 7-segment display read off its pins (every counter pair, every glyph) |

How much of the RTL those tests reach is measured, not guessed: `make -C netstack/dv cov`
reruns all three with Verilator's line, branch and toggle coverage, and a monitor in
`dv/fcov.py` samples 58 functional bins from the RTL every clock (every FSM transition, each
scheduler decision, each drop reason, the ARP cache's new / refresh / replace / reject...).
Both reach 100%; what is waived, and why, is in `dv/coverage_waivers.txt` and
[dv/COVERAGE.md](../../dv/COVERAGE.md). A coverage hole is a question: "is this reachable, and
if so, which test should reach it?" Here the holes found a scheduler path (a ping overtaking a
held datagram) and a timer race (an ARP reply waiting when the timer runs out) that no test
had driven.

## Formal: SymbiYosys

```
formal/setup.sh                    # once, from the repo root: Yosys + slang, sby, Yices (docs/learn/15-formal.md)
make -C netstack/formal            # the proofs, ~2 minutes
make -C netstack/formal slow       # deep bounded checks and the loopback, ~30 minutes
python3 netstack/formal/mutate.py  # 17 injected bugs, each must be caught
```

A simulation checks the cases you thought of. A formal tool checks **all** of them: it turns
the RTL and the properties into logic equations and asks a SAT/SMT solver whether any input
sequence can break a property. "Prove" tasks use **k-induction**: if the properties hold in k
consecutive cycles from *any* state, they hold in the next one too, so they hold forever. That
usually needs **helper** assertions (`h_*` in the harnesses) that pin down how the internal
state relates to the model, or the solver will start from a nonsense state and complain.

| harness | proves (for any number of cycles unless noted) |
|---|---|
| `crc` | the CRC residue: from **any** register value, appending its complement LSB first ends at `DEBB20E3`. All 2^32 values at once. Plus the published check value of `"123456789"` |
| `csum` | the end-around-carry adder always equals the plain wide sum folded at the end, and is 0 only for all-zero input (so `== FFFF` is the right receive check) |
| `rmii` (free inputs) | TX: TX_EN only after a start, exactly 4 x (8 + max(len, MIN_LEN) + 4) clocks (proven with MIN_LEN = 4 to keep it fast; the logic doesn't depend on the value, and the simulations use 60), 31 x `01` then `11`, at least 48 idle clocks before the next. RX: bytes numbered 0, 1, 2 ... from each SFD, `bv`/`eof` only inside a frame, the reported length is the byte count |
| `rmii` loopback (bounded, from reset through a whole frame) | TX wired to RX, a frame of up to 4 **symbolic** bytes (any values): RX reports a good FCS, the right length, and every byte it delivers is the byte that was sent (0 for padding). The CRC end to end |
| `engine` | `tx_start` only when rmii_tx is idle; no write into the TX half being sent; a slot released only while it holds a frame, by the job that took it; the ARP descriptor released only when it was pending and taken; the app stream holds still while waiting for tready; a delivered datagram has exactly `len` bytes, and each is the right RX buffer byte; tx lengths |
| `netrx` | the receive buffer bookkeeping: bytes are written only into a free slot, a frame is accepted only into the free slot it was written to, `older` always names a pending slot, ARP never takes a slot (it has its own descriptor), and a pending ARP packet is never overwritten before the engine takes it |
| `echo` | the echo is the datagram byte for byte (one byte, picked anywhere by the solver, is followed through), back to the sender's IP and port, with the right length; s_* holds still while waiting |

**Mutation testing** checks the checkers: `mutate.py` copies the RTL, makes one small edit
that introduces a realistic bug (polynomial off by one bit, carry not folded, SFD a byte early,
gap one byte short, no padding, TX started while busy, halves not swapped, `tlast` a byte late,
slot released too early, wrong RX byte, echo without its first byte, ...), and runs the bounded
check that should catch it. A mutant that survives means a property has a blind spot.

**What formal doesn't cover here:** that the parser accepts exactly the right frames (the
simulations do that against scapy), liveness (that the engine always makes progress; the
burst and random tests exercise it), and the real PHY's analog timing (Vivado's timing report
against the XDC does that).

The formal method itself, induction, helpers and the tool setup are explained step by step in
the SoC's `docs/learn/15-formal.md`.
