# Verification status, netstack

Measured with `make -C netstack/dv cov` (Verilator 5.020, cocotb 1.9.2), about 3 minutes in
the cloud. It runs all three suites (`net`, `stack`, `board`) with Verilator line, branch and
toggle coverage, then scores the merged result against `coverage_waivers.txt`, and the
functional bins against `fcov.py`. The scripts are the SoC's (`dv/scripts/cov_report.py`,
`dv/scripts/func_report.py --model`).

"Before" is the 22 tests as they were when the stack was merged (PR #14), measured the same way
with no waivers.

## Code coverage (`netstack/rtl/` and `netstack/board/`)

| | before | after |
|---|---:|---:|
| line | 93/113 (82.3%) | 109/109 (100%) |
| branch | 198/200 (99.0%) | 200/200 (100%) |
| toggle | 3614/5241 (69.0%) | 4563/4563 (100%) |

664 toggle points and 4 lines are waived, each with its reason in `coverage_waivers.txt`:

- **Unreachable code**: the four state machines' `default` arms.
- **Bits that can't hold a value by design**: the group (multicast) bit of our own MAC, of
  anything the ARP cache learns, and of a sender's MAC (`net_rx` drops a frame from a group
  source MAC, added after the AI review found the stack answered one); the constant parts of the board's address (02:4a:46:50:00
  and 192.168.7, only the last octet comes from the switches).
- **Structurally constant bits**: the echo app's source port (its PORT parameter), header
  offsets that take two constant values, IP lengths below 2048, the ARP try count (3 tries),
  zero-extended byte counters, the ARP descriptor's unused length, tied-off pins and LEDs.
- **Long counters**: the 16-bit statistics above bit 3 (the tests send hundreds of frames,
  not tens of thousands), and the ports that only pass a counter on (`stats` in `net_stack`,
  `net_echo` and the board top), whose source registers count.

## Functional coverage

58 bins in `fcov.py`, sampled from the RTL every clock by a monitor (not declared by the tests,
so a bin closes only when the hardware did it). All 58 are hit.

| group | what's in it | after |
|---|---|---:|
| rx | each frame verdict (good, bad FCS, a false carrier that drops in the preamble, a jabber frame past the 2047-byte counter), each kind accepted, ARP broadcast / unicast, each reason a good frame is dropped (not for us, both slots full, ARP descriptor busy), both slots used, both pending | 16/16 |
| eng | all 15 FSM transitions, each job, the scheduler's picks (ARP first, oldest first, a newer ping overtaking a UDP datagram held while the app waits to send), the app's paths (send, broadcast, ARP tries 1..3, give up, yield to a waiting frame, a stalled and an over-long payload, an ARP reply learned in the same IDLE the timer runs out), a frame waiting for the transmitter, a stalled delivery, the UDP checksum sent as FFFF, the ARP cache (new, refresh, replace, reject) | 42/42 |

## New tests

| test | what it closes |
|---|---|
| `test_net.py::test_phy_errors` | carrier that ends inside the preamble (1, 3, 7 bytes), and a 2100-byte frame (the byte counter saturates, the frame counts as bad); the next ping is answered both times |
| `test_net.py::test_identity` | the board with every bit of its MAC and IP flipped, eight peers whose MAC / IP / ports are complement pairs, through the four ARP cache entries twice and both receive slots |
| `test_net.py::test_drops_bad_fields` | one header field at a time set to a value the stack must refuse (EtherType, ARP hardware type / lengths / operation, IP version / IHL / total length / flags / fragment offset, UDP length) |
| `test_stack.py::test_ping_overtakes_held_udp` | a ping arriving behind a UDP datagram, while the app waits for ARP to send: the ping is answered first, the datagram delivered after the app's own goes out |
| `test_stack.py::test_arp_reply_beats_timeout` | the ARP timer runs out while the engine copies a long ping, and the host's reply has arrived: it is learned first, no third request |
| `test_stack.py::test_give_up_many` | fifteen datagrams to a host that never answers (udp_drop 1..15, 45 requests), then a ping is still answered |
| `test_board.py::test_board_display` | the 7-segment display read off its pins: every counter pair, every hex glyph, every address switch both ways (the board top got a `SCAN_LOG2` parameter so the test can scan fast; the default is the old 2^16) |
