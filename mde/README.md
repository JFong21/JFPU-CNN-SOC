# mde: a market data engine in hardware

A MoldUDP64 / ITCH 5.0-style exchange feed (synthetic data only) in over Ethernet, order books
for up to 8 stocks in RTL, top-of-book updates out by UDP multicast, wire-to-wire latency in
clocks. No CPU; it runs on the `netstack/` UDP/IP stack. Learning guide:
[docs/learn/69-market-data-engine.md](../docs/learn/69-market-data-engine.md).

| | |
|---|---|
| `model/md_model.py` | the specification and reference model, plus a simulated exchange |
| `rtl/` | `md_rx` (parser, sequencing), `md_book` (order table, ladders, bitmaps), `md_engine` |
| `board/`, `constraints/`, `scripts/build.tcl` | Nexys A7 top and the Vivado build |
| `dv/` | block tests (`test_mde.py`) and whole-board tests (`test_board.py`) against the model, the PC tools over a TAP device (`test_tap.py`) |
| `formal/` | md_rx k-induction, md_book BMC |
| `host/` | `md_feed.py` (exchange + re-request server), `md_watch.py` (prints updates) |

Run: `make -C mde model | test | board | formal | cov | lint`, and `sudo make -C mde tap` for
the PC tools on Linux's network stack (see the Makefile header).

Vivado 2023.2 (commit 55cdc70): 50 MHz met, WNS +1.885 ns, WHS +0.015 ns, no critical warnings;
7,681 LUTs, 9,425 flip-flops, 32.5 block RAMs, 12 DSPs. Idle wire-to-wire latency in simulation
522-630 clocks (10.4-12.6 us). Not yet run on the board.
