# Verification status, video_eth (Ethernet MAC, frame RAM, UDP video)

`rtl/video_eth.sv` (bus registers, `eth_rx`, `eth_tx`, `tdp_ram2`) at block level:

    make -C dv VCOV=1 video_eth video_eth_50     # both clock configurations, ~5 min
    make -C dv cov-report                         # or cov_report.py on just these two .dat files
    python3 dv/scripts/mutate.py --only eth_...   # the Ethernet mutants

| | |
|---|---:|
| line | 40/40 (100%) |
| branch | 122/122 (100%) |
| toggle | 1541/1541 (100%) |
| functional (`eth` group in `dv/tb/fcov.py`) | 118/118 |
| FSM transitions (both MACs, every legal one, no illegal ones seen) | 19/19 |
| mutants (`eth_*` in `dv/scripts/mutate.py`) | 23/23 caught |

One waiver: `eth_tx`'s `default` arm (its 3-bit state only ever holds the 6 enum values).

## How it is driven

`dv/tb/video_eth_tb.sv` wraps video_eth with

- **a PHY model**: the test fills a byte buffer and toggles `phy_go`; the model sends the
  same dibits the Python driver did (preamble, SFD, bytes, CRS_DV toggling over the last
  12 dibits as the LAN8720 does, then idle), `phy_reps` times back to back. A whole
  57600-byte frame is one await, so a frame takes 0.6 s of wall time instead of 30 s;
  that is what makes 65537-frame counter wraps and 70 KB datagrams affordable.
  When the model is idle the test's own pins go through, so `send()` still drives the
  pins itself for `test_det_soc` (whole SoC, no model).
- **both clocks**, generated in SV (`--timing`). `video_eth` is the 100 MHz bus build with
  aligned edges; `video_eth_50` is the 50 MHz build (`build.tcl -clk_mhz 50`) with eth_clk's
  edges 3 ns after clk's, and it also loads the frame RAM from a file (the INIT branch).
  All 25 tests run in both.
- **FSM transition counters** for `eth_rx.st` and `eth_tx.st` (Verilator 5.020 has no
  FSM coverage); `test_fsm_transitions` runs last and turns them into bins, failing on any
  transition that isn't legal.

## Use cases covered

Runts and tiny frames, frames over 2 KB and over 4 KB, a 57600-pixel single datagram,
a datagram over 64 KB (UDP length 0xFFFF, junk after it), bad FCS on video and on other
frames, a bad packet then resent, preambles of 2, 32 and 250 dibits, false carrier and a
preamble that dies, CRS_DV toggling at the end, the minimum gap between frames (5 idle
dibits; Ethernet gives 48), padding (1-9 pixel packets), offsets straddling the frame end,
past it and near 2^32, frame ids 0 and 0xFFFF, a new id mid-frame, the same id after a
frame completed, overlapping packets (count sticks until the next id), a UDP length under 16 mid-frame, truncated
datagrams, every header check on its own (EtherType, IHL, MF, fragment offset in both
bytes, protocol, port, magic) and DF allowed, ARP / mDNS / IPv6 / NetBIOS in the middle of
a frame, the sender address registers with every bit 0 and 1, RX RAM held and released
mid-frame, STATUS cleared in the very cycle a frame sets it (set wins, both bits), resets
in every RX state (PRE, DATA, DRAIN) and every TX state (FETCH, PRE, BODY, FCS, GAP), TX
lengths 0 / 59 / 60 / 61 / 2047, TX_LEN written while busy, TX during RX, loopback, every
register, the holes between windows, byte lanes, and both COUNT halves wrapping.

## Bugs fixed here

On top of the coverage thread's three (padding counted as pixels, offset wrap, the byte
count wrapping past 4 KB) and the design review's two (a completed frame id never closed;
the reply address taken from whatever sat in the RX RAM):

1. **A datagram over 4 KB could never complete.** The pixel count and the
   "whole datagram arrived" check used the 12-bit byte count, which stops at 4095, so a
   jumbo video packet was dropped. Pixels are now counted as they are written, and a
   16-bit payload counter (saturating) checks the datagram arrived whole.
2. **Pixels past the frame end were counted.** A packet straddling FRAME_BYTES (or at a
   bogus offset) added its whole UDP length, so a frame could complete with a hole in it.
   Now only bytes written to the frame RAM count.
3. **Overlapping packets could complete a frame by wrapping the count.** After a resend the
   count ran past FRAME_BYTES and kept growing; at 17 bits it could wrap back onto exactly
   FRAME_BYTES. It now sticks at FRAME_BYTES + 1 until the next id.
4. **IP options and fragments were taken as video.** With IHL > 5 every later field is at
   the wrong offset; an IP fragment's first part carries the UDP header but not all the
   pixels. Both are now ordinary frames (DF is allowed).
5. **The holes between the register windows read back registers** (0x40000-0x7FFFF and
   0xE0000-0xFFFFF aliased STATUS etc.). They read 0 now.

Also: the FCS no longer reaches the frame RAM at all. Pixels go through a 4-byte delay line,
so a byte is only written once 4 more have arrived (it can't be FCS), instead of relying
on the next packet overwriting it.

## Limits, by design

- The receiver needs one preamble dibit before the SFD's last one (IDLE takes the first
  dibit of CRS_DV). Every PHY sends 00s or 01s first.
- Packets of one frame must arrive once each and in id order; a resend or interleaved ids
  lose that frame (the next id starts over). Fine on a direct cable.
