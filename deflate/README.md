# deflate: a gzip compressor in RTL, over Ethernet

A PC sends a file to the Nexys A7 over its 100 Mbit/s Ethernet port and gets back a standard
`.gz` file that gunzip, 7-Zip or any unzip tool opens. The compressor is DEFLATE (RFC 1951) in
gzip framing (RFC 1952), all in RTL: an LZ77 match finder with hash chains, Huffman coding that
picks per block between stored, fixed and dynamic codes (building the dynamic codes in hardware),
CRC-32. No CPU and no firmware. The pure-RTL UDP/IP stack in [`netstack/`](../netstack) carries
the file. The beginner's guide is [docs/learn/65-gzip-compressor.md](../docs/learn/65-gzip-compressor.md).

```
python3 deflate/host/gz_send.py notes.txt          # -> notes.txt.gz
gunzip notes.txt.gz
```

**Status: simulation only.** Every `.gz` the RTL makes is byte for byte the one
[`model/dfl_model.py`](model/dfl_model.py) makes, and stock gunzip gives the file back. In the
whole-board simulation, Linux itself (through a TAP device) pings the board and the unchanged
host tool compresses files over a real UDP socket. Vivado and a real board are still to do
(testplan DFL-08). Sizes and timing so far are open-source **estimates** (guide 31), not Vivado.

## What it does

| | |
|---|---|
| match finder | greedy LZ77, 32 KiB history (matches up to 32,256 bytes back, 3-258 long), hash of 3 bytes into a 32K-entry head table + chain links, up to 16 candidates a position, 4 bytes compared a clock |
| blocks | up to 8192 symbols or 16 KiB of input; each sent stored, with the fixed code or with dynamic codes, whichever is smallest by exact bit count |
| dynamic codes | counted while matching; merge sort, Moffat-Katajainen code lengths, limited to 15 bits (7 for the code-length code), canonical codes, run-length coded tree, all in RTL |
| ratio | 22.6% of the input on the model's test set, against 21.6% for `gzip -6` (text and source: 27-44%; noise: stored, +0.6%) |
| speed | ~6.4-8.4 clocks a byte on text and source, ~8.5 on noise (corpus test, `dv/build/corpus/speed.txt`), plus 32,768 clocks per file to clear the hash table; at the board's 50 MHz that's ~6-8 MB/s for the compressor (the network protocol's own rate isn't measured on a board yet) |
| protocol | UDP port 5005, stop-and-wait driven by the PC, lost datagrams either way fixed by resending (see `rtl/dfl_udp.sv`) |
| board | IP 192.168.7.10 (or .SW[7:0]), answers ping; LEDs and 7-segment as in `board/nexys_a7_gzip_top.sv` |
| size | first Vivado build: 23,629 LUTs, 19,324 FFs, 53.5 BRAM tiles, timing met at 50 MHz (WNS +0.204 ns), because two arrays (`K` in `dfl_hufb`, `rle` in `dfl_block`) became flip-flops; now fixed (`rtl/dfl_lram.sv`, one LUT-RAM copy per reader), rebuild pending. Open-source estimate after the fix: ~8.2k LUTs of logic + ~670 RAM64M, ~4.2k FFs, 51 RAMB36 + 5 RAMB18, 2 DSP; worst path ~17 ns estimated against 20 ns. Guide 65.9 explains why the estimate missed it |

## Files

| file | what |
|---|---|
| `rtl/dfl_lz77.sv` | the match finder: history, look-ahead copy, hash ring, head and chain tables (block RAM), candidates and compares |
| `rtl/dfl_ram4.sv` | a byte RAM read 4 bytes a clock from any address (4 banks), for the compares |
| `rtl/dfl_block.sv` | blocks: symbol buffer, counts, trees, run-length coding, bit costs, canonical codes, sending; the gzip header and trailer |
| `rtl/dfl_hufb.sv` | Huffman code lengths from counts (sort, Moffat-Katajainen, length limit) |
| `rtl/dfl_bits.sv` | bit packer (LSB first, bytes out) |
| `rtl/dfl_gzip.sv` | the compressor: lz77 + block + CRC-32 |
| `rtl/dfl_udp.sv` | the UDP service: request parsing, input FIFO, output ring, replies, resends |
| `rtl/dfl_pkg.sv`, `dfl_ram.sv`, `dfl_fifo.sv` | DEFLATE tables as functions, RAMs, a FIFO |
| `board/nexys_a7_gzip_top.sv` | Nexys A7 top: netstack's clocking and PHY reset, the stack, the service |
| `constraints/nexys_a7_gzip.xdc`, `scripts/build.tcl` | pins and RMII timing (netstack's); Vivado batch build (not run yet) |
| `model/dfl_model.py` | the bit-exact model (the spec) |
| `host/gz_send.py` | the PC tool (standard library only) |
| `dv/test_deflate.py` | block tests (Verilator, `dv/tb/dfl_gzip_tb.sv`) |
| `dv/test_board.py` | the whole board (`dv/tb/gzip_board_tb.sv` + `dv/tb/net_dpi.c`): a Python PC (`dv/simpc.py`) or Linux over a TAP device |

The Makefile's comment lists the targets (`model`, `test`,
`board`, `tap`, `cov`, `lint`, `est`).

## On the board (not done yet)

`scripts/build.tcl` (Vivado batch, `constraints/nexys_a7_gzip.xdc`: netstack's pins and RMII
timing) is written but has never been run. Connect the board's Ethernet port to a PC, give the PC
192.168.7.1/24, check `ping 192.168.7.10`, then run `gz_send.py`.
