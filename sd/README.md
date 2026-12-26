# sd: a microSD card controller (SPI mode) and xv6 on the card

`rtl/sd_spi.sv` talks to a microSD card in SPI mode: one command at a time with the CRC7 added in
hardware, the response (R1, R2, R3/R7), and one block of up to 512 bytes through its buffer with
CRC16 both ways and the card's busy waited out. Software decides everything else (start-up,
retries). With `SD=1` the small (BIG=0) SoC has it in slot 9 (`0x1900_0000`), and xv6 uses the
card as its disk (`os/xv6/kernel/sd.c`). The beginner's guide is
[docs/learn/44-microsd-storage.md](../docs/learn/44-microsd-storage.md).

**Status: simulation only.** Not built in Vivado and not tried with a real card (testplan SD-10).

## Files

| file | what |
|---|---|
| `rtl/sd_pkg.sv` | register offsets, STATUS bits, CRC7/CRC16 byte functions |
| `rtl/sd_spi.sv` | the controller: registers, byte transceiver (mode 0), 18-state command sequencer, 128x32 buffer |
| `model/sd_card.sv` | card model written from the SD Physical Layer Simplified Spec ch. 7 (simulation only): start-up, CSD/CID, CRC checks, random NCR, busy, fault injection, power cut, a referee that counts host protocol violations |
| `model/sd_img.c` | the model's blocks in a file (DPI), written through on every programmed block |
| `dv/test_sd.py`, `dv/tb/sd_tb.sv` | 24 block tests, controller + model |
| `dv/coverage_waivers.txt` | the coverage points the tests can't reach, and why |
| `../formal/sd/` | k-induction proof of the wire protocol; mutants in `../formal/mutate.py` |
| `../study/timing/sd/run_sd.sh` | open-source size/timing estimate |
| `../os/xv6/kernel/sd.c`, `../os/xv6/mksdimg.py`, `../os/xv6/fsck.py` | xv6 driver, card image with an MBR, host file system checker |
| `../scripts/xv6_sd_sim.py` | the persistence and power-cut demos |
| `../constraints/nexys_a7_sd.xdc` | the Nexys A7 slot's pins |

## Registers

| offset | name | bits |
|---|---|---|
| 0x000 | ID | `0x53445031` ("SDP1") |
| 0x004 | CTRL | 0 power (off: pins low, slot unpowered), 1 irq enable, 2 abort (finishes the byte on the wire first) |
| 0x008 | CLKDIV | SCK = clk / (2 x (div + 1)); 0 counts as 1; reset 124 (400 kHz at 100 MHz), 1 = 25 MHz |
| 0x00C | ARG | command argument (latched when CMD is written) |
| 0x010 | CMD | 5:0 index, 7:6 response type (R1, R1b, R2, R3/R7), 9:8 data (none, read, write), 10 INIT (80 clocks with CS high, no command) |
| 0x014 | STATUS | 0 BUSY, 1 DONE (write 1 to clear), 2 ERR; 8 response timeout, 9 data token timeout, 10 read CRC, 11 error token, 12 write CRC rejected, 13 write error, 14 busy timeout, 15 R1 error on a data command, 16 no card, 17 aborted; 24 card detect, 25 power |
| 0x018 | RESP0 | R1 (and R2's second byte in 15:8) |
| 0x01C | RESP1 | the 4 bytes after R1 (R3/R7), the first in 31:24 |
| 0x020 | DLEN | 9:0 block length in bytes (CSD/CID: 16), 0 = 512 |
| 0x024 | TIMEOUT | data token / busy timeout in units of 1024 clocks (reset ~0.5 s, the spec's longest write busy; the xv6 driver doubles it) |
| 0x028 | TOKEN | last data token or data response |
| 0x02C | CRC | the last read block: 31:16 CRC16 computed here, 15:0 the card's |
| 0x800 | BUF | the block, 128 words, little-endian bytes; owned by the controller while BUSY |

`irq = CTRL.ie && STATUS.done`.

## Running

```
make -C sd test            # block tests (~30 s)
make -C sd cov cov-report  # line/branch/toggle coverage (100% with waivers)
make -C sd lint
make -C formal sd          # the k-induction proof and the cover
make xv6-sd-test           # xv6 boots from a card image three times: files persist, faults retried
make xv6-sd-cut-test       # power cuts mid-write, recovered by xv6's log (CUTS=all for every write)
make xv6-sd-run            # interactive: boot from os/xv6/build/sd.img
```

Card model plusargs: `+sd_image=<file>`, `+sd_trace`, `+sd_wtrace`, `+sd_nocard`,
`+inj_noresp=N`, `+inj_rd_crc=N`, `+inj_wr_flip=N`, `+sd_cut=N` and more (see `model/sd_card.sv`).
