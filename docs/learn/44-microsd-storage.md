# 44. A disk that remembers: microSD storage for xv6

In guide 41 xv6 booted to a shell, but its disk was a RAM disk: the file system image was
linked into the kernel and lived in DDR2. Every reset threw away every file. A real computer
keeps its files on something that survives power going away. The Nexys A7 has one built in: a
**microSD card slot** under the board.

This guide adds an SD card controller to the SoC, writes a card model from the SD
specification to test it against, gives xv6 a block driver for it, and then shows two things in
simulation: a file written before a reset is still there after it, and a power cut in the
middle of a write leaves a file system that xv6's log repairs at the next boot.

Files: `sd/rtl/sd_spi.sv` (the controller) and `sd/rtl/sd_pkg.sv`, `sd/model/sd_card.sv` +
`sd/model/sd_img.c` (the card model, simulation only), `sd/dv/test_sd.py` (block tests),
`formal/sd/` (proof), `os/xv6/kernel/sd.c` (driver), `os/xv6/mksdimg.py` (card image with a
partition table), `os/xv6/fsck.py` (a file system checker that runs on the PC),
`scripts/xv6_sd_sim.py` (the demos), `constraints/nexys_a7_sd.xdc` (pins). `make xv6-sd-test`,
`make xv6-sd-cut-test`, `make -C sd test`.

## 44.1 What is inside a microSD card

A microSD card is a small computer: flash memory plus a controller that hides how flash really
works (erase blocks, wear levelling, bad blocks). From outside it looks like an array of
**512-byte blocks** (sectors) numbered from 0. You ask for block 1234 and get 512 bytes. That
is all a file system needs.

The card has eight pins. The SD specification defines two ways to talk over them:

| mode | wires | speed at 25 MHz | notes |
|---|---|---|---|
| **SD mode** | CLK, CMD, DAT0-3 | 4 bits a clock: 12.5 MB/s | the native mode; CMD and DAT have separate CRCs, 4 data CRCs at once |
| **SPI mode** | SCK, MOSI (=CMD), MISO (=DAT0), CS (=DAT3) | 1 bit a clock: 3.1 MB/s | every card must support it; one byte stream, simpler |

This design uses **SPI mode**. It is a quarter of the speed, but the hardware is a shift
register and a small state machine, the protocol has one data line to get right, and every SD
card supports it. xv6 with this SoC is limited by the CPU long before 3 MB/s.

## 44.2 The SPI-mode conversation

SPI mode 0: the host (us) drives SCK, puts a bit on MOSI while SCK is low, and both sides
sample on the rising edge. The card answers on MISO. Everything is bytes, most significant bit
first. When nobody has anything to say, the line reads `0xFF`.

A **command** is 6 bytes:

```
 01 cccccc   aaaaaaaa aaaaaaaa aaaaaaaa aaaaaaaa   ccccccc 1
 start+index        32-bit argument                CRC7  end
```

Then the host keeps clocking `0xFF` and waits for the **response**. The card may take 1 to 8
bytes (the spec calls it N_CR) before it answers. The first byte of every response is **R1**:
a byte with bit 7 = 0, where each other bit is an error flag (idle, illegal command, CRC error,
address error...). Some commands add 4 more bytes (R3 = the OCR register, R7 = an echo).

A **read** (CMD17) continues: after R1 the card sends `0xFF` until the data is ready, then a
start token `0xFE`, 512 data bytes, and a 16-bit CRC. A **write** (CMD24) is the other way:
host sends `0xFE`, 512 bytes and the CRC; the card answers a data response byte (`0x05`
accepted, `0x0B` CRC error, `0x0D` write error) and then holds MISO low ("busy") while it
programs the flash, often for milliseconds.

### Start-up

A card wakes up in SD mode, at most 400 kHz, and needs a precise wake-up:

1. Power on, let the supply ramp up (the spec allows up to 35 ms), wait 1 ms more, then send
   **at least 74 clocks** with CS high. The driver doesn't know how fast the board's supply
   ramps, so it waits the whole 36 ms (180 INIT commands of 200 us each).
2. **CMD0** with CS low: go idle and switch to SPI mode. Its CRC must be right (0x95) because
   CRC checking is still on.
3. **CMD8** (argument 0x1AA): "I can do 2.7-3.6 V, echo 0xAA". A card that answers is a v2
   card; an old card says illegal command.
4. **ACMD41** (CMD55 then CMD41) with the HCS bit ("I understand high capacity"), repeated
   until R1 says the card is no longer idle. This takes hundreds of milliseconds on a real card.
5. **CMD58** reads the OCR. Its CCS bit says if the card is **SDHC** (block-addressed: the
   argument is a block number) or **SDSC** (byte-addressed: the argument is block x 512).
6. CMD59 turns CRC checks on (SPI mode has them off by default), then the clock goes up to
   25 MHz.

## 44.3 The controller: sd_spi

The CPU could wiggle the pins itself (bit-banging), but at 25 MHz that is 4 CPU cycles per bit
and nothing else gets done. The controller does the byte-level work and leaves decisions to
software. Registers (slot 9, `0x1900_0000`):

| offset | register | what |
|---|---|---|
| 0x000 | ID | "SDP1" |
| 0x004 | CTRL | bit 0 power, 1 irq enable, 2 abort |
| 0x008 | CLKDIV | SCK = 100 MHz / (2 x (div + 1)): 124 = 400 kHz at reset, 1 = 25 MHz |
| 0x00C | ARG | the command argument |
| 0x010 | CMD | writing it starts a command: index, response type, data direction, INIT |
| 0x014 | STATUS | BUSY, DONE, ERR, one bit per error kind, card detect, power |
| 0x018/1C | RESP0/1 | R1 and the 4 extra bytes |
| 0x020 | DLEN | block length (0 = 512) |
| 0x024 | TIMEOUT | how long to wait for a data token or busy, in units of 1024 clocks |
| 0x028/2C | TOKEN, CRC | last data token / response, CRC16 of the block |
| 0x800 | BUF | the 512-byte block buffer |

Inside there are two layers:

- **The byte transceiver** shifts one byte out on MOSI and one byte in from MISO. MOSI changes
  on the falling edge of SCK, so it is stable around every rising edge. MISO comes through a
  flop and is sampled one clock before the falling edge.
- **The sequencer** (18 states) runs one whole command: 8 clocks of gap, the 6 command bytes
  with the CRC7 computed in hardware, up to 16 bytes looking for R1 (the spec says 8; the rest is margin), the extra response bytes,
  then the data phase: wait for `0xFE` (until TIMEOUT), 512 bytes into the buffer while a
  CRC16 runs, compare the CRC; or for a write: `0xFE`, 512 bytes from the buffer, CRC16, the
  data response, then wait for busy to end (until TIMEOUT). Every way out sets DONE and maybe
  one error bit. CS goes high and 8 more clocks follow, as the spec asks.

Three design choices, and why:

- **SPI mode, not SD mode**: the reason in 44.1. Speed is not the bottleneck.
- **Polled, not DMA**: the CPU's D-cache is write-back and nothing tells it when another master
  writes memory (guide 37). A DMA engine would need cache flushes around every transfer. With
  a buffer in the controller, the CPU copies 128 words with ordinary loads and stores: about
  400 cycles, against 16,000 cycles for the card to send the block, so DMA would save under 3%.
- **An interrupt line anyway**: `irq = IE and DONE`, wired to the fabric. xv6 polls because
  this SoC has no supervisor-mode interrupt controller, and while it polls, the timer still
  preempts it.

**Abort** is a small lesson in itself. The first version stopped the instant the CPU wrote the
abort bit. The formal proof (44.6) found that this could leave a one-clock SCK pulse on the
wire, too short for the card. Now abort waits for the byte in flight to finish.

The controller is optional: `SD=1` on the small (BIG=0) SoC puts it in slot 9, where the
detector build has its drone I/O. With `SD=0` (the default) nothing changes in any other build.

## 44.4 A card model written from the spec

Testing a controller against a model written by the same person from the same
misunderstanding proves nothing. `sd/model/sd_card.sv` was written from the SD Physical Layer
Simplified Specification, chapter 7 (SPI mode), not from the controller:

- the start-up rules: power-up time, 74 clocks, which commands are legal while idle, ACMD41
  taking several tries, SDHC and SDSC personalities, CSD (v1 and v2) and CID with CRC7;
- a random N_CR of 1-8 bytes on every response, a delay before every data token, busy after
  every write;
- **faults on request**: no response, a corrupted command CRC, a bad data CRC, an error token,
  no token, a flipped bit in a written block (the card answers CRC error and keeps the old
  data), a write error, a long busy, a missing card, and a **power cut while programming
  write number N**;
- a **referee**: it counts protocol violations by the host (SCK above 25 MHz, above 400 kHz
  before start-up, MOSI changing while SCK is high, CS rising in the middle of a command or a
  block, a command too early or while busy). Every test asserts the count is 0.

The card's blocks live in a file on the PC (a small C function through DPI). Each block is
written to the file the moment the card "programs" it. So when the simulation is killed, the
file is exactly what a real card would hold, and the next simulation can boot from it.

## 44.5 xv6 on the card

`os/xv6/kernel/sd.c` is about 300 lines.

- `sdinit` checks the ID register, runs the start-up of 44.2, reads the CSD for the capacity,
  then reads block 0: an **MBR partition table**. The file system is partition type 0xDA,
  starting at sector 2048, as on a real card formatted on a PC. If there is no card, xv6 falls
  back to the RAM disk.
- `sdrw` is called by the buffer cache (`bio.c`) for each xv6 block. xv6 blocks are 1024 bytes,
  so that is two sectors.
- Each sector is tried up to 5 times. A missing response or a busy timeout restarts the card
  first. Each retry prints `sd: read sector N failed (...), retrying`.

`mksdimg.py` builds the card image: MBR, then `fs.img` at sector 2048. `fsck.py` reads the
image on the PC and checks everything xv6's file system promises: superblock, every directory
has `.` and `..`, every used block is marked in the bitmap and nothing else is, no block is used
twice, file sizes match their blocks, link counts match the directories, no orphan inodes, the
log is empty.

Boot to the shell from the card took 49.9 million cycles against 45.6 million from the RAM
disk: the card reads 481 sectors, about 9% slower. The driver now also waits out the spec's
whole 36 ms power-up (above), 3.5 million cycles more at 100 MHz: about 53.4 million.

## 44.6 How it is checked

| what | how | result |
|---|---|---|
| block tests | 24 pytest tests, controller + card model, exact values and CRCs recomputed in Python | all pass, 100% line/branch/toggle coverage with waivers |
| formal | `formal/sd/sd_spi.sby`: SPI mode 0 timing, command frame = a serial CRC7 reference, CRC16 and length of written data, read CRC check, byte counters bounded, ack/irq/done rules; k-induction (every run length) | proven in seconds |
| mutants | 8 hand-made bugs in `formal/mutate.py` (wrong CRC poly, MOSI on the wrong edge, ARG changed mid-command, short CRC, short block, endless N_CR, abort mid-byte, read CRC ignored) | 8/8 caught |
| persistence | `make xv6-sd-test`: boot 1 writes files; boot 2 on the same image reads and deletes them; boot 3 with card faults | pass, fsck clean after each boot, 6 retries in boot 3 |
| power cut | `make xv6-sd-cut-test`: cut during log writes, the log header, home writes | pass, fsck clean after every recovery, see 44.7 |
| timing | open-source estimate (guide 31), `study/timing/sd/run_sd.sh` | ~700 LUT, ~500 FF, buffer in 32 LUTRAMs, worst path ~5.7 ns est of 10 |

## 44.7 Pulling the plug mid-write

A file system update touches several blocks: the bitmap, an inode, a directory, the data.
If power fails after some of them, the disk is inconsistent: a block marked used that no file
owns, or worse, a file pointing at a block still marked free.

xv6 solves this with a **log** (guide 41 introduced it; now it matters). Each system call's
writes go first to a log area on disk. When the call is done, xv6 writes the **log header**
(the list of blocks and their count): that single sector write is the **commit**. Only then
does it copy the blocks to their real places ("home") and clear the header. At boot, if the
header has a count, the copy is done again.

The key property is that the commit is one sector. xv6's header (124 bytes) fits in the first
sector of its 1024-byte block (`log.c` now refuses to build if it ever didn't), so the commit
is atomic as long as the card writes a whole 512-byte block or none of it. That is the
assumption every simple file system makes of its disk, and the card model (and so this test)
assumes it too, but the SD specification does not promise it: a real card that loses power
mid-write can leave that sector, and on some cards other recently written ones, garbled.
Cards sold as "industrial" or "power-fail safe" add the guarantee; cheap ones may not.

The demo runs `echo the new text > f` in a fresh boot and kills the card during one chosen
write. That one shell command is several system calls, so several transactions: the first
creates `f` (empty), a later one writes the text. A dry run counts and labels the writes (92 of
them, each xv6 block being two sectors: `.0` and `.1`), then `make xv6-sd-cut-test` cuts at one
write of each kind and boots again from the same card image:

| cut during write | what it was | at the next boot | f |
|---|---|---|---|
| 19 | log block (first transaction) | header count 0: nothing to replay | absent |
| 25 | first sector of the log header: the commit itself | header count still 0 | absent |
| 26 | second sector of the header (the commit was already on the card) | "log: recovering 3 committed blocks" | empty (created, text not yet) |
| 27 | a home block | "log: recovering 3 committed blocks" | empty |
| 110 | clearing the header of the last transaction | nothing to replay | whole |

In every case `fsck.py` reports the file system clean, and the file is absent, empty or whole,
never half-written. `make xv6-sd-cut-test CUTS=all` cuts at every one of the 92 writes
(about five hours of simulation).

## 44.8 What is not done

- **Not on the board yet.** No Vivado or board in the cloud. `constraints/nexys_a7_sd.xdc` has
  the pins (the board's SD_RESET pin powers the slot), but no board top runs xv6 yet.
- One block per command: no multi-block CMD18/CMD25, no 4-bit SD mode, no DMA.
- No hot-plug: a card removed while running gives errors until reset.

## Try it

```
make -C sd test            # 24 controller tests against the card model (~30 s)
make -C formal sd          # the proof and the cover
make xv6-sd-test           # three boots from the same card image (~6 min)
make xv6-sd-test SD_SDHC=0 # the same on a standard-capacity card model (byte addresses)
make xv6-sd-cut-test       # power cuts mid-write (~17 min)
make xv6-sd-run            # boot from os/xv6/build/sd.img and type at the shell (TCP 5555)
python3 os/xv6/fsck.py os/xv6/build/sd.img --ls /
```
