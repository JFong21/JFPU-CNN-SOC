# 59. A handheld game console in hardware

Every project so far designed its own hardware. This one copies somebody else's, exactly: the
original Game Boy (DMG, 1989), a 4 MHz 8-bit handheld with a 160x144 four-shade screen and four
sound channels. Copying is a different discipline. There is no spec you control; there is the
real machine, and a large body of public documentation and test programs written by people who
measured it. The design is done when the test programs can't tell your hardware from theirs.

The result lives in `gb/`: the CPU, picture unit, sound, timer and cartridge mappers in RTL,
running on the Nexys A7 with a USB keyboard as the buttons, VGA for the screen and the audio jack
for sound. Its own demo game, Star Catcher, is in the bitstream; other homebrew cartridges load
over the USB cable.

What you'll meet:

- a CPU described in *machine cycles*, where the last cycle of each instruction is already the
  fetch of the next one
- a picture unit that draws pixels one at a time from a FIFO, so the time to draw a line depends
  on what is on it, and programs rely on that
- four sound generators and a "frame sequencer" that clocks their envelopes and timers
- a timer whose bugs are part of the spec
- running a 4.19 MHz machine inside a 100 MHz design with one clock enable
- testing against suites written by other people: 498,000 CPU cases, 86 timing tests, a picture test

## 59.1 The machine

```
            ┌──────── 16-bit address bus, 8-bit data ────────┐
  SM83 CPU ─┤ 0000-7FFF cartridge ROM (banked by the mapper)  │
            │ 8000-9FFF video RAM (tiles + two 32x32 maps)    │
            │ A000-BFFF cartridge RAM (battery backed)        │
            │ C000-DFFF work RAM                              │
            │ FE00-FE9F OAM: 40 sprites x 4 bytes             │
            │ FF00-FF7F registers: joypad, serial, timer,     │
            │           sound, picture unit, DMA, IF          │
            │ FF80-FFFE high RAM, FFFF IE                     │
            └─────────────────────────────────────────────────┘
```

Everything runs from one 4.194304 MHz clock (a *T-cycle*). The CPU does one memory access
every 4 T-cycles (an *M-cycle*, ~1.05 MHz). The screen is 154 lines of 456 T-cycles: 144 visible
lines, then 10 lines of vertical blank; 70,224 T-cycles = 59.7 frames a second.

There is no frame buffer. The picture unit (PPU) builds each line from *tiles* (8x8 pixels, 2 bits
each, 16 bytes) in video RAM: a 32x32-tile background map that scrolls (SCX/SCY), a second map
for a *window* that doesn't scroll (status bars), and up to 40 *sprites* (10 per line) from OAM.

## 59.2 The CPU: machine cycles that overlap

The SM83 is a cousin of the Z80 and the 8080: eight 8-bit registers (A F B C D E H L, paired as
AF BC DE HL), SP, PC, flags Z N H C. It has ~500 opcodes (256 plus 256 behind the CB prefix).

The usual way to write a CPU in RTL is a state machine per instruction. The trick that makes
this one timing-exact: **the last M-cycle of every instruction is the opcode fetch of the next
instruction**. `NOP` is one M-cycle: the fetch of the next opcode. `LD A,(HL)` is two: read (HL),
then fetch. `CALL nn` is six: read low, read high, an internal cycle, push PCh, push PCl, fetch
from nn. `gb_cpu.sv` keeps an opcode register and an M-cycle counter, and one big
`always_comb` decides, for (opcode, cycle), what goes on the bus and what the registers become.
Because the fetch is always last, "the instruction ends" and "the next opcode arrives" are the
same event, so interrupts are checked there too.

Details that tests check and programs depend on:

- **Interrupt dispatch** takes 5 M-cycles: two idle, push PCh, push PCl, jump. The vector is
  chosen *after* PCh is pushed, so if the push overwrites IE (SP pointing at FFFF), the dispatch
  can change its mind or cancel and jump to 0000 (mooneye `ie_push`).
- **EI** takes effect one instruction late (`EI; DI` never lets an interrupt in).
- **HALT** with interrupts disabled and one pending doesn't halt, and the next byte is read
  twice: the *HALT bug*.
- **Illegal opcodes** (D3, DB, DD, E3, E4, EB, EC, ED, F4, FC, FD) lock the CPU forever (LED13).
- **DAA** and the half-carry rules of `ADD SP,e` / `LD HL,SP+e` (flags from the low byte).

The CPU's reset state is what the boot ROM leaves: A=01 F=B0 BC=0013 DE=00D8 HL=014D SP=FFFE
PC=0100, so no copyrighted boot ROM is needed.

## 59.3 The picture unit: a pixel FIFO

Each visible line has three modes:

| mode | T-cycles | what happens |
|---|---|---|
| 2 OAM scan | 80 | find the first 10 sprites whose Y covers this line |
| 3 drawing | 172..289 | push pixels to the LCD, one per T-cycle |
| 0 horizontal blank | the rest of 456 | CPU can reach VRAM and OAM again |

In mode 3 a *fetcher* reads tile number, tile data low, tile data high (2 T-cycles each), and
pushes 8 pixels into a FIFO; the LCD takes one pixel per T-cycle from the other end. Things that
make mode 3 longer, all modelled in `gb_ppu.sv`:

- the first fetch of the line is thrown away (6 cycles), and SCX % 8 pixels are discarded from the
  FIFO for fine scroll;
- a sprite on the line stops the FIFO while its data is fetched: 6 cycles plus up to 5 more if the
  background fetcher was mid-tile ((X + SCX) % 8 decides how much);
- the window starting mid-line restarts the fetcher on the window map.

Why care? Programs time raster effects and VRAM writes against these modes, and the STAT
interrupt fires on mode changes. The test that caught two real bugs here was **dmg-acid2**: a
face drawn with every rule of the background, window and sprites; if one rule is wrong a feature
of the face moves. The two bugs: the window's first tile was read from the background map
(the address mux switched a cycle late), and a background data read lost to a sprite fetch that
started on an odd fetcher step was never repeated. After the fixes the frame is pixel exact.

## 59.4 Sound: four channels and a frame sequencer

| channel | generator | extras |
|---|---|---|
| 1 | square, 4 duty cycles | frequency sweep |
| 2 | square | |
| 3 | 32 4-bit samples from wave RAM | volume shift |
| 4 | noise: a 15-bit (or 7-bit) LFSR | |

Each has an 11-bit period: the square's frequency is 131072 / (2048 - period) Hz. A *frame
sequencer* driven by bit 12 of the timer's divider (512 Hz) steps length counters at 256 Hz,
the sweep at 128 Hz and volume envelopes at 64 Hz. Each channel's 4-bit output goes through a
DAC (in `gb_apu.sv`: 2d - 15, so a silent but enabled channel sits at -15, a DC offset the real
console blocks with a capacitor; `gb_audio` does it with a 7.6 Hz high-pass).

The board output reuses the synthesizer's (guide 53): the console's sample stream is averaged
over 2048 clocks (48.8 kHz), linearly interpolated and turned into a 1-bit delta-sigma pin.

## 59.5 The timer, bugs included

DIV is the top 8 bits of a 16-bit counter running at 4.19 MHz. TIMA counts on the **falling
edge** of one counter bit (bit 9, 3, 5 or 7) ANDed with the enable. That's the whole spec, and it
has consequences programs rely on: writing DIV (which clears the counter) or switching TAC can
make that AND fall and tick TIMA. When TIMA overflows, it reads 00 for one M-cycle, then reloads
from TMA and raises the interrupt; a write in that window cancels or changes the reload.

The counter's phase at power-on is fixed by how long the boot ROM ran. `DIV_INIT = 16'hABC9`
makes `boot_div` pass; ABCD, ABCF and ABD1 fail.

## 59.6 A 4 MHz machine in a 100 MHz design

The FPGA runs at 100 MHz; the console needs 4.194304 MHz. Instead of a second clock domain,
every flop in the console is enabled by `ce`, one pulse per T-cycle:

```
ph <= ph + 180143985;      // 4194304 / 100e6 * 2^32
ce <= carry out of that add
```

`ce` comes every 23 or 24 clocks; the average is exact to one part per billion, so music is in
tune and the frame rate is 59.73 Hz. All of `gb_core` updates only on `ce` (and the CPU on
`mce`, every fourth `ce`), so the simulation bench can drive `ce = 1` every clock and see exactly
the same behaviour, 24x faster.

The LCD makes 59.73 frames a second and VGA wants 60. `gb_video` keeps **three** frame buffers
(2 bits per pixel, 23,040 pixels each): the console writes one, VGA reads another, the third holds
the newest finished frame. A frame is never torn; one in ~220 is shown twice.

## 59.7 Checking it with other people's tests

| suite | what it checks | result |
|---|---|---|
| SingleStepTests/sm83 (MIT) | 1000 random states per opcode: registers, memory, and the address, data and read/write on **every** M-cycle | 498,000 / 498,000 |
| mooneye-test-suite (MIT) | instruction and interrupt timing, timer glitches, OAM DMA, PPU interrupt timing, post-boot state, mappers | 79 of 86 DMG tests |
| dmg-acid2 (MIT) | the picture unit's rules | pixel exact |

The CPU test runs on the CPU alone: the bench loads the state through a scan port (`st_ld`),
runs the instruction and compares the bus cycle by cycle. A deliberate bug in the half-carry
flag fails 2116 cases, so the bench can fail.

The bugs these found were rarely in the obvious places. Two examples:

- `timer/rapid_toggle` counted one TIMA tick too many. The interrupt request was registered one
  clock late; the fix was to make every request a one-T-cycle pulse, update IF only on `ce`, and
  give overflows started by a write a 2-T-cycle window instead of 4.
- `boot_hwio` read the joypad register as FF; after the boot ROM it reads CF (both select lines
  low).

The 7 failures left are fine PPU timing (mode 3 length with sprites and fine scroll, the first
line after switching the LCD on, STAT when switching), the VBlank STAT interrupt and the serial
clock's phase. They're expected failures in `test_gb.py`: if one starts passing, the test says so.

## 59.8 The board

The Nexys A7's USB host chip presents a USB keyboard as PS/2 (same as guide 53). `gb_keys` maps
scan codes to buttons. The USB-UART at 1 Mbaud loads cartridges (`gb/host/gb_load.py`): `L`,
3 length bytes, the ROM, a checksum; the board answers `K`, then reads the cartridge header to pick
the mapper and the ROM/RAM sizes. Bytes the console sends on its serial port come back on the
UART, which is how `hello.gb` says hello.

The board bench (`gb_board_tb.sv`) runs the real top at 100 MHz: it types Enter and an arrow on
the PS/2 pins, sends `hello.gb` over the UART, captures VGA and the audio pin, and the test checks
that every VGA frame is a console frame scaled 3x and that both of hello's tones (439.8 Hz,
662.0 Hz) are on the audio pin.

## 59.9 Size and timing (estimates, no Vivado)

The open-source flow from guide 31 (`make -C gb est`) puts the whole board top at ~4.4k LUTs,
~1.8k flip-flops, 2 DSPs and 76 RAMB36 + 9 RAMB18 blocks. The cartridge ROM is the largest single
thing: 256 KiB is 64 of the chip's 135 RAMB36 blocks.

The CPU's logic is the slowest path: ~20 ns estimated, twice the 10 ns of a 100 MHz clock. It
doesn't need to be faster, because of the clock enable: a CPU register loads at one `ce` edge
and its result is needed at the next one, 23 clocks later. Vivado can't know that unless you say
so, with a *multicycle constraint*:

```
set_multicycle_path 4 -setup -from $gb_seq -to $gb_seq   ;# 40 ns for console-to-console paths
set_multicycle_path 3 -hold  -from $gb_seq -to $gb_seq   ;# hold checked at the launch edge
```

A multicycle constraint is a promise, and a wrong one makes a design that passes timing and fails
on the board. Two things had to change to keep it true. The joypad's second synchronizer flop
loaded every clock, so a key could change just before a `ce` edge; it now loads on `ce`. And the
block RAM read registers load every clock: their output may be garbage for a few clocks after
the address changes, which is fine only because nothing reads it until the next `ce`. Paths that
leave the console (into the video and audio blocks) stay single cycle; the audio averager was
split into three one-add steps to meet 100 MHz there.

A promise like this is easy to break later with one innocent line, so a test keeps it:
`test_board_ce` traces the board top for 30 ms and fails if any signal inside the console or the
cartridge ROM changes at a clock edge that isn't the one where `ce` rises, the one that samples
it, or the one after (the block RAM read registers). Making the T-cycle counter, the sound
timers or the picture unit's dot counter step on every clock instead of on `ce` fails it. The
picture unit's "LCD off" reset loaded every clock too (harmless, it only loads constants); it
now waits for `ce` like everything else.

## 59.10 What's left

- Vivado and the board (Joseph's PC).
- The 7 timing tests; MBC2; the MBC3 clock; the serial port as a slave.
- Saving the cartridge RAM somewhere that survives reprogramming (the microSD controller from
  guide 44 could hold it).

## Try this

1. Change `DIV_INIT` in `gb_core.sv` to `16'hABCD` and run `make -C gb test`: which mooneye
   tests notice? Why does the boot ROM's length matter to a game?
2. In `gb_ppu.sv`, remove the 6-cycle sprite penalty and run dmg-acid2 and
   `intr_2_mode0_timing_sprites` (`make -C gb test`). Which tests notice?
3. Write a cartridge: start from `gb/demo/hello.asm`, make channel 4 play a drum pattern, and
   load it with `gb_load.py`.
4. Star Catcher speeds up at 20 points. Make it speed up every 10, and add a fourth heart at 50.
