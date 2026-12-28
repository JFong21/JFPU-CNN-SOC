# Handheld game console (compatible with the original Game Boy)

A whole 8-bit handheld console in RTL for the Nexys A7: the CPU, the picture unit, the sound
unit, the timer, the joypad, the serial port and the cartridge mappers of the original monochrome
Game Boy (DMG, 1989), written from public hardware documentation. A USB keyboard is the buttons,
the picture goes to a VGA monitor (3x scaled), the sound to the audio jack, and any homebrew
cartridge image can be loaded from a PC over the USB cable. No RISC-V CPU and no boot ROM: the
console starts in the state the boot ROM leaves behind.

```
 cartridge ROM (block RAM, 256 KiB) ─ gb_mbc (MBC1/3/5) ─┐       PS2_CLK/DATA ─ sy_ps2 ─ gb_keys ─ joy
 USB-UART ─ gb_uart ─ gb_loader (writes the ROM) ────────┤
                                                         gb_core
   gb_cpu (SM83, one M-cycle every 4 T-cycles) ─ bus ─ VRAM 8K, WRAM 8K, cart RAM 32K, HRAM, OAM DMA
   gb_ppu (OAM scan, pixel FIFO, sprites, window) ─ pixels ─ gb_video (3 frame buffers) ─ VGA 640x480
   gb_apu (2 squares, wave, noise, frame sequencer) ─ mono ─ gb_audio (average, DC block) ─ sy_out ─ AUD_PWM
   gb_timer (DIV/TIMA), joypad, serial (bytes back on the UART), IF/IE
 everything steps on ce: 4.194304 MHz on average from the 100 MHz clock (a phase accumulator)
```

The learning guide [59. A handheld game console in hardware](../docs/learn/59-handheld-console.md)
tells the story: how the CPU's M-cycles overlap the next fetch, the pixel FIFO and why mode 3
changes length, the four sound channels, how the timer glitches, and how each piece was checked.

## Playing it

| keys (USB keyboard on the board's USB host port) | button |
|---|---|
| arrows | d-pad |
| X | A |
| Z | B |
| Enter | Start |
| Backspace or right Shift | Select |
| board buttons BTNU/BTND/BTNL/BTNR, BTNC | d-pad, A |

| switches / LEDs | |
|---|---|
| SW0 | 0 green LCD colours, 1 grey |
| SW2..1 | volume (0 quiet .. 3 loud) |
| CPU_RESET | restart the cartridge |
| LED7..0 | buttons held (Start, Select, B, A, down, up, left, right) |
| LED13 | the CPU hit an illegal opcode (locked up, as the real one does) |
| LED14 | a cartridge came over the UART |
| LED15 | LCD on |

The bitstream holds the demo game **Star Catcher** (demo/catcher.asm, this repo's own, MIT):
steer the ship, catch stars, dodge rocks; the high score is kept in the cartridge's battery RAM
(until the FPGA is reprogrammed). Any other cartridge up to 256 KiB with no mapper, MBC1, MBC3
(no clock) or MBC5 can be loaded:

```
pip install pyserial
python gb/host/gb_load.py mygame.gb --port COM6     # 1 Mbaud; prints the console's serial output
python gb/host/gb_load.py --reset --port COM6       # restart it
```

**Logic analyzer.** Built with `-tclargs -la 1` (`LA=1`), the console also carries the on-chip
logic analyzer on the same USB-UART: CPU bus, picture output, buttons and sound once per
T-cycle, CPU lock-up as the external trigger. See [la/README.md](../la/README.md).

Only use cartridges you have the right to: homebrew and freely licensed test ROMs. This repo
contains no commercial games and no Nintendo boot ROM.

## Files

| | |
|---|---|
| rtl/gb_cpu.sv | SM83 CPU: all opcodes, interrupts, HALT (with the HALT bug), STOP, illegal-opcode lock-up |
| rtl/gb_ppu.sv | picture unit: modes 2/3/0/1, OAM scan (10 sprites a line), background fetcher + pixel FIFO, window, sprite fetch stalls, STAT interrupts |
| rtl/gb_apu.sv | sound: square 1 (sweep), square 2, wave, noise; length, envelope, frame sequencer; NR50/51 mixing |
| rtl/gb_timer.sv | DIV/TIMA/TMA/TAC with the falling-edge glitches and the delayed TIMA reload |
| rtl/gb_mbc.sv | cartridge mappers: none, MBC1 (incl. mode 1), MBC3 (no clock), MBC5 |
| rtl/gb_core.sv | the console: bus, memories, OAM DMA (with bus conflicts), joypad, serial, IF/IE |
| rtl/gb_video.sv, rtl/gb_board.sv | board side: triple-buffered 3x VGA, keyboard, UART, cartridge loader, audio |
| board/nexys_a7_gb_top.sv, constraints/nexys_a7_gb.xdc | Nexys A7 top and pins |
| demo/ | Star Catcher and hello (serial text + two tones), RGBDS sources; the built .gb/.hex are committed |
| dv/ | Verilator benches (CPU alone, whole console, board top) and dv/test_gb.py |
| host/gb_load.py | PC cartridge loader |

## Tests

```
make -C gb fetch     # free test suites into gb/dv/ext/ (MIT): SingleStepTests/sm83, mooneye, dmg-acid2
make -C gb test      # ~2-3 min on 4 cores: 85 pass, 7 expected failures
make -C gb lint
```

| what | result |
|---|---|
| SingleStepTests/sm83 (CPU alone, every bus cycle) | 498,000 / 498,000 (all opcodes but HALT and STOP) |
| mooneye-test-suite, DMG tests | 79 pass; 7 known failures (fine PPU timing, serial clock phase) |
| dmg-acid2 | pixel exact |
| Star Catcher, hello | pictures pixel exact vs dv/golden; serial text; tones 439.8 / 662.0 Hz |
| board top at 100 MHz | keyboard to buttons, UART load + reply, every VGA frame = a console frame at 3x, both tones on the audio pin |
| board top, 30 ms traced | no console signal changes away from `ce` (what the 4-clock multicycle constraint needs) |

Building the demo needs [RGBDS](https://rgbds.gbdev.io) (v0.9); mooneye needs
[WLA-DX](https://github.com/vhelin/wla-dx). Without them the committed .gb files are used and
mooneye is skipped.

## Size and timing (estimates, not Vivado)

`make -C gb est` (study/timing's open-source flow, guide 31; tools from study/timing/setup.sh).
These are estimates: Vivado hasn't built this top yet.

| | Yosys (synth_xilinx) | XC7A100T has |
|---|---|---|
| LUTs | ~4.4k (Yosys runs ~20% high) | 63,400 |
| flip-flops | ~1.8k | 126,800 |
| block RAM | 76 RAMB36 + 9 RAMB18 (ROM 64, cart RAM 8, frame buffers, VRAM, WRAM) | 135 |
| DSP | 2 | 240 |

Timing has two parts. The console's registers change only on `ce` (one clock in 23 or 24), so
paths between them get **4 clocks** (a multicycle constraint in constraints/nexys_a7_gb.xdc,
with the reasoning). The worst of those is the CPU's M-cycle logic: ~19.9 ns estimated by
depth.py, ~26 ns by nextpnr-xilinx (36-39 MHz over 3 seeds; nextpnr doesn't read multicycle
constraints and runs 30-45% pessimistic), against a 40 ns budget. Everything else is single
cycle at 100 MHz: worst ~8.8 ns estimated (the cartridge loader), then ~5.5 ns (the audio mix
into the averager, sy_out's delta-sigma step). The audio averager was split into three
one-add steps and the console's mix registered on `ce` to get there (it was ~11.8 ns).

## What's not done

- Vivado build and the board: not run yet (Vivado needs Joseph's PC). `make -C gb bit`.
- 7 mooneye timing tests: mode 3 length with sprites and fine scroll (hblank_ly_scx_timing,
  intr_2_mode0_timing_sprites), LCD switch-on timing (lcdon_timing, lcdon_write_timing),
  stat_lyc_onoff, vblank_stat_intr, boot_sclk_align. Most games don't depend on them.
- MBC2, the MBC3 real-time clock, the serial port as a slave (external clock), the colour model.
- The cartridge RAM is lost when the FPGA is reprogrammed (no save to flash or SD).
