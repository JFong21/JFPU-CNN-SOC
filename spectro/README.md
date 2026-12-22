# Live sound spectrogram

Talk, whistle or clap at the Nexys A7 and watch the sound scroll across a VGA monitor as a
spectrogram: time left to right, pitch bottom to top, loudness as colour. The board's own PDM
microphone is the only input; a 512-point FFT in RTL does the work. Nothing to buy but a VGA
monitor (or a VGA-to-HDMI adapter).

![The VGA frame the RTL drew in simulation: a voice saying "aaah" three times with its pitch
rising, a whistle sweeping up and down, three hand claps](docs/img/eng_demo.png)

That picture is not a mock-up. It is the frame `test_engine_demo` grabbed off the simulated VGA
pins: three "aaah"s (the stacks of harmonics), a whistle (the arc), three claps (the vertical
lines), shown with SW10 on (0 to 11.4 kHz). The right-hand strip is the live spectrum of the
newest column as bars.

```
 M_DATA ── pdm_rx ── cic_decim ── fir_dc ──── sp_engine ─────────────────────────────── VGA
 3.125 MHz 1 bit     195 kHz      48.8 kHz    ring ─ Hann ─ FFT ─ |X|^2 ─ sum ─ log ─ column RAM
           (beamformer/rtl, 2 channels)       1024   Q15    512   0..255  2^f   8/oct  512 x 256
```

## Status

| | |
|---|---|
| Python model (bit exact) | done: `model/spmodel.py` (front end: `beamformer/model/bfmodel.py`) |
| RTL | done: `rtl/`, `board/nexys_a7_spec_top.sv` |
| Simulation | 25 tests pass (`make test`, ~3 min): FFT bit exact against the model and within 16 LSB + 1e-5 of the peak of numpy's float FFT; every FFT bin, column, LED and **every pixel of a VGA frame** bit exact, from the mic pin on the board top |
| Coverage | 100% line, branch and toggle on `sp_*` and the board top (`make cov`; 58 waived points, each with its reason in `dv/coverage_waivers.txt`) |
| Vivado 100 MHz | **not run yet**: timing and resource use are unconfirmed |
| Hardware | **not tried yet**: the real microphone, and which half of the mic clock it answers in, are unconfirmed (SW15 swaps the half if it's the wrong one) |

## Quick start

```sh
cd spectro
pip install numpy pillow pytest     # and Verilator 5.x on PATH
make test        # model sanity + RTL tests, ~3 min
make cov         # the same with Verilator coverage, then the report
make picture     # the VGA frames the tests grabbed -> docs/img/*.png
make bit         # Vivado 2023.2: bitstream in build/nexys_a7_spec.bit
```

Program the board (Vivado Hardware Manager, or the repo's `scripts/program.tcl` with this
bitstream), plug a monitor into the VGA port, leave every switch down, and whistle.

## Controls

| | |
|---|---|
| SW4..0 | floor: the log level drawn as black = 64 + 8 x SW4..0 (8 steps = 3 dB of power). Raise it if the background noise is too bright |
| SW6..5 | gain: (log - floor) is shifted left by this: the colour map spans 96, 48, 24 or 12 dB |
| SW8..7 | speed: 4, 8, 16 or 32 frames summed per column. One screen is 10.7, 21, 43 or 86 s |
| SW9 | freeze: no new columns (the picture holds still) |
| SW10 | zoom: 0 to 11.4 kHz over the full height instead of 0 to 22.8 kHz. Live |
| SW15 | which half of the mic clock to listen in (see below) |
| LED15..0 | level meter: a bar of the loudest sample's bit length, every 5 ms |
| 7-segment | dark |

Switches are read once per frame, so a change applies to whole frames. Zoom changes at once.

## The numbers

| | |
|---|---|
| audio | 48.828 kHz, 16 bit, from the beamformer's front end (CIC /16, 48-tap FIR /4, DC blocker at ~490 Hz) |
| FFT | N = 512 (10.5 ms), a new frame every 256 samples (5.2 ms, 50% overlap), 190.7 frames/s |
| bins | 95.4 Hz apart; bins 0..255 kept (0..24.4 kHz), 0..239 shown (0..22.8 kHz) |
| FFT time | 512 + 9 x 520 = 5,192 clocks (52 us): the FFT is busy 1% of the time |
| frame time | about 5,500 clocks with the window and power passes; a frame is due every 524,288 |
| picture | 640x480 at 59.5 Hz (25 MHz pixel enable from 100 MHz), 512 columns of spectrogram and 128 pixels of spectrum bars |
| multipliers | FFT 4 (26x18, about 2 DSP48s each), window 1 (16x16), power 2 (26x26, about 4 DSP48s each, pipelined in, product and out), plus the FIR's 1 |
| memory (estimate, not from Vivado) | column RAM 512 x 256 x 8 = 1 Mbit (about 32 RAMB36), FFT RAM 512 x 52, ring 1024 x 16, column sums 256 x 51, Hann/twiddle/colour ROMs: roughly 36 of the 135 RAMB36. This is why it has its own top: the detector builds have no block RAM to spare |

## How it works

### The microphone

The board's mic (Digilent calls the pins M_CLK, M_DATA, M_LRSEL) is a PDM MEMS microphone: we
send it a clock and it answers with one bit per clock whose density of 1s follows the sound
pressure. The beamformer already turns PDM into audio (`beamformer/rtl`: `pdm_rx`,
`cic_decim`, `fir_dc`), for 8 mics on 4 data lines. One data line carries two mics, one in
each half of the clock, so this build compiles the same RTL for 2 channels
(`+define+BF_NMIC_OVERRIDE=2`): channel 0 is what the line carries while the clock is high,
channel 1 while it's low. The board top drives L/R select low; Digilent's manual says the data
is then valid on the rising edge, i.e. driven in the low half: channel 1, the default. If the
manual and the chip disagree, the picture will be noise and SW15 picks channel 0.

### Framing and the window

Samples go into a 1024-sample ring. Every 256 samples, the newest 512 are read out oldest
first and multiplied by a Hann window (a raised cosine, Q15 in a ROM). Without the window,
the frame's sharp edges would smear every tone across the whole spectrum; with it, a tone is
about 4 bins wide and everything 30 dB down is clean.

### The FFT (`rtl/sp_fft.sv`)

A DFT of 512 points is 512 x 512 complex multiply-adds. The FFT gets the same answer with
9 stages of 256 "butterflies", each one complex multiply:

```
   a ──────────●──── a + W^k b
                ╲  ╱
                 ╳
                ╱  ╲
   b ── x W^k ─●──── a - W^k b       W^k = exp(-2 pi i k / 512)
```

Stage s pairs words 2^s apart. Done in place, the input has to go in at bit-reversed
addresses (sample 1 = 000000001 goes to address 100000000) and the output then comes out in
natural order. So the whole FFT is one 512 x 52-bit RAM, a twiddle ROM of 256 W^k values and
one butterfly pipeline:

```
 clock 0 read a   1 read b   2 operands   3 four products   4 round, a+t, a-t   5 write a'   6 write b'
```

The RAM has one read and one write port, so a butterfly takes 2 clocks; the pipeline drains
for 8 clocks between stages so a stage never reads a word the previous stage hasn't written.

**Fixed point.** No scaling between stages: each stage can at most double a value, 9 stages
grow a 16-bit input by 9 bits, so 26-bit words never overflow (the model checks every
butterfly). Twiddles are Q16 in 18 bits (+1.0 = 65536 fits). Each product component is
rounded once. Against numpy's float FFT the worst bin is off by at most 16 LSB plus 1e-5 of
the peak bin, more than 95 dB below the signal: far below what the mic can hear.

### Power, columns, log, colour

For bins 0..255 (the upper half mirrors them for a real input), p = re^2 + im^2, summed over
2^f frames into a column (`acc` RAM, 51 bits: a windowed frame has |X| < 2^23). On the
column's last frame the sum goes through a log: 8 x the position of the leading one, plus the
3 bits after it, i.e. 8 steps per doubling of power (0.38 dB a step). Subtract the floor,
shift by the gain, clamp to 0..255, and that byte goes into the column RAM. A 256-entry colour
map (black, blue, purple, red, orange, yellow, white) turns it into RGB444 at scan-out.

### The display (`rtl/sp_vga.sv`)

No frame buffer: the picture is drawn straight from the 512-column RAM. Column x of the screen
shows RAM column (newest + 1 + x) mod 512, so writing a new column and bumping "newest" scrolls
the whole picture left by one pixel for free. Rows are bins, two lines each (four with zoom).
The fetch for a pixel is issued on its pixel enable, the RAM and the colour ROM answer in the
next two clocks, and the pins change on the following enable; the syncs are delayed by the
same pixel, so the timing on the pins is exact.

## Verification

`make test` runs `dv/test_model.py` (the model against numpy, tables, ROMs up to date) and
`dv/test_spec.py` (Verilator; stimulus and monitors in `dv/tb/*.sv`, checks in Python):

| test | what |
|---|---|
| `test_fft_bitexact` x3 | `sp_fft` alone: random frames with input gaps and back-to-back frames, tones on and between bins, impulses, full-scale DC/square/alternating. Every bin bit exact, accuracy against numpy, 5,192 clocks a transform |
| `test_engine_tones` | three tones in turn: every FFT bin, column write, LED value and a whole VGA frame (pixel exact, grabbed off the pins with HS/VS widths and periods asserted); the loudest bin is the tone's |
| `test_engine_scroll_wrap` | 600 columns of a chirp: the column RAM wraps, the picture still matches |
| `test_engine_demo` | voice, whistle, claps: the picture above |
| `test_engine_switches` x5, `test_engine_fullscale` | floor, gain, speed, zoom; full-scale DC and square at 32 frames a column |
| `test_engine_switch_live` x3 | switches moved mid-column: freeze, thaw, everything at once |
| `test_engine_overrun` | samples far too fast: frames are skipped whole and counted, never half done |
| `test_board_chain` x2 | the board top from the mic pin: a 2 kHz tone in one clock half, 6 kHz in the other, SW15 picks; audio bit exact against the beamformer model, everything after it against this one |
| `test_lint` | Verilator `-Wall` on the core and the board top |

The plan's scenarios are SPEC-01..08 in `dv/testplan.yaml` (SPEC-08, the board, is the open one).

## Files

| | |
|---|---|
| `model/spmodel.py` | the bit-exact model: window, FFT, power, log, columns, the picture |
| `model/gen.py` | writes `rtl/sp_cfg.svh` and `mem/sp_hann.hex`, `sp_twiddle.hex`, `sp_cmap.hex` |
| `rtl/sp_fft.sv` | the FFT |
| `rtl/sp_engine.sv` | ring, framing, window, power, column sums, log, switches, LEDs |
| `rtl/sp_vga.sv` | column RAM, colour map, VGA timing |
| `rtl/sp_core.sv` | the beamformer's front end (2 channels) + the engine |
| `board/nexys_a7_spec_top.sv`, `constraints/nexys_a7_spec.xdc` | Nexys A7 top and pins (mic J5/H5/F5, VGA as the smart camera's) |
| `scripts/build.tcl` | Vivado non-project build |
| `dv/` | tests, testbenches, coverage waivers, `frame_png.py` |

## Ideas for later

- A peak-frequency readout on the 7-segment display (the loudest bin of the newest column, in Hz).
- A longer FFT (1024 or 2048 points) for finer pitch: the RAM and the twiddle ROM double, the
  butterfly stays the same. Worth it for music, where 95 Hz bins blur neighbouring notes.
- A mel or log frequency axis, which is what speech models (and ears) use.
- Feed the columns into the CNN accelerator: a spectrogram is an image, and "clap / whistle /
  speech / silence" is a small classification problem.
