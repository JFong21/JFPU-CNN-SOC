# 51. Learning on the board: teach it your handwriting, keep what it learned

Guide 50 built a chip that trains the last layer of the digit network on itself, but only in
simulation. This guide gets it ready for the Nexys A7: you draw a digit on the PC, see the
board's guess, tell it the right answer, press L, and watch it read your handwriting better.
Nearly everything in the guide is about what sits around the engine, not the engine itself:

- a **board top** for the learning build (no DDR2, no new clocks, so it is short);
- **where the learning lives** and how you keep it or throw it away: the trained layer sits in
  block RAM and is gone at power-off, so the PC saves it to a file and puts it back;
- what happens when you have taught **more digits than there are slots**;
- a **broken command** on the serial line, and why the board now throws bytes away after one;
- a PC tool that tells you, after each L, whether it actually got better at **your** digits;
- tests at three levels, and a size and timing estimate, before anyone runs Vivado.

```
$ python host/draw_digit.py
  (draw a 5 that the board reads as 8, press 5: "Taught as 5: the board read it as 8. 1 digits kept.")
  (teach 19 more, press L)
  Learned: 500 steps in 439524 cycles (4.4 ms).
  Your 20 digits: 14 right before, 20 after.
  Saved to jfpu_learned_digits.npz.
```

(An illustration of the messages, not a board run: nothing in this guide has run on a board or
in Vivado yet. The numbers in 51.6 come from simulation.)

Files: `board/nexys_a7_learn_top.sv` (board top), `fw/learn.c` (the `U` command, the ring of
digit slots, the line clean-up after an error), `host/learn_digits.py` (`upload`, `restore`,
profile files, `save`/`restore` commands), `host/draw_digit.py` (the keys), `host/test_learn_digits.py`,
`learn/dv/learn_soc_test.py`, `learn/dv/test_learn_board.py`, `learn/dv/tb/learn_board_tb.sv`
(tests), `study/timing/learn/run_learn_top.sh` (size and timing estimate).

## 51.1 The board top

`board/nexys_a7_learn_top.sv` is the keyword spotter's top (guide 29) with the microphone taken
out and `soc_top` built the way `make learn-test` builds it:

| parameter | value | why |
|---|---|---|
| `LEARN` | 1 | the learning engine in slot 8 |
| `MEM_WORDS` | 8192 | `fw/learn.c` links for 32 KiB (`fw/link32.ld`): 13.6 KB of code, 8.5 KB of data (the CPU's copy of the layer is 8 KB of it), the rest stack |
| `IMAGE_WORDS` | 25480 | 130 images: the 100 test images, then the 30 rehearsal digits (`mem/learn/images.hex`) |
| `UART_BAUD` | 1,000,000 | as every other build |

There is no DDR2: the 64 sample slots (32 KB) and the trained layer (10 x 400 int16) live in the
engine's block RAMs. With `CLK_MHZ = 100` the SoC runs straight off the board's oscillator, so the
top has no MMCM either; only the reset synchronizer. `scripts/build.tcl -top nexys_a7_learn_top
-prog learn` picks the 130-image ROM by itself and refuses `-prog learn` on any other top (the
other tops have neither the engine nor the rehearsal images).

`SW15` must be down: up, the firmware runs its simulation self-test instead of waiting for the PC.

## 51.2 Where the learning lives

When you press L, the engine changes 4,000 weights and 10 biases in its RAMs. Those RAMs are
inside the FPGA, which keeps nothing when it loses power: unplug the board, reprogram it, or
press the CPU reset button (the firmware starts by copying the shipped weights in) and it is the
shipped network again. A product would need somewhere that keeps data. The board has three
candidates:

| where | how hard | why not (yet) |
|---|---|---|
| the board's QSPI flash (16 MB, holds the bitstream) | a SPI flash controller, erase-before-write, wear | the flash also holds the bitstream: one wrong erase and the board won't boot from it |
| a microSD card (guide 44) | the SD controller is slot 9 and the learning engine slot 8, so they don't clash on the bus | a new build with both (not tried), and a file format on the card |
| **the PC** | one more UART command | the board is useless on its own anyway: you draw on the PC |

This guide takes the last one. The PC already talks to the board, and a file on the PC is easy
to copy, compare, or delete. Two pieces:

- **`W`** (from guide 50) dumps the trained layer: 8,000 bytes of weights, 40 of biases.
- **`U`** (new) sends a layer back: the same 8,040 bytes plus a 4-byte checksum. The firmware
  collects it in the CPU's copy of the layer first, works out `layer_cksum` (the rotl5-xor of
  guide 50, the same one the `L` reply carries), and only if it matches copies it into the
  engine. A layer that arrives damaged leaves the engine as it was and gets `E 1`. The reply is
  `u` and the checksum, so the PC knows the board has exactly what it sent.

### A profile file

What the PC saves (`host/learn_digits.py: save_profile`, a NumPy `.npz`) holds:

- the layer (`W`, `B`) and its checksum, checked again when it is loaded;
- **the digits you taught** (up to 33 pictures and their labels) and a version number.

Why the digits too? The layer alone brings back what the board learned, but the next L trains on
the digits in the board's slots, and after a power cycle those slots are empty: the board would
train on nothing but the 30 rehearsal digits, and slowly pull the layer back towards everybody
else's handwriting. So `restore` does `X` (forget), `U` (the layer), then teaches the saved
digits again with `T`. Teaching only works out a digit's features and stores them; it doesn't
train, so the layer stays exactly as saved, and the next L carries on where you left off.
(One small difference once more than 33 digits have been taught: the board's ring has the newest
digit in the oldest one's slot, while `restore` puts them back oldest first from slot 30. The same
digits are kept and the same one is replaced next, but L visits them in another order, so its
result can differ in the last bits from what the board would have learned without the power cycle.)

The file is written to a temporary name and then renamed, so a crash while saving leaves the old
file, not half of a new one.

### Keeping, resetting

| you want to | do |
|---|---|
| keep what it learned | nothing: `draw_digit.py` saves after every L (or press S). `learn_digits.py save mine.npz` saves the layer alone. If the file already existed when the window opened, L doesn't overwrite it until you have pressed R (load it) or S (overwrite it), so the first L after a power cycle can't wipe out what you saved last time |
| bring it back after a power cycle | R in `draw_digit.py`, or `learn_digits.py restore mine.npz` |
| start again from the shipped network | X in `draw_digit.py`, `learn_digits.py forget`, the board's BTNC, or the CPU reset button. The file on the PC is kept until the next save; delete it to forget for good |
| have two people's handwriting | `draw_digit.py --profile alice.npz` and `--profile bob.npz` |

## 51.3 More digits than slots

The engine has 64 sample slots: 30 hold the rehearsal digits, 1 is scratch for classifying, so 33
are yours. Guide 50's firmware answered the 34th digit with an error ("no free slot"), and the only
way on was X, which also throws the learning away. That makes sense for a test and is annoying
for a person who keeps drawing.

Now the user slots are a **ring**: once 33 are kept, a new digit replaces the oldest one. The
`t` reply still says which slot it went into, and its "digits kept" count stays at 33. The next
L trains on the rehearsal digits and the latest 33 of yours. Error 5 doesn't happen any more.

Something to know about pressing L more than once: each L runs 10 more passes over all the digits
in the slots, starting from the layer as it is. So digits that stay in the slots get trained on
again every time. That is fine for a few presses, but a hundred presses on the same 20 digits will
overfit them (the layer learns those 20 pictures rather than your handwriting). Teach new digits
between presses rather than pressing L again.

## 51.4 A broken command

A `T` is 787 bytes. If the USB-UART loses a byte in the middle (rare, but 1 Mbaud is fast), the
firmware reads the checksum byte as the last pixel, then reads the first byte of the PC's *next*
command as the checksum. The sums don't match, it answers `E 1`, and then reads the rest of that
next command as commands: a stray `X` in pixel data would forget everything.

The fix is the one guide 47's review gave the language model's loader: after an error in the
middle of a command (bad checksum, timeout, overrun) the firmware throws away every byte until
the line has been quiet for 20 ms, and only then answers `E`. The PC is waiting for that answer,
so it has stopped sending by then, and the next command starts clean. The cost is 20 ms on an
error, which a person never notices. `make learn-test` checks exactly the case above: a `T` one
byte short, followed by `X` `X`; the board must answer `E 1`, the next ping must be answered
with nothing before it, and the taught digit must still be there.

The other timeout was already there: 100 ms with no byte in the middle of a command is `E 2`.

## 51.5 The PC tool

`host/draw_digit.py` finds the board, and when the board answers its ping with `ODL1` (the
learning build) the keys below come alive:

| key | what |
|---|---|
| draw | lifting the pen sends the drawing (`I`), the big number is the board's guess |
| 0-9 | "that was a 5": teaches the last drawing (`T`); says what the board read it as |
| L | learns (`L`): first classifies every digit you taught, then trains, then classifies them again and says *n right before, m after*; redraws the guess for your last drawing; saves the profile (once the window owns the file: see 51.2) |
| S | saves the profile now |
| R | restores the profile (X, U, the digits again) |
| X | forgets (back to the shipped weights); the profile file stays |
| C | clears the drawing |

The before/after line is there because guide 50's study (50.8) showed that teaching doesn't always
help: with two examples of a class, an odd one can teach the wrong thing. You can see it happen
for your own digits. It is measured on the same digits the board just trained on, so it says that
it learned them, not that it will read your *next* 7 better; for that, draw a few new ones after L.

`host/learn_digits.py` does the same from the command line: `save`, `restore`, `forget`, and
`writer` (one QMNIST writer's digits, before and after).

## 51.6 Three levels of testing before the board

| level | what runs | what it proves | time |
|---|---|---|---|
| `host/test_learn_digits.py` | the PC side against a fake `fw/learn.c` in Python | the layer checksum is the firmware's; profile files round-trip, a damaged one, another version or a bad label is refused, only the newest 33 digits kept; `upload` checks the board's checksum; `restore` is forget + upload + teach; `draw_digit`'s keys with the window stubbed out | < 1 s |
| `make learn-test` | the whole SoC (Verilator), UART on a TCP socket, driven by `LearnBoard` | guide 50's checks, plus: `U` gives back the same weights and scores, a wrong checksum changes nothing, a profile saved and restored, a command cut short, a command one byte short followed by `X X`, the 34th and 35th digits in slots 30 and 31 | ~5 min |
| `make learn-board-test` | the **board top**, only its pins, at the real 1 Mbaud and the real 10 ms button debounce, with the files the Vivado build reads | the board answers after working out its rehearsal digits; a QMNIST writer's 5 that the shipped layer reads as 8, read as 5 after one digit of each class and L; the CPU reset forgets; `U` restores; BTNC forgets; the next digit goes to slot 30; the 7-segment display and the LEDs; BTNU scores the 100 ROM images | ~2 min |

Every number is compared with the Python model of the engine (`learn/model/odl_ref.py`), so the
tests know the board's answers before it gives them. From the board-top run:

```
board top: probe (a 5) read as 8, after learning 5; learned 400 steps in 351624 cycles;
reset forgot, upload restored, BTNC forgot; BTNU 100/100
```

400 steps (30 rehearsal + 10 taught, 10 passes) take 3.5 ms at 100 MHz.

## 51.7 Does it fit, and does it make 100 MHz?

`study/timing/learn/run_learn_top.sh` puts the whole board top through Yosys and guide 31's path
estimate (about 3 minutes; results in `study/timing/results/learn_top_stat_flat.txt` and
`learn_top_paths.txt`):

| | learning build | Nexys A7 (XC7A100T) |
|---|---|---|
| LUTs (Yosys, ~20% high) | 17,022 + 20 LUT RAM cells | 63,400 |
| flip-flops | 10,831 | 126,800 |
| DSP48 | 120 (the engine's 24, the rest the MNIST accelerator and the core's multiply and nn units) | 240 |
| block RAM (36 Kb) | 59.5 (27 RAMB36 + 65 RAMB18: the CPU's 32 KiB, the 130-image ROM, the engine's samples and weights, the MNIST accelerator) | 135 |
| worst path, estimated | 10.35 ns | 10 ns at 100 MHz |

About a quarter of the logic and under half the block RAM. The paths over 10 ns, estimated
Vivado post-synthesis delay (raw x 0.865):

- **10.35 ns, the MNIST accelerator's requantize stage** (from the CPU's bus write data
  `h_dat_w` into `sh3`). The same RTL and the same estimate as guide 47's language model build
  (10.4 ns), which hasn't been through Vivado either. The last Vivado runs that met 100 MHz
  (the detector build, guide 17, WNS +0.09 ns) came before the debug module, the branch predictor
  and the wait-state changes, so they don't vouch for this path as it is now.
- **10.28 and 10.23 ns, CPU bus writes**: they start at a debug-module flip-flop (the halt
  logic, `rv32i_dm.sv` line 143) that gates the core's `go`, run through the bus address and write
  data (`h_adr`, `h_dat_w`, fanouts of 100 to 365), and end at the timer's compare register and at
  the enables of the learning engine's control registers (its `CTRL` write decode). The same start
  point gave 9.7 ns in the language model build, where slot 8 is the matrix engine instead, and
  guide 31 measured about 1 ns of noise between Yosys runs on SoC-level paths. If Vivado does
  flag the engine end, registering the engine's `CTRL` decode (one clock later to start, as guide
  50 did for the bias update) is the fix; not done, since nothing says it is needed.
- Everything else is 9.9 ns or less: the CPU's memory into decode (9.9) and the core's own paths
  of guides 34 and 37. The learning engine's own worst is 8.6 ns (guide 50).

So the estimate says **100 MHz is not shown to close**: three paths are 0.2 to 0.35 ns over, which is
inside the estimator's noise (about 1 ns between Yosys runs, and depth.py's calibration is a fit
to a few Vivado paths) but on the wrong side of it. No RTL changed for this guide, because
an estimate this close can't say which path Vivado will actually report. Vivado's placed and
routed timing report is the real answer. If it shows WNS below 0, build at 50 MHz instead
(`-clk_mhz 50`: an MMCM makes the clock, the UART divider and button debounce follow it, and the
firmware's 100 ms and 20 ms UART timeouts become 200 ms and 40 ms, which the PC tools allow;
the board test passes with the top at `CLK_MHZ = 50`, given 1 ms after reset for the MMCM to lock
before the first byte), and then register whatever path Vivado names.

## 51.8 On the board (the steps for the PC)

```
cd JFPU-CNN-SOC
git pull
vivado -mode batch -source scripts/build.tcl -tclargs -top nexys_a7_learn_top -prog learn
#   -> build/learn/nexys_a7_learn.bit, timing in build/learn/timing_summary.txt
#   WNS below 0 there? the estimate (51.7) was 0.35 ns over: build again with -clk_mhz 50 added
vivado -mode batch -source scripts/program.tcl -tclargs build/learn/nexys_a7_learn.bit
pip install pyserial numpy pillow
python host/draw_digit.py --port COM6
```

All 16 switches down. After programming, the display shows `C 000 00 F`: no images yet, no digits
kept. Draw, teach, press L. Then try the power switch and R.

What the board shows: the 7-segment display's left digit is `C`, then the images classified over
the UART, the digits kept, and the last guess on the right; LED0-9 light the last guess, LED12
says the UART loop is running. BTNU runs the 100 test images in the ROM through the current layer
and shows `A` and how many it got right (100 with the shipped layer); any command from the PC
switches back. BTNC forgets.

## 51.9 What is not done

- Vivado and the board (testplan ODL-11). Everything above is simulation and estimates.
- The board can't keep its learning by itself; the PC does. An SD card build (guide 44's
  controller next to the engine) or the QSPI flash would let it remember without a PC.
- No held-out check: the board keeps whatever L produced, even when it got worse on digits it
  didn't train on. The tool shows before/after on the taught digits; X and R undo.
- Profiles hold pictures as the tool preprocessed them (28 x 28, MNIST-style). They don't hold
  the strokes, so a later change to the preprocessing can't redo them.

## Try this

- Teach five digits that the board gets wrong, one of each class, and press L. How many of your
  next ten new digits does it get right, compared with before?
- Teach only 7s (20 of them), then L, and draw a 1. Guide 50.4's catastrophic forgetting, on
  your desk. Then X, and teach a mix.
- `python host/learn_digits.py --port COM6 save a.npz`, L again, `save b.npz`, and compare the
  two files' weights in Python: which classes moved most?
