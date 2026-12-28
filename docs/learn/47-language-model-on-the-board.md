# 47. The language model on the board: from a simulation to a chat program

Guide 46 put a tiny transformer on the SoC, but only in simulation, where life is easy: the DDR2
model starts out holding the weights, the program runs once from a fixed prompt, and the text
comes out of a pretend UART. This guide does what the board needs, and nothing in it is about
neural networks any more. It is about everything around one:

- a **board top** with the real DDR2 controller (the MIG) and a second clock domain;
- getting **897 KiB of weights into DDR2** over the USB serial port, and knowing they arrived;
- a write-back **cache that hides data from an accelerator** until it is told to let go;
- a **protocol** between a PC program and the firmware, so you can type a prompt and watch the
  story appear a character at a time;
- making a story **longer than the model's context** (128 characters);
- testing all of it at three levels before anyone touches Vivado.

```
$ python host/llm_chat.py --port COM6
no model in DDR2 yet: sending mem/llm/model.hex (897024 bytes)
loading the model into DDR2: 100% (9.1 s)
Type a prompt (e.g. ROMEO:), an empty line to go on, Ctrl-C to stop it writing, "quit" to leave.

prompt> KING RICHARD III:

CORIOLANUS:
He hath I b...
```

(The text above is what the simulated board top printed for that prompt with seed 5; the load
time is the line rate's arithmetic, not a measurement.)

Files: `board/nexys_a7_llm_top.sv` (board top), `fw/llmchat.c` (chat firmware), `fw/llm_hw.h`
(the engine driver, shared with `fw/llm.c`), `fw/llm_model.h` (`llm_story`), `fw/mkllmsum.py`
and `fw/llm_sum.h` (the image's checksum), `host/llm_chat.py` (PC program),
`host/test_llm_chat.py`, `llm/dv/llm_chat_test.py`, `llm/dv/test_llm_board.py` and
`llm/dv/tb/llm_board_tb.sv` (tests), `study/timing/llm/run_llm_top.sh` (size and timing estimate).

## 47.1 The board top

`board/nexys_a7_llm_top.sv` is small, because guide 39's graphics top already solved the hard
part. It instantiates `soc_top` with `LLM = 1` (the matrix-vector engine in slot 8), 256-set
instruction and data caches (4 KiB each: the core reads the token and position embeddings out
of DDR2 through them), and `MEM_WORDS = 16384` (64 KiB of on-chip memory for the program and its
tables). Then:

- **one MMCM** makes 100 MHz for the SoC and 200 MHz for the MIG (its system clock and the
  IDELAY reference). The MIG makes its own user-interface clock, `ui_clk` (81.25 MHz), and every
  signal between the two goes through `rtl/ddr/ddr_bridge.sv`'s asynchronous FIFOs, which
  `constraints/nexys_a7_ddr.xdc` tells Vivado about (guide 22);
- the **MIG resets only with the MMCM**, not with the CPU reset button. That is deliberate:
  DDR2 keeps its contents while the FPGA stays configured, so pressing CPU_RESET (or loading a
  new program with the debugger) does not lose the model you spent nine seconds sending;
- the UART runs at **1 Mbaud**, and JTAG debug stays on Pmod JA.

`scripts/build.tcl -top nexys_a7_llm_top -prog llmchat` builds it: it generates the MIG into
`build/ip` the first time (the same `scripts/mig/mig_ddr2.tcl` as the detector and graphics
builds), adds the base, JTAG and DDR2 constraint files, and refuses any other `-prog`.

## 47.2 DDR2 starts empty: loading the model

After programming, DDR2 holds whatever the chips powered up with. The weights have to come from
the PC, and the only cable is the USB-UART. At 1 Mbaud a byte takes 10 bit times (start, 8 data,
stop), so the 897,024-byte image takes **9.0 s**. That is acceptable once per programming, and
the board keeps the model across CPU resets, so the PC program **asks first**:

```
PC -> 'S'                                   board -> "#sum 160e2209 ok\n"
PC -> 'L' + length (4 bytes) + the image    board -> "#load 160e2209 ok\n"
```

The checksum is the boot loader's from guide 37 (`s = rotl(s, 1) + word`). `fw/mkllmsum.py`
computes it from `mem/llm/model.hex` into `fw/llm_sum.h` when the firmware is built, so the
firmware knows what a good model looks like without being told. The PC computes the same over
what it sent: if the board's `#load` checksum differs, bytes were lost on the line and the PC
says so instead of letting the model write nonsense.

A lost byte must not leave the board stuck, though. Without help the firmware would sit in the
load waiting for the one byte that never came, then read the PC's next command as model data;
only the CPU reset button would end it. So every byte of a command must arrive within 50 ms of
the one before (the PC sends a command in one go): a longer gap drops the command with
`#err timeout`, and the board waits for the next one. A load length the board refuses
(`#err len`) is answered only after the bytes behind it stop, so the image is thrown away rather
than read as commands. `llm/dv/test_llm_board.py` sends both.

Can the CPU keep up? Nothing on the line can slow the PC down (no flow control), so the
firmware must take every byte within its 10 us. That is 1,000 clocks at 100 MHz; storing a
byte through the data cache costs a few clocks, and a miss that evicts a dirty line about 80.
Plenty of margin, and the full-image load in simulation (`make llm-chat-test`) proves the loop
never drops a byte.

## 47.3 The cache that hides data from the engine

The loader writes the image with ordinary byte stores to `0x8000_0000 + i`, through the CPU's
**write-back** data cache. A store that hits only changes the cache line; DDR2 gets it when the
line is evicted. That is fine for the CPU, which always looks in its cache first. It is not fine
for the matrix engine, which reads DDR2 **directly** and never asks the cache. Right after a
load, up to 4 KiB of the newest bytes live only in the cache, and the engine would multiply by
whatever DDR2 held before.

This is the classic coherence problem between a CPU and a DMA master, and there are three usual
answers: write through an uncached alias, have the accelerator snoop the cache, or **clean the
cache** before the accelerator looks. The core already has the third: `fence.i` (guide 37)
writes every dirty data line back before it empties the instruction cache. So `cmd_load` ends
with one `fence.i`. The checksum after it is read back through the cache and would pass either
way; what proves the clean works is the story that follows, since the engine reads every weight
from DDR2 itself.

## 47.4 A protocol a person and a program can both read

```
'G' flags n(2 bytes) seed(4 bytes) prompt '\0'
   -> the story, one character at a time as it is made, then 0x04, then
      "#stats chars 200 cycles 163636096 per_char 810102 engine 24772883 slides 2\n"
```

Choices worth copying:

- **Replies are text lines starting with `#`**, so a plain terminal shows them, and the banner
  the board prints at reset can't be mistaken for an answer. The story itself is raw text, ended
  by `0x04` (end of transmission), which is not one of the model's 65 characters.
- **Any byte the PC sends while the board writes is a stop request.** The firmware checks the
  UART after every character (one register read), so Ctrl-C stops it within a character or two.
- **The seed travels with the prompt.** The same prompt and seed give the same story, which is
  what makes the tests below possible: the PC reference can reproduce any board run.
- Characters outside the vocabulary are dropped by the PC (and read as `'\n'` by the board if
  they arrive anyway). A prompt ending in `:` gets a newline, the way speakers stand in a play.

## 47.5 A story longer than the context

The model attends to at most 128 positions; its position embedding has no row 129. Guide 46's
demo simply stopped when the context was full. `llm_story` (in `fw/llm_model.h`, so the PC
reference runs the very same code) **slides the window** instead: when position 128 is
reached, the last 64 characters, prompt or generated alike, are fed again from position 0 (63
forward passes, building a fresh key/value cache) and writing goes on. The model loses memory
of everything older than 64 characters, which for a character-level model of this size costs
little: it rarely kept track of more anyway.

Sliding is not free. Re-feeding 63 positions at a short context costs about a third of a second
at 100 MHz, once per 65 new characters, so a long story averages **~120 characters per second**
against the ~190 of a single full context (`make llm-chat-test` measured 122 for 200 characters
from `ROMEO:`, with two slides). Keeping fewer characters slides more cheaply and forgets more;
`LLM_SLIDE` is the knob.

While everything fits in one context, `llm_story` gives exactly `llm_generate`'s text (the same
forward passes in the same order, the same random numbers), so guide 46's checks still hold.

## 47.6 Three levels of testing before the board

Nothing here has run on hardware, so the tests have to make the first hardware run boring:

| level | what runs | what it proves | time |
|---|---|---|---|
| `host/test_llm_chat.py` | the PC program against a fake board in Python | protocol encoding, stop requests, checksum mismatch caught, prompts cut to 255 bytes, vocabulary and checksum equal to the firmware's headers | < 1 s |
| `make llm-chat-test` | the whole SoC (Verilator), DDR2 **empty**, UART on a TCP socket, driven by the PC program's own `Board` class | refused prompts without a model, bad lengths, the **whole image loaded over the UART**, a 200-character story with two slides equal to `llm_ref ... story` character for character, a stop, the software-only path | ~15 min |
| `make llm-board-test` | the **board top** with the MMCM, BUFGs and MIG stubbed (`dv/tb/xilinx_stubs.sv`, DDR2 preloaded), only the board's pins | the clocking and reset, the `ui_clk` crossing, a real 1 Mbaud UART on the pins, the CPU reset button keeping DDR2, two stories equal to the reference, the 7-segment display | ~2 min |

The board-top test preloads DDR2 because sending the whole image through a bit-level UART model
at 1 Mbaud would take ~900 million clocks; the SoC test sends it all (with a faster simulated
baud rate) instead, so between them every step is covered once.

## 47.7 Does it fit, and does it make 100 MHz?

> Update: Vivado later said no, by 0.789 ns, on a path from the engine's Y buffer into the CPU.
> Guide 58 removes it and the next four; its numbers replace the estimates below.

`study/timing/llm/run_llm_top.sh` puts the whole board top through Yosys and guide 31's path
estimate, with the MIG replaced by a stub (Vivado will add its ~6k LUTs, 1 MMCM/PLL and the
PHY's IO resources):

| | language model build (MIG not counted) | Nexys A7 (XC7A100T) |
|---|---|---|
| LUTs (Yosys, ~20% high) | 17,970 + 662 as LUT RAM | 63,400 |
| flip-flops | 11,168 | 126,800 |
| DSP48 | 117 (the engine's 21, the rest the MNIST accelerator and the core's multiply and nn units) | 240 |
| block RAM (36 Kb) | 68.5 (shared by the 64 KiB program memory, the caches, the engine's buffers and the MNIST accelerator) | 135 |
| worst path, estimated | 10.14 ns after guide 52 (10.4 ns when written) | 10 ns at 100 MHz |

(`study/timing/results/llm_top_stat_flat.txt` and `llm_top_paths.txt`.) Roughly a quarter of
the logic and half the block RAM: the MIG's few thousand LUTs fit easily.

The paths, from `paths.txt` (estimated Vivado post-synthesis delay, raw x 0.865):

- **10.4 ns, the MNIST accelerator's requantize stage** (a configuration register's shift amount
  through the round-and-shift into `sh3`). The language model never uses that accelerator; it is
  in every MNIST-size build. **Guide 52 removed it** (now 4.4 ns, results and cycle counts
  unchanged), and with it a 10.2 ns path into the CPU's timer.
- **9.8 ns, the instruction cache's block RAM into decode**, and 9.7 ns from the debug module
  into the CSRs: the core's own paths, the same as in guide 37's and 34's estimates. In guide
  52's runs the instruction cache path came out at 10.42 ns before and 10.14 ns after with
  nothing on it changed: guide 31's noise of about 1 ns between Yosys runs. It is now the
  build's worst estimated path. Cutting it would take another fetch stage in the core.
- Paths into the matrix engine and the DDR2 side are 9.4 ns or less.

(The table's LUT and flip-flop counts are from before guide 52, which moved them by under 20;
`study/timing/results/llm_top_*.txt` hold the new run.)

Nothing clearly misses 100 MHz. Nothing in the RTL was changed for this guide; guide 52 later
removed the two paths above 10.2 ns.

This is still an estimate from synthesis only, calibrated against two Vivado runs (guide 31).
The real answer is Vivado's placed and routed timing report. If its WNS is below 0, add
`-clk_mhz 50` to the build: the MMCM's SoC output drops to 50 MHz while the MIG keeps its own
clocks, and the UART divider follows `CLK_MHZ`. Text comes out about half as fast, and the
firmware's 50 ms byte timeout becomes 100 ms. That setting has not been simulated for this
build.

## 47.8 On the board (the steps for the PC)

```
cd JFPU-CNN-SOC
git pull
vivado -mode batch -source scripts/build.tcl -tclargs -top nexys_a7_llm_top -prog llmchat
#   -> build/llmchat/nexys_a7_llmchat.bit, timing in build/llmchat/timing_summary.txt
vivado -mode batch -source scripts/program.tcl -tclargs build/llmchat/nexys_a7_llmchat.bit
pip install pyserial
python host/llm_chat.py --port COM6
```

What to expect: LED0 lights while it waits with a good model (LED1 without one), LED2 while it
loads, LED3 while it writes, and LED15..8 count characters. The 7-segment display shows the last
story's characters per second. If the load reports lost bytes, try again; if it keeps happening,
`--baud` lower on the PC needs the same `UART_BAUD` in the top (a rebuild).

## 47.9 Try this

- `python host/llm_chat.py --prompt "ROMEO:" --seed 7 --greedy` twice: the same story both
  times; compare with `build/llm_ref mem/llm/model.hex 400 1 7 $'ROMEO:\n' story` on the PC.
- `--soft` runs every product on the CPU's `nn.mac` instructions instead of the engine: watch
  the characters per second drop about tenfold, and Amdahl's law from guide 46 come back.
- Change `LLM_SLIDE` to 32 or 96 and measure characters per second against how well the story
  hangs together.
- Load the image at 4 Mbaud (`UART_BAUD` in the top, `--baud` on the PC): 2.3 s instead of 9.
