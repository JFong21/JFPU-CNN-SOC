# 60. An on-chip logic analyzer: seeing inside a design on the board

Almost every design in this repo has only run in simulation. In a simulator you can look at any
signal at any time. On the board you see LEDs and whatever the design prints. When the first
board run of the console or the language model does something odd, you want what Vivado's
Integrated Logic Analyzer (ILA) gives: pick some internal signals, say what to wait for, and
get back a waveform of what happened around that moment.

This guide builds one: `la/`, an RTL logic analyzer that you can drop into any board design.
It records the signals you wire to it around a trigger and sends them over the board's USB-UART
to a Python program (`la/host/la.py`). That program writes a VCD file, which GTKWave or any
other free viewer opens. It needs no Vivado and no JTAG cable software, and it shares the USB
serial line that the designs already use.

What you'll meet:

- what a logic analyzer stores: a ring buffer, pre-trigger samples, and why the trigger sample
  goes in the middle
- trigger comparators made of masks, values and edges, then sequences (A then B) and counts
- run-length compression: why "store only changes" can stretch 4096 entries over seconds
- two clocks: the signals' clock and the link's clock, and the three ways to cross between
  them safely (toggles, static registers, a two-clock RAM)
- sharing one serial line between two programs with a *serial break*, and hiding the break
  from the design
- testing it with its own PC program, a reference model and random settings, then inside the
  console

## 60.1 What it does

```
          clk_s (the design's clock)                     clk_h (the link's clock)
 probe ─► stage 1 ─► stage 2 ─► capture FSM ─► ring RAM ─► la_link ◄─► UART ◄─► USB ◄─► la.py ─► VCD
 en    ─►  sample     trigger     IDLE/FILL/     2^AW x      registers,          (shared with
            + compare  hits        POST/DONE     (TSW+W)     dump                the design)
                                  ▲                              │
                                  └── arm / force / halt toggles ┘
```

You wire up to a few hundred signals to `probe` and choose when to sample with `en`. In the
console that is `ce`, the 4.19 MHz T-cycle enable, so each sample is one console clock. Then
from the PC:

```
python3 la/host/la.py --port COM6 capture -t "cpu_fetch & cpu_addr==0x0040" --pre 1024 -o vblank.vcd
```

That command waits until the console's CPU fetches the VBlank interrupt vector. It keeps the
1024 samples before that moment and 3071 after it, then writes `vblank.vcd`. GTKWave shows
`cpu_addr`, `cpu_din`, `pix_y` and the rest by name. The names come from the chip itself (60.6),
so the PC program needs no configuration file.

## 60.2 The ring and the trigger position

A logic analyzer records all the time. It can't know in advance when the interesting thing will
happen, so it writes into a ring buffer, round and round, overwriting the oldest entry. When
the trigger arrives, it keeps writing for a set number of entries and then stops. The ring then
holds the moments before the trigger as well as after it. That is the whole trick: you can look
at what led up to a crash, not only what followed it.

`la_core.sv` does this with four states:

```
IDLE --arm--> FILL --trigger--> POST --(DEPTH-PRE entries)--> DONE
               |                  |
               +-------halt-------+------> DONE (whatever is kept so far)
```

- **FILL** writes every entry into the ring and counts how many it has written, up to PRE.
- At the **trigger** it notes where the trigger entry went (`tp`) and how many entries before it
  are really there (`nb`, at most PRE). If the trigger comes 10 entries after arming, there
  are only 10 to keep.
- **POST** writes DEPTH-PRE more entries, counting the trigger entry itself. PRE + POST = DEPTH,
  so the writes after the trigger can never reach the oldest kept entry.
- **DONE** reports where the kept entries start (`tp - nb`), how many there are (`nb + DEPTH -
  PRE`) and which one is the trigger (`nb`).

`halt` ends a capture early: when the trigger never comes, or the design has stopped. It keeps
the last DEPTH entries, or what POST has written so far. A trigger or write in the same clock
as a halt is dropped, so a full ring can't have its oldest entry overwritten while it is being
reported.

## 60.3 Trigger comparators

Each of the two comparators, A and B, has three registers as wide as the probes:

| MASK | VAL | EDGE | the bit must... |
|---|---|---|---|
| 0 | - | 0 | (don't care) |
| 1 | v | 0 | equal v |
| 1 | 1 | 1 | rise (be 1 now, 0 in the sample before) |
| 1 | 0 | 1 | fall |
| 0 | - | 1 | change |

```
hit = ((sample ^ VAL) & MASK) == 0  &&  (~(sample ^ previous) & EDGE) == 0
```

A comparator hits when every bit agrees. That one formula covers "cpu_addr is 0x0040", "frame
rises", "any bit of slow changes", and wildcards such as `cpu_addr==0x40xx`, all ANDed. MODE
combines the comparators: A alone, A or B, or **A then B** (B in any sample after A first hit).
That last one catches things like "the loader started and then the console went into reset".
COUNT asks for the N-th hit, for example the third frame start. EXT lets the design's own
`trig_in` fire it; the console wires its CPU lock-up signal there. FORCE triggers at the next
sample.

There are no OR terms inside one comparator, no "not equal" and no ranges. Those cost a lot of
logic per bit, and the two-comparator sequence covers most real debugging. Real ILAs offer
them as options for the same reason.

**Pipelining.** Stage 1 registers the sample and compares it with the sample before. Stage 2
registers the sample together with its hit flags, and the state machine works from stage 2.
So the comparator's wide AND tree and the state machine never sit in the same clock. Edges use
the *previous sample*, not the previous clock, so `--div` and `en` don't break them. The first
sample after arming has no "before", so it can't match an edge.

## 60.4 Storing only changes

Without compression, every sample is an entry, and 4096 entries of the console at 4.19 MHz
last 1 ms. That is less than one picture line's worth of frames. With **RLE** on, an entry is
written only when a probe bit changes. Each entry carries a `delta` field (TSW bits): how many
samples passed since the entry before. The PC adds up the deltas to rebuild the time axis.
Three cases always get an entry: the first sample, the trigger sample (so the trigger time is
exact), and a repeat when `delta` would overflow.

The CHG register says which bits count as a change. Busy signals such as the CPU address bus
change almost every sample and would fill the ring at the full rate. `--ignore cpu_addr,...`
leaves them out, while their values are still stored whenever something else changes.

Comparing each sample with the last *stored* one would need the store decision in the same
clock as the compare: a loop through the pipeline. Comparing with the previous *sample* gives
the same answer. Every change in a CHG bit is stored, so the CHG bits of the last stored entry
always equal those of the previous sample. The compare can then sit in stage 1 like the edges.

In the console test, the capture `frame:rise` with everything busy ignored keeps one entry
per picture line. 4096 entries cover about 28 frames, 0.47 s, instead of 1 ms.

## 60.5 Two clocks

The probed signals run on the design's clock, `clk_s`. The UART link runs on `clk_h`, usually
the board's 100 MHz oscillator. In the language-model build the CPU runs on the DDR2
controller's `ui_clk`, which is unrelated to the oscillator. Signals that cross between
unrelated clocks need a reason to be safe. Here there are three crossings, and each uses a
different pattern:

1. **Commands (arm, force, halt): toggles.** The link flips a bit. The capture side passes it
   through two flip-flops (`ASYNC_REG`, so Vivado places them together) and acts when the
   synchronized bit differs from its last value. A toggle survives any ratio of clock speeds,
   because nothing has to be caught within one clock. The link refuses a second arm, force or
   halt before the first has taken effect, because two flips quickly in a row could cancel out.

2. **Status back: toggles that copy the arm toggle.** When a capture ends, `done_t` takes the
   *value* of the arm toggle. The link knows its capture finished when the synchronized `done_t`
   equals its own arm toggle. The same goes for `trg_t` (triggered). Building that took one bug:
   `trg_t` kept its value from two captures ago, and a capture that never triggered looked
   triggered. The random test found it (60.8). The fix sets `trg_t` to "not triggered" at
   every arm.

3. **Configuration and results: static while the other side reads them.** The trigger masks and
   other registers live on the link side. The link writes them only while no capture runs, so
   the capture side reads registers that can't change under it. The results (`res_start`,
   `res_n`, `res_trig`) are written one clock before `done_t` moves and then hold until the next
   arm, so by the time the link sees `done` through its synchronizer they are long stable. No
   synchronizer is needed, only constraints saying "don't time these as if they were
   synchronous" (`la/constraints/la.xdc`, not yet run through Vivado).

4. The **ring** is a two-clock block RAM: written on `clk_s`, read on `clk_h`, and read only
   after `done`.

## 60.6 The link and the names

`la_link.sv` speaks a small byte protocol at the design's baud rate (1 Mbaud on the console):

| PC sends | board answers |
|---|---|
| `i` | `I`, version, W, TSW, AW, META length, then META |
| `w a d0..d3` | `K`, or `B` (a capture is running), or `E` (no such register) |
| `r a` | `R d0..d3` |
| `a` / `f` / `h` | arm / force / halt: `K` or `B` |
| `s` | `S`, status (capturing, triggered, forced, halted) |
| `d` | `D`, N, trigger index, N entries, then an 8-bit sum |
| `x` | `K`, then give the line back to the design |

META is a string parameter set where the analyzer is instantiated, for example:

```
clk=100000000 rate=4194304 sig=cpu_addr:16,cpu_din:8,cpu_fetch:1,mce:1,pix_y:8,...
```

It is stored as a small ROM, because the synthesizer folds a constant string into lookup tables.
A 250-character string adds about 90 LUTs to the analyzer alone (1,716 -> 1,802 in the estimate). The PC reads it with `i`, so the VCD has the right names and
the right time scale (`rate` is the sample rate when `en` isn't every clock). The probe wiring
and the names live on the same few lines of the board top, and the console test checks that
they agree (60.8).

## 60.7 Sharing the USB-UART

The console loads cartridges over the USB-UART. The language model chats over it. The board has
one USB serial port. The analyzer could get its own pins and a second USB-serial adapter, but
that is one more thing to buy and plug in. Instead it sits between the pins and the design's
own UART:

```
 PC ──USB── FTDI ── UART_TXD_IN ──► la_link ──► la_rxdelay ──► design's UART receiver
                    UART_RXD_OUT ◄── mux ◄──────────────────── design's UART transmitter
                                      ▲
                                      └── la_link's transmitter (when the analyzer owns the line)
```

Normally the design owns the line and the analyzer only listens. To take the line, `la.py` sends
a **serial break**: it holds its transmit line low for 5 ms, at least 20 bit times. No byte can
do that, because a byte's stop bit is always high, after at most 9 low bit times. pyserial
supports it on Windows and Linux (`send_break`). When the break ends, the analyzer owns the line.
The design's transmitter is cut off and its receiver sees an idle line. `x` gives the line back,
but only once the design's transmitter has been quiet for 11 bit times, so the PC never sees
half of a design byte. If the design never goes quiet, the line goes back after a timeout anyway.
A new break cancels a release that is still waiting, so a PC that reconnects during that wait
keeps the line (the review found the old release firing in the middle of the new session).

**Hiding the break from the design.** A break looks like a 0x00 byte with a bad stop bit, then
garbage. Most UARTs drop the bad byte. But when the line goes high again in the middle of a
frame, the receiver can assemble a *valid-looking* byte. The first version tried to hold the
design's receive line high from 9.75 bit times into any low. That leaves a quarter-bit window
that depends on the design's UART and its baud error, and the test caught the design dropping
two frames per break. The final version, `la_rxdelay.sv`, *delays* the design's receive line by
10 bit times. It keeps the line's edges as time stamps in a 16-entry FIFO, about 100 flip-flops.
When a falling edge reaches the output, the circuit already knows whether the line has stayed
low for 10 bit times since. A byte can't do that, so a low that long must be a break, and the
output simply stays high through it. The design never sees the break at all. Its bytes arrive
10 µs late at 1 Mbaud, which no protocol notices.

A board switch can also give the analyzer the line (SW15 on the console, the `own_sw` input).

## 60.8 Testing it

The analyzer is a debugging tool, so it has to be right: a wrong waveform is worse than none.
The tests (`make -C la test`, about 7 minutes) drive it with **the real PC program**:
`la.py`'s `SimTransport` talks to the Verilator bench over a TCP socket instead of a COM port
(`la/dv/tb/la_sock.c`, a DPI-C bridge where 0xFE 0x01 means "send a break").

- **Random captures vs a reference model.** `la/dv/la_ref.py` is written from the spec in
  60.2-60.4: comparators, sequences, counts, RLE, delta overflow, pre-trigger fill, force and
  halt. The bench logs every sample the capture state machine saw (its stage 2, with force and
  halt events), and the model, run on that log with the same settings, must produce every dump
  entry and trigger index exactly. Three benches use three clock pairings: capture clock 7.3,
  3.1 and 37 ns against a 10 ns link. They use small rings, a 6-bit delta so repeats happen
  often, 24- and 40-bit probes, and a random sample enable. They run 85 random captures with
  random triggers (values, wildcards, edges, A then B, counts), random PRE, DIV, RLE, ignore
  sets, the external trigger, forces and halts. That is how the stale-`trg_t` bug of 60.5 was
  found.
- **Protocol.** Writes refused while capturing, a second arm/force/halt refused, the read-only
  register, an unknown register, an unknown command, PRE clamped to the ring.
- **Sharing.** An echo "design" shares the line. Its bytes get through before the takeover and
  after the release, and it receives exactly the bytes sent to it: the break never reaches it.
  In a second run the design chatters `abc` every 30 µs. What the PC hears after the release
  starts at a group boundary (only the tail of a group in progress may come first) and is whole
  groups after that.
- **Inside the console** (`test_gb_console`). This is the board top with `LA=1`, 64 probes and
  4096 entries, at 100 MHz and 1 Mbaud. The console's own loader answers `R` before the takeover
  and after the release. Two captures run in between: the VBlank vector fetch (1024 samples
  before it, 3071 after), and 28 frames compressed around the third frame start. Both must equal the
  reference model run on samples the bench rebuilds from the **console's own signals**, placed
  where the chip's META says each name sits. So the wiring, the names, the `ce` sampling and the
  pipeline are all checked end to end. The VCD has every name and 238,419 ps per sample (1 /
  4.194304 MHz).
- **Do the tests catch bugs?** Four planted bugs each made a test fail: an inverted edge compare,
  no repeat entry on delta overflow, a dump reading one address late, and the break no longer
  removed from the design's line. The overflow bug got through at first, because the random
  probes rarely stayed quiet for 63 samples. The share bench now makes one group change rarely,
  and the test asks for at least two overflow repeats. Random captures end after a wait timed
  by the PC, so on a slower machine they could all stop before a repeat; one capture of the rare
  group alone now always runs until the ring is full, so the repeats don't depend on host speed.

## 60.9 Size and timing (estimates, no Vivado)

From the open-source flow of guide 31 (Yosys LUT counts run about 20% high):

| | LUTs | FFs | RAMB36 | worst analyzer path |
|---|---|---|---|---|
| `la` alone, W=64, 4096 entries (`la/scripts/est.sh`) | 1,716 | 1,355 | 9 | 6.9 ns raw / 6.0 est |
| console, LA=0 | 4,413 | 1,802 | 76 (+9 RAMB18) | - |
| console, LA=1 | 6,180 | 3,151 | 85 (+9 RAMB18) | 7.7 ns est |

Most of the flip-flops are the seven 64-bit configuration registers (448) and the pipeline.
The block RAM is 4096 x 80 bits = 9 RAMB36 (4096x9 each). The Artix-7 100T has 135.

The first estimate found a 10 ns path: the command parser's decode, behind the "ignore bytes
just after a break" compare and the ownership logic, all in one clock. A register on the
received byte (`rx_dq`) and on the quiet flag cut it to 7.4 ns, and the protocol is slow enough
that one extra clock costs nothing.

One path is longer: console signals into the analyzer's stage 1, 13.1 ns est. In the console
every signal comes out of the 4-clock multicycle region (guide 59.6), and stage 1 loads only on
`ce`, so it gets the same 4 clocks. `gb/constraints/nexys_a7_gb_la.xdc` says so. In a design
without such a region, put registers in front of the probes if they come from deep logic.

**Unconfirmed on hardware:** Vivado timing and resources for `-la 1`, the constraints in
`la/constraints/la.xdc`, a real break from pyserial on Windows through the FTDI chip, and GTKWave
opening a capture from the board.

## 60.10 Adding it to another design

```systemverilog
la #(.W (32), .AW (11), .DIV (100), .SHARE (1),
     .META ("clk=100000000 sig=state:4,valid:1,ready:1,addr:26")) u_la (
    .rst_n (CPU_RESETN), .clk_s (clk), .probe ({addr, ready, valid, state}), .en (1'b1),
    .trig_in (1'b0), .trig_o (), .armed (), .trged (), .clk_h (clk100),
    .pin_rxd (UART_TXD_IN), .pin_txd (UART_RXD_OUT),   // the board pins
    .dsg_rxd (my_uart_rx), .dsg_txd (my_uart_tx),     // what the design's UART used to get
    .own_sw (1'b0), .owner ());
```

Add `la/rtl/la.f`'s files to the build. If `clk_s` isn't `clk_h`, read `la/constraints/la.xdc`
too. Keep W to what you need: in the console build each probe bit costs about 20 flip-flops
(seven configuration bits, the pipeline copies, the link's registers) plus block RAM width. Use `--rle` and `--ignore` to stretch the
window.

## Try this

1. Run `make -C la test` and open `la/dv/build/gb/frames.vcd` in GTKWave. Find the frame pulse
   and watch `pix_y` count lines. Why are the entries 456 samples apart? (Look up how long one
   picture line takes in T-cycles.)
2. Capture "the CPU writes to the sound registers": `cpu_addr==0xFF1x` will catch reads too.
   What would you need in the probes to tell writes from reads?
3. Add a third comparator mode, "A and not B in the same sample". Which lines of `la_core.sv`
   change, and what would you add to `la_ref.py` so the random test checks it?
4. The ring stores TSW+W bits per entry even with RLE off, when `delta` is always 1. Make TSW=0
   a legal parameter. What does the PC program have to assume then?
5. Put the analyzer in the language-model build on `ui_clk` and watch the matrix engine's DDR2
   requests. Which constraints from `la/constraints/la.xdc` matter there, and why?
