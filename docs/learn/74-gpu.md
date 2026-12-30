# 74. A programmable graphics processor (SIMT GPU)

`gpu/` turns the Nexys A7 into a small programmable GPU. You write a **shader**: a short
program that says what colour one pixel should be. The PC compiles it, sends it over the
USB-UART, and the FPGA runs it once for every pixel of a 320 x 240 picture, 60 times a second,
on VGA. Out of reset it runs a built-in demo; the switches pick the effect:

![The demo's effects, rendered by the bit-exact model](img/74-gpu-effects.png)

*Plasma, a zooming Mandelbrot set, a Julia set, moving rings, a rotozoomer, and a "divergence
map" that shows how busy each warp was (red: the pixels that kept their warp waiting).*

What you'll meet:

- **SIMT** (single instruction, multiple threads): how a GPU runs thousands of copies of one
  program, 16 at a time, with one instruction fetch for all 16
- **warps**, lanes, and why neighbouring pixels share a warp
- **branch divergence**: what happens when some threads of a warp take an `if` and some don't,
  and the hardware **reconvergence stack** that brings them back together
- loops whose threads leave at different trips, and threads that end early
- a barrel of 8 warps that hides every pipeline latency with no forwarding or hazard logic
- a tiny shader language and its compiler, written in Python
- a formal proof by k-induction that no thread ever runs an instruction out of order, skips
  one, or is left behind

How it differs from the rest of this repository: the 3D unit of guide 39 is a fixed-function
rasterizer (it can only draw triangles); the ray tracer of guide 71 is a fixed-function
pipeline for one algorithm; the many-core chip of guide 66 has 16 CPUs, each with its own
program counter; the vector unit of guide 54 is one CPU with wide registers, where the
program handles masks itself. Here one program counter drives 16 lanes, and the *hardware*
handles divergence, so each thread is written as if it ran alone.

## 74.1 One program, one pixel

A shader for this GPU looks like this (`gpu/shaders/demo.gsl`, the plasma effect):

```c
fix ft = fix(t) * 0.004;            // t: frame number
fix u  = fix(x) * 0.005;            // x, y: this thread's pixel
fix v  = fix(y) * 0.005;
fix p  = sin(u + ft) + sin(v * 1.3 - ft * 0.7) + sin((u + v) * 0.7 + ft * 1.3);
pix(rgbf(0.5 + sin(p) * 0.5, 0.5 + sin(p + 0.33) * 0.5, 0.5 + sin(p + 0.67) * 0.5));
```

There is no loop over pixels: the hardware starts one **thread** per pixel, and each thread
reads its own `x` and `y`. That is the GPU programming model. The program is the same for
every thread; only the data differs.

The language (`gpu/model/gpc.py`) has two types: `int` (32-bit integer) and `fix` (Q16.16
fixed point: 16 integer bits, 16 fraction bits, so 1.0 is 65536). It has `if`/`else`,
`while`, `for`, `return` (the thread ends), `?:`, `uniform` variables (in constant memory, so
the PC can change them while the picture runs) and `const` arrays (palettes). `sin`/`cos`
use a 512-entry table in constant memory. Special values: `x`, `y`, `t`, `sw`, `btn`, `lane`,
`warp`, `width`, `height`. `/` and `%` take only a constant power of two and round down (a
shift and a mask), unlike C: `-7 / 2` is -4 and `-7 % 2` is 1.

## 74.2 Warps and lanes

Fetching and decoding an instruction costs about as much logic as executing it. A CPU pays
that cost for every operation. A GPU pays it once for many threads: it groups threads into
**warps** (16 here) and runs one instruction for all 16 at once on 16 **lanes**. Each lane
has its own registers and its own ALU; they share the program counter, the instruction
memory and the decoder.

```
       instruction memory ---> decode ---+----+----+--- ... ---+
       (one fetch per warp)              |    |    |           |
                                       lane0 lane1 lane2 ... lane15
                                       regs  regs  regs      regs
                                       ALU   ALU   ALU       ALU
       pixel:                        (x,y) (x+1,y) (x+2,y)  (x+15,y)
```

A warp here is 16 neighbouring pixels of one row (a **block**). Neighbours are chosen on
purpose: neighbouring pixels usually take the same path through the program (both inside the
Mandelbrot set, or both outside), which matters for 74.4.

## 74.3 The instruction set

32-bit instructions, 16 registers per thread (r0 always reads 0), absolute branch addresses:

| format | fields | instructions |
|---|---|---|
| R | op rd rs1 rs2 sh | `add sub and or xor sll srl sra slt sltu min max seq`, `mul rd, rs1, rs2, sh` = (rs1 * rs2) >> sh, the full 64-bit product (fixed point in one instruction) |
| I | op rd rs1 imm18 | `addi andi ori xori slli srli srai slti`, `ld rd, imm(rs1)` from constant memory |
| U | op rd imm22 | `lui rd, imm` = imm << 10 |
| B | op rs target reconv | `bz rs, target, reconv` / `bnz`: branch, **and say where the paths meet again** |
| | | `spr rd, x` (special register), `pix rs` (this thread's colour, RGB444), `exit` |

The unusual part is the branch: besides the target it carries a **reconvergence address**, the
first instruction that both paths of the branch are sure to reach (the immediate
post-dominator, in compiler terms). The compiler knows it: for an `if`/`else` it is the
instruction after the `else` block. The hardware needs it for 74.4.

The assembler (`gp_asm.py`) adds `li`, `mv`, `j`, `nop`, `.equ` and `.data`. The compiler's
output for the demo is in `gpu/mem/demo.s` (401 instructions).

## 74.4 Divergence and reconvergence

What if the threads of a warp disagree at a branch? Say threads 0 and 2 have `c` true and
threads 1 and 3 have it false (4 threads to keep the picture small):

```
  0: bz  c, 3, 5      if (c) {          false -> 3 (else), the paths meet at 5
  1:   ...               then-part
  2:   j 5            } else {
  3:   ...               else-part
  4:   ...            }
  5:   ...            after
```

There is only one program counter, so the warp runs the two paths **one after the other**,
with the other threads switched off. Each warp has an **active mask** (which threads run the
current instruction) and a small stack. At the split the hardware does this:

| step | pc | active | rpc (where this path ends) | stack (top last) |
|---|---|---|---|---|
| before | 0 | 0 1 2 3 | none | (empty) |
| split at 0 | 1 | 0 . 2 . | 5 | {5, 0 1 2 3, none} {3, . 1 . 3, 5} |
| 1, 2 run for threads 0, 2 | 5 | 0 . 2 . | 5 | same |
| pc == rpc: pop | 3 | . 1 . 3 | 5 | {5, 0 1 2 3, none} |
| 3, 4 run for threads 1, 3 | 5 | . 1 . 3 | 5 | same |
| pc == rpc: pop | 5 | 0 1 2 3 | none | (empty) |

Two entries are pushed at the split:

- the **join entry** {5, all four threads, the old rpc}: when everyone has arrived at 5, the
  warp continues from there with every thread, as before the branch
- the **waiting path** {3, threads 1 and 3, rpc 5}: the else-part, to run once the then-part
  reaches 5

and the warp goes on with the fall-through path (threads 0 and 2) until its pc equals its rpc.
Then it pops. That is the whole mechanism (`gpu/rtl/gp_simt.sv`, about 40 lines of logic).
A few cases make it complete:

- **all threads agree**: no push, the branch is just a jump (or not). Most branches in a
  shader are like this, and then divergence costs nothing.
- **a path that is already at the join** (an `if` without `else`: the false side's target is
  the join): only the join entry is pushed, the other threads simply wait in it.
- **the join is the same as the current rpc** (an `if` at the very end of an enclosing block):
  no join entry is needed, the enclosing one already gathers everyone.
- **loops**: `while (cond)` compiles to a test at the top, `bz cond, out, out`. Threads that
  leave go to `out`, which is the join, so they wait in the join entry while the others go
  round again. On the next trip the join is the current rpc, so nothing more is pushed; the
  stack doesn't grow with the trip count. When the last thread leaves, the warp is at its rpc
  and pops: everyone continues after the loop.
- **`exit`** (or `return`): the active threads die (their bit in `alive` clears). A popped
  mask is ANDed with `alive`, so a dead thread never comes back.
- **too deep**: the stack has 16 entries per warp; an `if`/`else` needs at most 2, an `if` or
  a loop 1. The compiler checks nesting depth at compile time; if a hand-written program
  overflows anyway, the warp is killed and error bit 1 lights the top LEDs (until the next `G` or BTNC, so
  an error in a single frame stays visible).

The cost of divergence is time: while one path runs, the other threads' lanes do nothing.
The status words count it: `lane-instructions / instructions` is the average number of threads
doing useful work per instruction, out of 16. For the Mandelbrot zoom it is 15.6; for the
Julia set, where neighbouring pixels escape after very different counts, 12.9. The LED bar
shows this number live, and effect 5 draws it.

## 74.5 The machine: a barrel of 8 warps

One warp issues an instruction, then waits 7 clocks before its next one, while 7 other warps
take their turns: clock c belongs to warp slot c mod 8. A pass through the pipeline is 8
clocks, so a warp's result is written back before it issues again:

```
  P0  issue: pick launch / finish / pop / execute for this slot; read instruction memory
  P1  decode; read the stack top
  P2  operands from the register files
  P3  16 lanes compute (ALU, branch condition, multiply starts, constant address)
  P4  warp state update (gp_simt), stack pushes, pixel staging, block finish
  P5..P7  multiply finishes, result written to the register file
```

This is the barrel trick of guide 71 again: with as many warps as pipeline stages there are
no hazards to detect, no forwarding paths, and no stalls. A warp's turn can be one of four
kinds:

- **launch**: take the next block of 16 pixels, pc 0, all 16 threads active
- **execute** the instruction at pc
- **pop** the stack (the active path reached its rpc, or no thread is active)
- **finish** (no live thread, stack empty): write the block's 16 staged pixels to the
  framebuffer as one 192-bit word, then launch the next block

Memories: each lane has 2 copies of its register file in block RAM (two read ports: rs1, rs2;
8 warps x 16 registers), its own copy of the 1024-word constant memory (so 16 lanes can look
up 16 different table entries in one clock), 2048 words of instruction memory shared by
everyone, and a 16-entry stack per warp in LUT RAM, in two banks so that the two pushes of a
split happen in one clock. The framebuffer holds two 320 x 240 RGB444 pictures in block RAM
(4800 words of 192 bits each, kept as an 8192-word and a 1408-word memory: one 9600-word
memory made Vivado use 16K x 2 block RAMs, 96 RAMB36 for 51 RAMB36 of bits). The GPU draws
into one while VGA shows the other at 640 x 480 (each pixel doubled), and swaps them at
vertical blanking.

Peak speed at 100 MHz is 16 thread-instructions a clock, 1.6 billion a second. The plasma
takes 418 k clocks (4.2 ms, so 60 frames a second with room to spare); the Mandelbrot zoom
2.83 M clocks (28 ms: 30 frames a second); the Julia set 1.16 M.

## 74.6 Loading programs and talking to the PC

`gpu/host/gp_load.py` compiles a `.gsl` file (or assembles a `.s`) and sends it at 1 Mbaud:

```
python gpu/host/gp_load.py my.gsl --port COM6                 compile, load, run
python gpu/host/gp_load.py gpu/shaders/demo.gsl --port COM6 --set zoomspeed=3
python gpu/host/gp_load.py --port COM6 --stat                 frame time, divergence
```

The protocol (`gp_load.sv`) is five commands: `I` addr count words (instruction memory; halts
the GPU), `C` addr count words (constant memory, live: this is how uniforms change while the
picture runs), `G` start from frame 0 (and clear the error bits), `H` halt, `Q` status (8 words). Each but `Q` answers
`K`, so the PC knows a chunk arrived; a command cut off for 10 ms is dropped, so a cable pulled
mid-load can't leave the loader waiting forever.

On the board: SW2..SW0 pick the demo effect, SW15 pauses the animation, BTNC restarts from
frame 0, the other buttons are the program's `btn`. The 7-segment display shows frames per
second and milliseconds per frame; the LED bar shows threads active per instruction (all 16
lit: no divergence).

## 74.7 How it's checked

The usual chain of this repository, from model to pins:

- `gp_model.py` is the specification: it runs a program the way the RTL does, clock for clock
  (the barrel, the pass kinds, the stack), so the RTL must produce the same picture *and* the
  same clock count, instruction count, lane count and pop count.
- `gp_ref.py` is a second model written to know nothing about warps: it runs each thread on
  its own, one instruction after another, and ignores the reconvergence addresses. Any
  program must give the same picture on both. This is the check that divergence handling is
  invisible to the program.
- `gp_gen.py` writes random structured programs (nested ifs, loops with per-thread trip
  counts, exits inside divergent code) and deliberately deep ones that overflow the stack.
- `make -C gpu model` (233 tests): every instruction against Python on edge values, 150 random
  programs warp model == per-thread model, the compiler's programs, its error messages.
- `make -C gpu test` (17 tests): the core in Verilator against the model: every ALU
  instruction on all 16 lanes, 60 random divergent programs, odd picture sizes, stack
  overflow, undefined opcodes, stopping mid-frame, constant writes during a frame, and every
  demo effect at full width.
- `make -C gpu board` (7 tests): the whole board top with only its pins driven. The demo at
  power-up captured off the VGA pins; a program loaded over the UART pins byte by byte;
  status words; a live uniform change; halt and go; switches, buttons, 7-segment and LEDs read
  off their pins; an error in one frame held in the status until `G`; garbage and cut-off
  commands; the 50 MHz build.
- `make -C gpu formal` (30 seconds): see below.

### The formal proof

The divergence rules are the part most likely to hide a bug that tests miss: an extra pop
in one rare nesting, a thread that comes back one path too early. `formal/gp_simt/` proves
them for every possible run, not just the ones a test happens to try. The harness drives
`gp_simt` the way the core does, one warp of 4 threads with a 6-entry stack, and lets the
solver pick every thread's branch condition on every pass.

- `prove_any`: for *any* program (every instruction's kind, target and join free), the active
  threads are live, an empty stack means every live thread is active and the warp isn't
  diverged, the stack never overflows silently.
- `prove_p1..3`: for three structured programs (if/else with nested ifs and the "both paths
  already at the join" case; a loop whose threads leave at different trips with an `exit`
  inside an `if`; two nested loops), a **shadow pc** per thread records where that thread
  would be if it ran alone. The proof shows that whenever the warp executes an instruction,
  every active thread's shadow pc is that instruction, and that a thread dies exactly when it
  runs `exit`. So no thread ever skips an instruction, runs one twice, runs one out of its
  own order, or is left behind.

These are k-induction proofs: they hold for runs of any length. Induction needs the property
to be *inductive*: a state that satisfies it must lead only to states that do. The plain
property isn't (the solver can start from a junk stack that happens to look fine for one
pass), so the harness adds what a reachable stack looks like: walking up from the bottom,
join entries open regions that nest (an inner join comes before the outer one), a waiting
path is the taken side of some branch of the program, a join entry holds every live thread of
the entries above it, and each live thread's shadow pc equals the pc of the topmost entry
that holds it. Finding these took several rounds of reading counterexamples; once they were
right, each proof takes about 4 seconds.

`python3 formal/mutate.py 4 gp_...` plants 7 bugs in `gp_simt.sv` (a popped mask not ANDed
with `alive`, an `exit` that leaves its threads active, overflow detected one entry late, a
split that keeps every thread on the fall-through path, a waiting path with the wrong join,
a pop that doesn't move the stack pointer, a split that never pushes a join entry) and checks
each proof catches its own. One planted bug turned out not to be a bug: when both paths of
a split are already at the join, dropping the taken threads from the active mask changes
nothing, because the join entry (or the enclosing one) brings them back. The proof passed,
and on reflection it was right.

## 74.8 Size and timing

Planned for 100 MHz: every block RAM read has its own pipeline stage, the multiplier is a
DSP48 with three registers, and the barrel means no path ever has to forward a result.
`gpu/scripts/build.tcl -clk_mhz 75` (or 50) builds with an MMCM if 100 MHz doesn't close.

The open-source estimate (`make -C gpu est`, guide 31) says it fits easily: about 15.7k LUTs
plus 1.6k shift-register LUTs, 4.9k flip-flops, 65 DSP48s (four per lane for the 32 x 32 ->
64-bit multiply), 73 RAMB36 + 32 RAMB18 (the two pictures need 1.84 Mbit, about 51 RAMB36; the register files
and constant memories take the rest).

The first estimate put the worst path at 10.3 ns, too slow for 100 MHz: at P4 the warp's state
was picked out of 8 slots, run through the branch rules (pc + 1 compared with the join, the
number of pushes added to the stack pointer and compared with the depth), and written back
through the 8-slot write select, all in one clock. Two changes took it to 8.45 ns without
changing a single clock of behaviour:

- everything about a branch that doesn't depend on its outcome (pc + 1, which paths are
  already at the join, how many entries it pushes, whether they fit) only needs the warp's pc,
  rpc and stack pointer and the instruction, all known a clock earlier. `gp_simt_pre` computes
  it at P3 and the core registers it; `gp_simt` at P4 only combines it with the threads'
  conditions. The formal harness wires the two together, so the proof covers the split.
- the new state and the pushes are written at P5 instead of P4. That is safe because of the
  barrel: the warp reads its state again only at its next P0, three clocks later. Each stack
  bank also got exactly one write port (the two pushes of a split always land in different
  banks), which keeps it in LUT RAM; written as two possible writes per bank, it turned into
  5,000 flip-flops.

The worst path is now the decoded instruction's delay line (8.45 ns est). nextpnr-xilinx says
about 75 MHz, but it has read 30-45% slow against Vivado on this repository.

Vivado 2023.2 (commit 0576fad, default effort): 100 MHz met with 0.445 ns to spare (hold
+0.030 ns); 13,109 LUTs (398 as memory), 8,029 flip-flops, 64 DSP48s, 93 of 135 block RAM tiles
(77 RAMB36 + 32 RAMB18). The slowest path is an instruction's immediate through a lane's ALU
carry chain into the result delay line (9 levels). The first Vivado build used 130 tiles:
the framebuffer was one memory of 2 x 4800 = 9600 words, and Vivado built it from 16K x 2
block RAMs, 96 of them for 192 bits. Split into a memory of 8192 words and one of 1408 it
takes 59. Block RAMs come in fixed shapes, so a depth just past a power of two can cost almost
double; the open-source estimate (which packs bits, not shapes) didn't see it.

## 74.9 Things to try

- Write a shader of your own: a starfield, a tunnel, a game of life (a `const` array as the
  board, read with `ld`), and load it with `gp_load.py`.
- Look at the divergence map (SW = 5) while the Mandelbrot zooms: the red warps are the ones
  whose threads loop the longest. Try a 4 x 4 square of pixels per warp instead of 16 in a
  row (change `gp_core`'s block-to-pixel mapping and the model's) and see whether the average
  threads per instruction goes up.
- Add a texture: a small picture in constant memory and an instruction that reads it with
  bilinear filtering.
- Let threads talk: a `shuffle` instruction that reads another lane's register (how real GPUs
  do reductions without memory).
