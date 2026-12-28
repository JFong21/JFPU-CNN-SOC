# 46. A tiny language model: a transformer writing Shakespeare on the SoC

Most earlier guides ran convolutional networks: a picture goes in, a label or some boxes come out.
The networks behind chat programs are a different shape, **transformers**, and they do a
different job: given some text, guess the next character (or word piece), add it, and guess
again. This guide puts a very small one on the SoC. It has 820,608 parameters (a chat model has
a million times more), it was trained here on the complete works of Shakespeare for 25 minutes
on four CPU cores, and it writes this, in simulation, out of the UART pins:

```
JULIET:
But with her love a thing watch. Your least repose
sent to such be a pursued steed with king,
Yet conveyable away the wit
```

Not Shakespeare, but clearly trying. The point of the guide is the machine underneath: why a
language model stresses hardware differently from a CNN, why that makes the right accelerator
a **matrix-vector engine** and not the systolic arrays of guides 16 and 17, and how to make every
number on the chip an integer while the text stays character-for-character equal to a PC
running the same arithmetic.

Files: `llm/ml/` (model, training, export to int8), `llm/model/llmint.py` (Python integer
model, quality numbers), `llm/model/llm_ref.c` (PC reference), `fw/llm_model.h` (the model in
integer C, shared by the firmware and the PC reference), `fw/llm.c` (firmware),
`llm/rtl/mve.sv` (the engine), `llm/dv/test_mve.py` (block tests), `formal/mve/` (proof),
`llm/dv/llm_soc_test.py` (the full-SoC test). `make llm-test`.

## 46.1 What the model computes

The text is a list of characters; the vocabulary is the 65 different characters in the
training text (letters, punctuation, space, newline). For each new position the model:

1. Looks up two learned vectors of 128 numbers, one for the character (**token embedding**) and
   one for the position (**position embedding**), and adds them: this is `h`, the *residual
   stream*.
2. Runs 4 **blocks**. Each block has two halves, and each half reads a normalised copy of `h`
   and adds its answer back into `h`:
   - **Attention.** Multiply `x` by three 128x128 matrices to get a query `q`, a key `k` and a
     value `v` (each split into 4 *heads* of 32). Keep `k` and `v` for every earlier position
     (the **KV cache**). Score this position's `q` against every stored key (dot products),
     turn the scores into weights with **softmax** (`e^s / sum e^s`), and average the stored
     values with those weights. One more 128x128 matrix mixes the heads.
   - **Feed-forward.** Multiply by a 512x128 matrix, set negatives to zero (**ReLU**), multiply
     by a 128x512 matrix.
   - The normalisation is **RMSNorm**: divide the vector by the root of its mean square, then
     multiply each element by a learned gain.
3. Normalises `h` once more and multiplies by a 65x128 **head** matrix: 65 scores (*logits*),
   one per character. Softmax with a *temperature* of 0.8 turns them into probabilities, and a
   random number picks the next character.

Counting multiplies: per block 3x128x128 + 128x128 + 2x512x128 = 196,608, times 4 blocks, plus
the head's 8,320: **794,752 multiplies per character**, each with a different weight. The
attention scores add only (position x 128) per block, small next to that while the context is
128 characters.

The model is trained in PyTorch (`llm/ml/train.py`, AdamW, 5000 steps of 48 windows of 128
characters, dropout 0.15). On the last 10% of the text, which training never saw, it scores
**2.21 bits per character**: on average it gives the right next character a probability of
2^-2.21, about 1 in 4.6. (Guessing uniformly from 65 characters would be 6.0 bits.)

## 46.2 Why not the systolic array

The detector accelerator (guides 9, 17) is a grid of multipliers that reuses each weight many
times: a 3x3 filter weight multiplies every pixel of a feature map. A language model generating
one character at a time has no such reuse. Each weight is read once per character, multiplied
by one number, and is not needed again until the next character. That makes this a
**matrix-vector** product (one vector), not a matrix-matrix product (many vectors), and its
speed is set by how fast weights arrive, not by how many multipliers there are.

The weights (795 KB as int8) don't fit in the FPGA's 607 KB of block RAM next to everything
else, so they live in the DDR2 chip (guides 22, 37). The DDR2 controller hands out 128-bit words at
81.25 MHz, which at the SoC's 100 MHz is at most **0.81 words per clock, 13 bytes**. So:

| design | multiplies per clock | weights it needs per clock | limited by |
|---|---|---|---|
| core alone (nn.mac, guide 38) | ~1 | 1 byte | the core |
| 16 lanes, one 16-byte word | 16 | 16 bytes | **DDR2 (13 bytes)** |
| 16x16 systolic array | 256 | 256 bytes (batch 1) | DDR2: 95% of it idle |

16 multipliers already use up the memory; a bigger array would be bigger for nothing. A best
case for the engine: 795 KB / 13 bytes = 61,000 clocks per character, 1,600 characters per
second. (A systolic array would earn its place when the model serves many users at once,
batching many vectors against the same weights: that is what data-centre chips do.)

## 46.3 The engine: `mve`

`llm/rtl/mve.sv` sits in slot 8 (`0x1800_0000`) of the `LLM=1` build, on the accelerator side
of the DDR2 arbiter (the CPU's caches keep priority, guide 37). It has three buffers: X (4 KB
of int8 input vectors), Y (1024 int32 results) and M (8192 16-bit row multipliers, the whole
model's). The CPU writes BASE, STRIDE, ROWS, COLS, XOFF, YOFF and an op, and the engine:

- **MATVEC:** for each row, reads COLS/16 words starting at BASE + row x STRIDE, multiplies 16
  bytes by 16 bytes of X each clock (16 products, then a tree of adders, pipelined), sums the
  row, and writes Y. Up to 48 reads are in flight, so the DDR2's 30-clock latency is hidden; a
  512x128 matrix measured 0.74 words per clock in the block test, close to the 0.81 limit.
- **Requantize in hardware (SCALE):** the int32 sum is turned straight into the next layer's
  number format with the row's multiplier from M (46.4), optional ReLU, and the largest |Y| is
  kept in MAXABS. Without this the core did it for every element, and that cost more than the
  products.
- **STORE:** writes bytes of X to DDR2 at a stride: how the KV cache is filled (46.5).
- A bad configuration (misaligned, too big for a buffer, zero) starts nothing and sets ERR.

More detail is in the comments at the top of `mve.sv`; the registers are listed at the
top of `fw/llm.c`.

## 46.4 Everything in integers

The SoC has an FPU now (guide 43), but its build reaches ~75 MHz, a float multiply-add is ~13
core cycles, and the result would not be bit-identical to a PC in all cases. Instead every
number on the chip is an integer with an agreed scale, and `fw/llm_model.h` is written once and
compiled both for the core and for the PC, so the two must agree exactly.

- **Weights:** int8 per matrix row, `w = round(127 x w_float / max|row|)`. Each row keeps its
  own scale (`llm/ml/export.py`). This alone costs almost nothing: 2.2121 vs 2.2119 bits/char.
- **The residual stream `h`** is int32 in Q16 (value x 65536).
- **Vectors going into a matrix** are int8 with one scale per vector (dynamic quantization):
  find max|x|, scale so it becomes 127.
- **Requantize:** a row sum is (int8 x int8) summed, times (row scale x vector scale). The row
  scale is stored as a 15-bit multiplier `M` with a shift shared by the whole matrix; the vector
  scale is a 16-bit `A` per call. `y = (mulh(sum << 7, (A x M) << 1) + round) >> k`, where
  `mulh` is the top 32 bits of a 64-bit product (one RISC-V instruction, and the engine does the
  same in two DSP stages).
- **exp** for softmax: `e^s = 2^(s x log2 e)`; the whole part is a shift, the fraction comes from
  a 257-entry table of 2^(-k/256) (`fw/llm_exp2.h`). Scores are made <= 0 first by subtracting
  the largest, so nothing overflows.
- **RMSNorm:** an integer square root (`llm_isqrt`) and one 32-bit reciprocal per vector, then
  one multiply per element.
- **Sampling:** a xorshift random generator with a fixed seed, so a run is repeatable.

The result (`python3 llm/model/llmint.py eval`, 200 held-out windows): float model 2.2119,
int8 weights 2.2121, the SoC's integer arithmetic **2.2110 bits per character**, and the
same top character as the float model 98.5% of the time. Quantization loss: none measurable.

`python3 llm/model/llmint.py evalint 200` repeats the integer figure without torch or the
checkpoint, from the committed image (`mem/llm/model.hex` + `fw/llm_params.h`) and the text
from `llm/ml/get_data.sh`: 2.2110 again. It also prints the largest value each 32-bit step
saw. The tightest is the residual stream going into RMSNorm, 2^20.8, where the fast 32-bit
products are exact up to 2^22; `llm_norm_in` switches to 64-bit products above that rather than
wrapping silently (the PC reference and the Python model would wrap the same way, so the text
comparison could not catch it).

One bug worth retelling: the first integer version scored 6.8 bits/char, worse than guessing.
Every function was "right"; one attention score was missing a `/65536` (Q16 times Q16 is Q32).
With random weights the text still looked plausible, so the trained model, and a quality
number, was the test that found it. A Python mirror (`llmint.py`) of the C helped: it printed
every intermediate vector next to the float model's.

## 46.5 The KV cache layout

The keys and values of every earlier position live in DDR2 (128 positions x 128 numbers x 4
layers x 2 = 128 KB, int8). The layout is chosen so attention is two more matrix-vector
products for the engine:

- **Keys as rows:** K[layer][position][128]. Scores for one head = MATVEC over rows 0..pos,
  32 columns at the head's offset: `q . k_j` for every j.
- **Values as columns (transposed):** VT[layer][128][position]. After softmax, the
  probabilities are quantized to int8 in X and the weighted average for every output element is
  MATVEC over rows of VT: `sum_j p_j v_j`.

STORE writes this position's new key as one row (stride 1) and its new value as one column
(stride 128, one byte per row of VT); the engine merges neighbouring bytes into one 16-byte
write where it can.

## 46.6 Where the time goes (Amdahl's law)

`fw/llm.c` prints cycles per character; built with `-DLLM_PROF` it also prints a cycle count
per part. The progression while building it (60 characters, untrained weights):

| version | cycles per character |
|---|---|
| float firmware, engine for products | 920k |
| integers everywhere | 649k |
| `mulh` instead of 64-bit C arithmetic, fewer copies | 533k |
| requantize in the engine (SCALE) | 401k |

The engine itself is busy only about 80k cycles per character. Everything else is the core
doing per-element work: norms, the softmax, quantizing vectors, writing X. This is **Amdahl's
law**: speeding up the products 10x helps only the part they were. The next speed-ups would be
the engine reading Y straight into X (no core copy), and a hardware softmax.

## 46.7 Results

`make llm-test` (about 4 minutes) builds the PC reference, runs the SoC simulation until the
128-character context is full, reads the text off the UART pins through a pseudo-terminal, and
compares it to the reference: **identical, all 121 characters**. Then it runs again with every
product on the core (switch SW0) for 16 characters: the same text, slower.

| at 100 MHz, trained model | cycles per character | characters per second |
|---|---|---|
| matrix engine, whole context (positions 8-127) | 527,161 | **190** |
| matrix engine, first 16 characters | 389,184 | 257 |
| software only (core + nn.mac), first 16 characters | 3,702,196 | 27 |

(Guide 58 made every CPU read of the engine and of the block-RAM peripherals one cycle slower,
for 100 MHz: before it these were 520,794 and 383,621 cycles, 192 and 261 characters/s.)

The engine makes it 9.5x faster on the same characters (compare 257 with 27, not 190: the
software-only run stops after 16 characters, where attention is still short). Later characters
are slower because attention grows with the context.

Two things to know about these numbers. The software-only run is the core as built: its weights
come through the 4 KB data cache with one miss in flight, so roughly half of its time is
waiting on DDR2, not computing (an estimate: ~51k line misses a character at ~30-40 clocks
each); the engine keeps 48 reads in flight.
And the DDR2 here is the simulation model (`rtl/ddr/mig_ui_model.sv`: 20-clock read latency,
row misses, refresh every 7.8 us, one burst per ui_clk), which is a little kinder than a real
MIG on a long read stream (real controllers lose another ~10%). Since the engine is busy only
~15% of the time, that would cost the board about 2%. No errors were reported (ERR never set), and the engine moved
7.0 million DDR2 words for 128 characters.

## 46.8 Checking it

- **Block tests** (`llm/dv/test_mve.py`, 12 tests, Verilator): random shapes, strides 0..any,
  random DDR2 refusals, 1 or 3 reads in flight, extreme values, STORE merges, the KV-cache
  sequence, every bad configuration, a reset with reads in flight, random requantization against
  the same formula the firmware uses.
- **Proof** (`formal/mve/`, k-induction, small buffers): commands to DDR2 are held until
  taken, at most MAXF reads in flight, a MATVEC asks for exactly its words in order, writes each
  Y once in order and ends with nothing in flight. Four deliberately broken copies
  (`formal/mutate.py mve_*`) all fail the proof.
- **System:** `make llm-test` (LLM-07 in `docs/testplan.md`), and the quality numbers above
  (LLM-08).

## 46.9 Does it fit the Nexys A7, at 100 MHz?

`study/timing/llm/run_mve.sh` puts the engine alone through Yosys and the path estimate of
guide 31 (results in `study/timing/results/mve_stat.txt` and `mve_paths.txt`):

| | engine (`mve`) | Nexys A7 (XC7A100T) |
|---|---|---|
| LUTs (Yosys, ~20% high) | ~1,800 + 32 shift registers | 63,400 |
| flip-flops | 1,330 | 126,800 |
| DSP48 | 21 | 240 |
| block RAM (36 Kb) | 7 (X 1, Y 1, M 4, +1) | 135 |
| worst path, estimated | **7.0 ns** | 10 ns at 100 MHz |

The first version estimated **14.0 ns**. Two paths were too long, and both are worth knowing:

- The **configuration check** at GO compared six 32-bit registers against limits and each
  other (`xoff <= 4096 - cols` and so on) and steered the state machine in the same clock. Now
  `op_ok` is registered and the decision is taken one clock after GO. That is only safe if the
  registers can't change in the clock in between, so BUSY is already 1 in it (`go_q`).
- The **last requantize step** did the rounding add, a variable arithmetic shift, ReLU, an
  absolute value and the MAXABS compare in one clock. One more pipeline stage (`y7`) splits it.
  A MATVEC takes one more clock in total, nothing else changes.

Both changes went through the block tests, the proof (its pipeline identity gained one term)
and the full-SoC text test again, and the text did not change.

The rest of the LLM build is the small MNIST SoC plus 256-set caches (guide 37 measured about
+3k LUTs for them) and the DDR2 controller, far from the board's limits. This is an estimate
from synthesis only: neither Vivado's placed timing nor the board has been run. Guide 47 adds
the board top, a loader that sends the model into DDR2 over the UART, and a PC chat program,
with the whole board build's estimate; Vivado and the board are LLM-09, still open.

## 46.10 Try it

```
bash llm/ml/get_data.sh                  # Tiny Shakespeare (public domain), checked by sha256
python3 llm/ml/train.py                  # ~25 min on 4 cores -> llm/ml/build/model.pt
python3 llm/ml/export.py                 # -> mem/llm/model.hex + fw/llm_params.h (committed)
python3 llm/model/llmint.py gen 200      # the integer model writes 200 characters
python3 llm/model/llmint.py eval         # float vs int8 vs integer, bits per character (torch + checkpoint)
python3 llm/model/llmint.py evalint      # the integer model alone from the committed image, + 32-bit headroom
make llm-test                            # the SoC writes the same text (~4 min)
make -C llm test                         # engine block tests
make -C formal mve/mve.sby:prove
```

Things to try: change the temperature in `llm_sample` and watch the text get duller or wilder;
train a model with 8 layers (it still fits DDR2) and see what the time per character does;
make the engine skip the core copy between layers and measure Amdahl again.
