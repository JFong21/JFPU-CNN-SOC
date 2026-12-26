# 50. Learning on the chip: teaching the digit network your handwriting

Every network in these guides so far was trained on a PC and then frozen. The SoC only runs it:
the weights sit in a ROM or in DDR2 and nothing on the chip ever changes them. That is fine
until the chip meets someone whose 7s look like other people's 1s. The digit network of guides
1 to 8 gets 98.4% of MNIST's test digits right, but for one writer in eight it gets fewer than
95% right, and for the worst of them fewer than 80%.

This guide adds an optional build (`LEARN = 1`, off by default) in which the chip **trains
itself**. You draw a few digits and say what they are; an engine on the chip runs the forward
pass, works out how wrong it was, and changes the weights of the network's last layer, all in
integer hardware. Afterwards the network reads that person's handwriting better, and it still
reads everybody else's almost as well as before.

What is in it:

- an exact **integer recipe** for training (softmax, cross-entropy gradient, weight update), written
  once in Python as the spec (`learn/model/odl_ref.py`),
- the **odl engine** (on-device learning) in RTL, slot 8 of the small SoC, which runs that recipe at one
  feature per clock: 879 clocks a training step,
- the same recipe in C for the CPU alone (`fw/odl_sw.h`), so there is something to race against,
  135,000 clocks a step,
- firmware (`fw/learn.c`) that takes labelled digits over the UART, and a PC tool
  (`host/learn_digits.py`, plus keys in `host/draw_digit.py`),
- an honest look at whether it helps, over all 488 writers of a public data set, and what it forgets.

Files: `learn/model/odl_ref.py` (the spec), `learn/rtl/odl.sv` (the engine), `fw/odl.h`,
`fw/odl_sw.h`, `fw/learn.c`, `fw/learn_params.h` (generated), `learn/ml/` (data, export, the
accuracy study), `learn/dv/` (block tests, the whole-SoC test), `formal/odl/` (proof),
`study/timing/learn/run_odl.sh` (size and clock estimate), `learn/EVAL.md` (the study's table).
`make learn-test`, `make -C learn test`, `make -C formal odl`.

## 50.1 What training is, in one page

The digit network ends in one **fully connected layer** (`fc`): 400 numbers come out of the
convolutions (the *features* of the picture), and the layer turns them into 10 scores, one per
digit:

```
score[k] = b[k] + sum over i of x[i] * w[k][i]          k = 0..9, i = 0..399
```

The biggest score wins. Training means nudging `w` and `b` so that, on examples whose right
answer you know, the right score comes out bigger. Three steps do it, once per example:

1. **Softmax** turns the scores into probabilities that add up to 1:
   `p[k] = e^score[k] / sum of e^score[j]`. A score 2 above the others means a probability near
   0.88; scores all equal mean 0.1 each.
2. **The gradient.** The loss used almost everywhere is *cross-entropy*, `-log p[right]`: zero when
   the network is sure and right, big when it is sure and wrong. Its slope with respect to each
   score has a famously simple form: `g[k] = p[k] - (1 if k is the right digit else 0)`. So a
   wrong digit with probability 0.3 gets `g = +0.3` (push its score down), and the right digit
   with probability 0.6 gets `g = -0.4` (push it up).
3. **The update.** Score `k` grows with `w[k][i]` at the rate `x[i]`, so the slope of the loss
   with respect to `w[k][i]` is `g[k] * x[i]`. Step a little way downhill:
   `w[k][i] -= lr * g[k] * x[i]`, and `b[k] -= lr * g[k]`. `lr`, the *learning rate*, says how
   far.

That is **stochastic gradient descent** on the last layer. Two things make it a good fit for a
small chip:

- **Only the last layer learns.** The convolutions stay as they are (they find strokes and
  corners, which are the same for everybody). So the chip never has to run the network backwards
  through the convolutions, which would need the stored activations of every layer. The
  accelerator runs conv1 and conv2 as always and hands over the 400 features.
- **The update has the same shape as the forward pass.** Forward multiplies each feature by
  10 weights and adds; the update multiplies each feature by 10 gradients and writes 10 weights
  back. The same 10 multipliers can do both.

## 50.2 Everything in integers

The accelerator's `fc` works with int8 features `x` (0..127 after ReLU), int8 weights `w8` and
int32 sums. Training in int8 doesn't work: a typical update moves a weight by a few thousandths of
its range, far less than one int8 step, so every update would round to nothing. The usual fix,
used in real training chips too, is a **master copy** with more bits.

| number | format | why |
|---|---|---|
| `x` | int8, the features | exactly what the accelerator makes |
| `W` | int16, `W = w8 << 7` at the start | 7 extra fraction bits below the int8 step, so small updates add up; one bit of headroom above |
| `B` | int32, `B = b << 7` | the same scale as `x * W` |
| `acc` | `B + sum x * W`, exact | 33 bits needed; the engine keeps 36 |
| `score` | `acc >> 7`, saturated to int32 | with the starting weights, **equal to the accelerator's scores** |

That last line is the first check: before any training, the engine must give exactly the
scores the accelerator gives, on every image. It does (50.5).

### The softmax without floating point

`e^x` and a division per class are the expensive part. The engine uses base 2 (`e^x = 2^(x log2 e)`,
so the log2 e goes into a constant) and only ever needs `2^-u` for `u >= 0`, because it measures
every score down from the biggest one:

```
d[k] = min(amax - acc[k], 2^24 - 1)          how far below the winner
u[k] = (d[k] * KM) >> KS                     the same in log2 units, 8 fraction bits
e[k] = EXP2[u[k] & 255] >> (u[k] >> 8)        2^-u, with 1.0 = 32768
S    = sum of e[k]                            at least 32768: the winner's e is 1.0
R    = 2^34 / S                               ONE division per step
p[k] = (e[k] * R + 2^18) >> 19               probabilities, 1.0 = 32768
```

`2^-u` splits into a fraction part from a 256-entry table and a whole part that is just a
right shift. One division (a 35-step restoring divider, one bit per clock) gives `1/S`, and
then each probability is a multiply. `KM / 2^KS` holds the scale of the scores and log2 e, worked
out from the layer's quantization scales by `Hyper.from_lr`.

### The update with a multiplier and a shift

The learning rate becomes a multiplier and a shift, rounded to nearest:

```
g[k]    = p[k] - 32768 * (k == label)
gs[k]   = (g[k] * LRM + 2^(LRS-1)) >> LRS      saturated to 18 bits: a DSP48 input port
W[k][i] -= (gs[k] * x[i] + 64) >> 7            saturated to int16
B[k]    -= (g[k] * BLRM + rounding) >> BLRS    saturated to int32
```

Every rounding and every saturation is written down, so three different implementations (the
Python spec, the RTL, the C for the CPU) can be compared **bit for bit**, weights and all, after
every step. That is a much stronger check than "the accuracy looks similar": any off-by-one in a
shift shows up as a different checksum after the first step.

The learning rate (`lr = 0.003`, 10 passes over the examples) came from a sweep in float and
then in the integer model (`learn/ml/eval_writers.py`). Integer and float training land on the
same accuracy within noise.

## 50.3 The engine

```
   CPU --400 feature bytes--> sample RAM (64 slots x 512 B)
                                    |  one byte a clock
                                    v
   weight RAMs, one per class --> 10 lanes: x * W (forward) or gs[k] * x (update) --> acc[k]
   (int16, 400 deep)   ^                                                              |
                       +--- W - ((gs[k] * x + 64) >> 7), written back two clocks later
                                                                                      v
      softmax sequencer: max, 2^-u from the table, one division, p[k], g[k], gs[k], bias
```

- **10 lanes, one multiplier each.** Every clock the sample RAM gives one feature, and every lane
  reads its own class's weight for that feature. In the **forward pass** lane `k` adds
  `x * W[k][i]` to `acc[k]`. In the **update pass** the same multiplier makes `gs[k] * x[i]`,
  and the new weight goes back into the RAM through its second port, two features behind the
  read. Ten weight RAMs, 400 deep each, so each lane has its own.
- **The softmax is sequential.** Ten classes, one at a time: find the max (10 clocks), the ten
  `2^-u` (14), the division (35), the ten probabilities, gradients and bias updates (13). About
  80 clocks, next to 800 for the two passes, so there is no point making it parallel.
- **A step is `2 x 400 + 79 = 879` clocks**, exactly, every time. `FWD` (classify only, no update) is
  `400 + 76 = 476`.
- **Commands.** The firmware writes the 400 features of each example into a slot, its label into
  `LABEL[slot]`, then `CTRL = TRAIN` with a first slot, a count and a number of passes. The engine
  works through them alone and raises DONE. While it is busy it ignores CPU writes, so firmware
  can't change a weight under its feet.

Why not the accelerator's 8x8 array? `fc` on the array is fine for *inference* (it is how the
normal build runs it), but training needs the weights in a higher-precision copy that changes
every step, written back next to where they are read. Adding that to the array's tile buffers would
change the existing build. A separate small engine leaves the normal builds exactly as they were,
which was a rule for this project.

### Where it lives

Slot 8 of the small SoC (0x1800_0000, 64 KB window), the slot that the graphics unit, the NIC and the
language model engine also use, so `LEARN = 1` can't be combined with them (the build stops with a
message if you try). The build also has a bigger image ROM: the 100 test images plus 30 **rehearsal
digits** from MNIST's training set (50.4).

## 50.4 The firmware and the protocol

`fw/learn.c` speaks the same UART protocol as `fw/infer.c` (so `host/draw_digit.py` and
`host/cnn_host.py` work unchanged) plus four commands:

| command | reply | what |
|---|---|---|
| `T` label, 784 pixels, checksum | `t` slot, prediction, digits kept (guide 51: past 33 the oldest is replaced) | run conv1/conv2 on the accelerator, store the 400 features in the next free slot |
| `L` epochs, flags | `l` cycles, right, steps, checksum | train; flags: CPU alone, no rehearsal |
| `W` | `w` 8,040 bytes | dump the master weights and biases |
| `X` | `x` | forget: the shipped weights back, all slots freed |

Slots 0..29 hold the 30 rehearsal digits, slots 30..62 up to 33 of the user's digits, slot 63 is
scratch for classifying. `I` (classify) now runs `fc` on the engine, so what you taught shows at once.

### Rehearsal: the fight against forgetting

Train a network only on one person's digits and it happily forgets everything else: the cheapest
way to get those 20 examples right may be to wreck the 7s that it used to read fine for
everybody else. This is called **catastrophic forgetting**. The simplest defence is to mix some
old examples in with the new ones, *rehearsal*. Here the ROM holds 30 MNIST training digits, 3
of each class, and every `L` trains on them as well as on what you taught. With 2 of your digits per
class that is 50 examples, 10 passes, 500 steps: 4.4 ms on the engine at 100 MHz.

## 50.5 Does it work: the checks

Bottom up, each layer checked against the one below:

1. **Block tests** (`make -C learn test`, cocotb + Verilator, 13 tests). The engine against
   `odl_ref.py`: the table entry for entry; the scores with the shipped weights equal to the
   accelerator's on real images; training steps on real features with the shipped rates; random
   weights, features and rates chosen to hit every saturation (W, B, `gs`), `u` past 16.0, all
   probabilities equal, shifts of 0 and 31, a dozen more random layers and rates, tied top scores
   (the first wins); every weight and bias compared after every command.
   Slots wrapping round, an 8-slot engine, writes while busy, reset in the middle of a step. The
   C trainer compiled for the PC with the address and undefined-behaviour sanitizers, against
   the same reference.
2. **Proof** (`make -C formal odl`, 50.6).
3. **Whole SoC, self-test** (`make run PROG=learn`): the firmware copies the shipped layer out of the
   accelerator's buffers, checks that the engine's scores equal the accelerator's on all 100 ROM images,
   trains 80 steps on the engine and the same 80 on the CPU, and compares checksums of the
   whole layer and the scores of 10 probe images with numbers that the Python model worked out
   in advance.
4. **Whole SoC, over the UART** (`make learn-test`, ~3 minutes): a Python program plays one person.
   It sends the simulated board 2 digits of each class from writer 42564 of QMNIST (a writer that
   MNIST's training set never saw), asks it to learn, and classifies that writer's other 68
   digits before and after:

   ```
   writer 42564: 55/68 -> 58/68 right  (80.9% -> 85.3%)
   ROM images:   100/100 -> 100/100
   weights dumped over the UART = the Python model's, bit for bit
   ```

   Then the same on the CPU alone (same weights), forgetting, and every error reply.

## 50.6 What the proof says

`formal/odl/odl_formal.sv` runs the engine with 2 slots and 4 features (so a step is 87 clocks,
not 879; the control logic is the same) and proves, for any run of any length:

- every request is acked exactly the next clock, and never without one;
- while busy, nothing the CPU writes reaches a register, a label, a bias, a weight or a sample;
- the phases come in order with fixed lengths: `CYCLES = (2 NIN + 79) x steps + clocks into the
  step`, with no stall and no skipped phase;
- the bookkeeping: the step count, the slot and its label follow from how many passes and slots are
  left; DONE comes with `STEPS = COUNT x EPOCHS`;
- weights are written only in the update pass, two features behind the read; biases change
  only in a TRAIN's softmax phase (whose last pipeline stage runs one clock into the update pass).

The first version of this proof never finished: k-induction sat on one step for over 15 minutes,
and ABC's PDR (property-directed reachability, which finds invariants by itself) was still going
after 20. Two things were to blame, and both are worth knowing:

- **Multipliers.** Ten lanes of `x * W`, plus the softmax's products, are hard for an SMT solver,
  and none of them decides anything the proof is about (no phase, count or write enable depends
  on a product). So the proof builds the engine with `ODL_ALTOPS`, which turns every product into an
  XOR. The numbers are the block tests' job anyway.
- **A multiply in the assertions.** "steps done = epochs done x COUNT + position" multiplies two
  variables, and so did "CYCLES = 87 x steps + clocks into the step" once the two were combined. The
  harness now keeps its own **reference counters** instead (add COUNT when an epoch ends, add 87 when
  a step ends) and checks the engine against those: the same facts, with nothing for the solver to
  multiply. Then k-induction proves everything in a few seconds.

Does it catch anything? Three bugs put in by hand all fail it: a softmax phase one clock longer, a
bias that changes on a FWD, and a weight write that goes through while busy. The cover task shows a
finished TRAIN, a finished FWD and a dropped write are reachable, so the proof is not vacuous. The
bus proof of the whole fabric (`formal/bus`, task `prove_learn`) also passes with the engine in
slot 8.

The proof says nothing about the *numbers*. That is what the bit-exact tests are for.

## 50.7 How fast

The same step on the RV32IM core (`fw/odl_sw.h`, the same integer arithmetic, `-Os`) against the engine:

| | clocks a step | 500 steps (one `L` with 20 digits) at 100 MHz |
|---|---|---|
| CPU alone | 134,642 | 673 ms |
| engine | 879 | 4.4 ms |
| | **153x** | |

(`-O2` makes the CPU 13% faster, 117,554 clocks, 134x.) The CPU's time goes on 8,000
multiply-adds and 4,000 loads and stores of 16-bit weights per step, plus the softmax with its
division. Half a second is still usable on a board; the point is less the 0.7 s than what the engine
allows: 153 times more training in the same time, or a lot less energy for the same.

## 50.8 Does it help, and what does it forget

The test that matters is one person at a time. QMNIST (a re-creation of MNIST's source data)
labels its 50,000 extra test digits with the writer: 488 people, about 100 digits each, none of them
in MNIST's training set. For every writer, the integer model of the engine learns `k` digits of
each class, then classifies the writer's other digits and all 10,000 MNIST test images
(`learn/ml/eval_writers.py`, table in `learn/EVAL.md`):

| taught | rehearsal | writers below 95% (60 of them) | MNIST after, mean / worst writer |
|---|---|---|---|
| 1 per digit | yes | 91.7% -> 93.1% (17% fewer errors) | 97.9% / 96.4% |
| 2 per digit | yes | 91.8% -> 93.7% (24% fewer errors) | 97.9% / 95.9% |
| 5 per digit | yes | 91.4% -> 95.6% (49% fewer errors) | 97.8% / 95.9% |
| 2 per digit | no | 91.8% -> 93.7% | 98.1% / 95.2% |
| 5 per digit | no | 91.4% -> 95.7% | 97.9% / 95.1% |

MNIST before any learning: 98.4%. What this says, plainly:

- **It helps the people who need it.** For the writers the network reads worst, 20 digits cut
  their errors by a quarter and 50 digits by half.
  Is that only because these writers were picked for the shipped weights' mistakes, so any change
  to the weights would fix some? No: `eval_writers.py --control` trains the same way on 2 digits a
  class from *another* writer, and the hard writers' errors go up 13% instead (their own digits:
  down 28% in that run, which draws the taught digits in a different random order than the table).
  The gain is their handwriting.
- **It does little for everyone else.** Writers the network already reads at 98% stay about there.
  With 2 per digit, 110 writers get better, 96 get worse and the rest stay the same. On average over all
  writers the gain is tiny (97.9% -> 98.1%).
- **It forgets a little.** MNIST drops from 98.4% to about 97.9% on average, and to 95-96% for the
  writer that pulls the weights furthest.
- **Rehearsal only helps the worst case.** On average it costs a little; what it buys is a better
  floor (95.9% instead of 95.2% on MNIST). 30 digits are not many; more would help more.
- **Some writers get worse.** One of the 10 hardest writers falls from 86% to 81%: with 2 examples
  of a class, an odd example can teach the wrong thing. A real product would check on a few held-back
  examples and keep the old weights if it got worse; this one has `X` (forget).

Only the last layer learns, from very few examples. That is the honest ceiling of this design:
enough to fix "my 7s look like 1s", not enough to learn a new alphabet.

## 50.9 Size and clock

The engine alone through Yosys and the calibrated path estimate of guide 31
(`study/timing/learn/run_odl.sh`,
(results in `study/timing/results/learn_*.txt`):

| | Yosys | note |
|---|---|---|
| LUTs | ~3,970 | Yosys counts about 20% high: ~3.2k expected in Vivado |
| flip-flops | ~2,860 | the 10 accumulators, scores, probabilities, biases, labels, the pipelines |
| DSP48 | 24 | the 10 lanes, and the softmax's multipliers |
| block RAM | 10 RAMB18 + 8 RAMB36 | one 18 Kb RAM per class for the weights; the 32 KB sample RAM |
| worst path | 8.6 ns est | a CTRL write deciding the next state, against 10 ns at 100 MHz |

On a Nexys A7 (63k LUTs, 240 DSPs, 135 RAMB36) that is small. The estimate did catch two real
problems first. The weight RAMs came out as **82,000 flip-flops** instead of block RAM, because
each RAM's output register was an element of a shared array (`w_q[k]`), and Yosys only maps a
RAM to block RAM when it can see a plain register on its output. A per-RAM register fixed it.
And the bias and `gs` updates did a variable rounding shift, a subtraction and a saturation in one
clock (12 ns est); they now take one more pipeline stage, which runs during the first clock of
the update pass, so a step is still 879 clocks and every test still matches bit for bit.

Vivado has not been run on it.

## 50.10 What is not done

- Vivado and the board: unchecked (testplan ODL-11). Guide 51 adds the board top
  (`board/nexys_a7_learn_top.sv`), simulates it on its pins, and leaves the steps for the PC.
- The learned weights live in the engine's RAMs and are gone at reset. Guide 51 keeps them on the
  PC (`W` out, `U` back in, with the taught digits); saving them on the board itself (the SD card of
  guide 44, say) is still to do.
- Only the last layer. Training conv2 too would need the backward pass through pooling and a
  convolution, and storing activations: a much bigger engine.
- No held-out check before keeping new weights (50.8).
- The CPU copies each example's features from the accelerator into the engine; the accelerator
  could write them there itself.

## Try it

```
make -C learn test                 # engine vs the reference, the C trainer (~2 min)
make -C formal odl                 # the proof and the cover
make run PROG=learn                # the self-test in the whole SoC
make learn-test                    # one person's handwriting over the UART (~3 min)

# the accuracy study (needs the data: ~70 MB)
learn/ml/get_data.sh
python3 learn/ml/eval_writers.py --quick

# on a board with the learning build (guide 51; not tried on a board yet)
python3 host/learn_digits.py --port COM5 writer 42564
python3 host/draw_digit.py         # draw, press the digit's key to teach it, L to learn
```
