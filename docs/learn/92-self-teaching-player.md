# 92. A chip that teaches itself to play

`rl/` turns the Nexys A7 into a machine that learns. The board runs a small paddle-and-ball game in
logic, and a neural network learns to play it from nothing but the score: +1 when it returns the
ball, -1 when it misses. Nobody tells it where the ball will land or how to move. There is no CPU
and no PC in the loop: the game, the network, the memory of past games and the training all run in
RTL, at about 52,000 decisions a second, thousands of times faster than a person plays. A VGA
monitor shows the game, what the network thinks of each move, and its learning curve climbing from
random (about 11% of balls returned) to better than a simple hand-written player (73%) and, on 11
of the 12 seeds tried, on to 93-98%, in a few seconds at full speed. You can take the paddle yourself with the USB keyboard, slow
training down to watch, or wipe the network and make it learn again.

What you'll meet:

- **reinforcement learning**: learning from a score instead of from labelled examples, and the
  particular method used here, **deep Q-learning** (DQN) with a replay memory and a target network
- why the first versions, that looked right, **never learned reliably**, and what fixed them, all
  found in a Python model before any RTL was written
- **training in fixed point** with no floating point anywhere: 24-bit master weights, 16-bit
  copies to multiply with, rounding everywhere, and how to check every intermediate fits
- a **SIMD machine**: 64 lanes, one per hidden unit, one multiplier each, all doing the same
  operation every clock, with a sequencer that keeps the multipliers busy
- a fair comparison of a learner, with **several seeds** and the ones that fail reported, against
  the same learner in float64, a random player and hand-written players
- checking a learning machine: the RTL matches the model **bit for bit for 200,000 decisions**, and
  two formal checks

![learning curves of the chip's fixed-point learner and the float64 one on 12 seeds](img/92-curves.png)

## 92.1 The game

The game is deliberately small (model/rl_game.py is the spec). The field is 160 x 120 pixels. A
paddle 16 pixels wide sits on row 112 and moves 2 pixels a step left, not at all, or right: three
actions. The ball moves (vx, vy) each step, with vy = +-4 and vx from +-1 to +-6, and bounces off
the side walls and the top. When it comes down to the paddle row it is hit or missed. A hit sends it
back up with a new sideways speed that depends on where it struck the paddle (the middle sends it
nearly straight, the edges at a steep angle: up to 6 pixels sideways per 4 down). A miss scores -1
and a new ball is served from the top at a random place and angle, from a xorshift32 random stream.

Everything is integers so the RTL (rtl/rl_game.sv) can match it exactly. Why this game? It is
easy to see on a screen, it has a real difficulty (the paddle is slow: 2 pixels a step against a
ball that can move 6 sideways, so you must move to where the ball *will* land, early) and a player
that only chases the ball loses a quarter of the balls. A hand-written player that predicts the
landing point, bounces included, gets 99.8%. That gives the learner a floor and a ceiling.

## 92.2 Learning from a score

In supervised learning (the digit recognizer, the detector) each example comes with the right
answer. Here nobody knows the right move; there is only a score, and it comes late: a move now
decides whether the ball is hit 20 steps later.

**Q-learning** turns that into something a network can learn. Q(s, a) is "the score I expect from
here if I take move a in state s and play well afterwards". If we knew Q, playing well is easy:
take the move with the biggest Q. And Q has a self-consistency rule (Bellman's equation): the value
of a move is the reward it earns now plus the (slightly discounted) value of the best move in the
state it leads to:

    Q(s, a) = r + gamma * max over a' of Q(s', a')          gamma = 1 - 2^-5 = 0.969

So the network learns by making its own predictions consistent: for each past move (s, a, r, s')
it computes a target y = r + gamma max Q(s', .) and nudges Q(s, a) toward y. A miss ends the
chain (y = -1, no future). Repeat this millions of times and the -1 of a miss leaks backward to the
moves that led to it, and the +1 of a hit to the moves that set it up.

The network (**deep Q-network**) takes 6 numbers describing the state (the ball's x and y, its
speed, the paddle's x, and the ball-to-paddle distance, each shifted to a small range) through 64
hidden units with ReLU to 3 outputs: Q for left, stay and right. 643 parameters in all.

Three standard tricks (from DeepMind's 2015 Atari DQN paper) make it stable:

- **replay memory**: every move is stored (16,384 of them, 64 bits each, in block RAM) and training
  uses random old moves, not just the latest, so it doesn't chase the last few seconds of play
- a **target network**: y is computed with a frozen copy of the weights, refreshed every 1,024
  decisions, so the target doesn't move every time the network does
- **epsilon-greedy exploration**: at first every move is random; the chance falls linearly to 3%
  over the first 63,500 decisions. Without random moves it would never try what it doesn't already
  believe in.

## 92.3 What didn't work: model first

Before any RTL there was a float model (model/rl_float.py, kept for the record), then the
fixed-point spec (model/rl_model.py). Two things that looked reasonable failed, and finding that in
Python took minutes instead of days:

1. **One sample per decision.** The cheapest hardware updates the network once per decision on one
   replayed move. It learned on some seeds and on others wandered forever. Updating on a
   **minibatch of 32** random moves per decision (the average gradient) learned on almost every
   seed. It costs 32 times the arithmetic, which is why the hardware is 64 lanes wide.
2. **Deciding every step.** When the network picks a new move every game step, the three Q values
   are almost equal (one step changes little), and small errors in Q flip the choice. Holding each
   move for 4 steps (**action repeat**, also from the Atari work) makes the differences 4 times
   bigger. It also means the fair hand-written comparison is a player that decides every 4 steps:
   chasing the ball then gets only 41.5%.

Everything else (learning rate 2^-4 on the batch mean, halving every 131,072 decisions down to
2^-7; error clipped to +-1; warm-up of 1,024 moves before training starts) was chosen on the float
model on seeds 1-8 and then left alone.

## 92.4 Training in fixed point

There is no floating point on the chip. The rules (rl_model.py, `Agent(fixed=True)`):

| value | format | why |
|---|---|---|
| inputs x | Q.12, 14 bits signed | shifts of the game state, no multiply needed |
| master weights W | Q.20, 24 bits | updates are tiny (2^-7 x a small gradient / 32): they need the low bits |
| weights used in the network | W >> 8: Q.12, 16 bits | a 16 x 16 multiply fits one DSP48 |
| hidden h, outputs Q | Q.12, 16 bits, saturating | round(z >> 12), ReLU |
| error e = Q(s,a) - y | Q.12, clipped to +-4096 (+-1.0) | bounded error, bounded updates |
| gradient sums g | Q.24, 36 bits | 32 samples x (14-bit x 17-bit) never overflow |
| update | W = sat24(W - round(g >> (9 + lr))) | divide by 32 (>> 5) and by 2^(4 + lr), in one shift |

Every rounding is round-half-up `(v + 2^(s-1)) >> s`, the same in Python and RTL. The float
twin `Agent(fixed=False)` uses the same first weights, random streams and game, so the two can
be compared run for run. dv/test_model.py drives the fixed model through long runs with
instrumentation on and checks the largest magnitude each intermediate reaches against the RTL
register it lives in (a sum that could overflow its register would silently wrap in hardware).

The answer to "is fixed point good enough?" is in 92.9: yes, it learns as well as float64.

## 92.5 Sixty-four lanes

The arithmetic per decision: forward passes of the target network on 32 next-states, of the online
network on 32 states, then gradients for 32 samples. Each is a few hundred multiply-adds per
sample. The hardware (rtl/rl_lane.sv, rtl/rl_core.sv) gives each hidden unit its own lane:

- a lane holds its unit's 10 parameters (6 input weights, a bias, 3 output weights) as 24-bit
  masters, their 16-bit target copies, their 36-bit gradient sums, and the unit's activation for
  each of the 32 samples, all in LUT RAM, plus one DSP48 multiplier
- every clock, the core broadcasts one operation to all 64 lanes: "multiply input i of sample k by
  your weight i and add it to your sum", "multiply your activation by your output weight a and send
  it to the tree", "add e x h to your gradient", "update your weight i"
- a 64-input adder tree (rtl/rl_tree.sv, 6 registered levels) sums the lanes' output products
  into a Q value

That is a **SIMD** machine: one instruction stream, 64 data paths. The lane is a 5-stage pipeline
(read, multiply, product register, write, activation). The core streams the 32 samples through it
back to back: sample k's first layer overlaps sample k-1's output layer, so the multipliers are
busy almost every clock. Weights don't change within a minibatch, which is what makes that legal.

## 92.6 A decision, clock by clock

    ACT    explore (random move) or a forward pass on the current state and take the best Q
    STEP   hold the move for up to 4 game steps (stop early at a hit or a miss)
    STORE  (s, a, r, done, s') -> replay memory, 64 bits
    FETCH  32 random replay entries
    T      target network on the 32 s'         10 clocks a sample   (7 input ops + 3 outputs)
    F      online network on the 32 s, e       8 clocks a sample    (7 + only Q(s, a))
    B      gradients into every lane's sums    9 clocks a sample    (dh, output, 7 inputs)
    UPD    10 clocks: every lane updates its 10 weights
    END    decision count; target copy every 1,024; every 2,048 an exam

About 960 clocks a training decision: **~52,000 decisions a second** at 50 MHz. The game runs
at 60 steps a second on screen, a decision every 4 steps: 15 decisions a second. Training at full
speed is about 3,500 times faster than real time (see 92.10 for why 50 MHz and not 100).

The **exam** is the learning curve: every 2,048 decisions the core plays 1,024 greedy decisions (no
exploration, no training) on a fixed exam game and records the percentage of balls returned, next
to the training game's own percentage since the last point. An on-chip divider makes the
percentages. Points go to a 256-entry curve memory for the screen and out of the UART.

Between decisions the core answers the screen's game: every 4 frames the demo game asks for the
network's move on its state, which costs one forward pass (about 20 clocks), so the game you
watch is always played with the latest weights.

## 92.7 The screen, the keys, the UART

![the VGA screen from the RTL's own pins in simulation after 191,000 decisions of seed 1: last exam 81%, best 98%, the curve climbing past the 73% line with the noise DQN is known for, the Q bars favouring stay and right (the simulation's short 'second' makes the rate read 0)](img/92-screen.png)

The screen (rtl/rl_vga.sv, 640 x 480, the chess computer's font):

- left: the game, drawn 2x. Cyan paddle: the network is playing. Yellow: you are.
- under it: three bars, the network's Q values for left, stay and right in the state on screen
  (green above zero, red below). You can watch it become sure about where to go.
- right: the learning curve, exam in green, training game in orange, a dashed line at 73% (the
  ball-chasing player). The curve wraps after 256 points.
- text: the seed, decisions so far, decisions a second, last and best exam, epsilon, learning rate.

Keys (USB keyboard, through the board's PS/2 emulation; rtl/rl_keys.sv):

| key | does |
|---|---|
| left / right arrow (or A / D) | take the paddle and play yourself |
| H | hand it back to the network |
| 0 .. 5 | training speed: paused, 1, 8, 64 (power-up), 512 decisions a frame, flat out |
| Space | pause / run training |
| R | forget everything and learn again from a new seed |
| T | learn again from the same seed: the curve comes out identical, bit for bit |
| V | show the training game instead of the demo game |

At the power-up speed (64 decisions a frame, ~3,800 a second) learning takes about a minute, slow
enough to watch the paddle go from twitching at random to getting into position early. UART (1
Mbaud): a line per curve point, `P ssss tttttttt ee rr` in hex (seed, decisions, exam %, training
%), so a PC can log the curve. The 7-segment display shows the last exam in decimal and the seed.

## 92.8 Checks

| what | how | result |
|---|---|---|
| the model's rules | dv/test_model.py: game ranges, packing, fixed-point peaks vs register widths, float twin, determinism, generated tables | pass |
| the core vs the model | dv/test_core.py: 3 seeds x 6,200 decisions; every decision (action, reward, state), every curve point, all 643 weights and the output biases at the end, the demo game's Q values, restart, speed | bit exact |
| a long run | RL_LONG=1: 200,000 decisions of seed 1, past learning-rate halvings and 97 curve points | bit exact |
| the board | dv/test_board.py: the whole board top on its pins: UART points == the model's, T gives the same curve again, arrows take the paddle, pause and speed limits, screen contents off the VGA pins | pass |
| the game | formal/rl_game (k-induction): ball and paddle always in the field, speeds in range, a hit exactly when the ball reaches the paddle row within 9 pixels of the paddle's centre (worked out separately in the harness), a serve after every miss, a reward at least every 56 steps | proved |
| a lane | formal/rl_lane (BMC): the pipelined lane equals an unpipelined reference, every clock, for any operation stream that keeps the core's spacing | passes, 8 clocks from any starting state (7 min) |
| the checks themselves | formal/mutate.py: 7 one-line slips (a stage, a bit, a missing clear, the paddle one pixel too wide or narrow, a wall off by one) | all caught |

The formal lane check replaces the multiplications by XOR (`RL_ALTOPS`): a multiplier is hard
for a solver and its arithmetic is already checked bit for bit against the model; what the check
adds is that every operand comes from the right place and every result goes to the right place, for
any order of operations, not only the ones the core's schedule happens to produce. The reference
applies each operation all at once in the clock the lane writes it back, so the two can be
compared every clock. Both start from the same state, any state the solver likes, so 8 clocks after it stand for any 8
clocks of a long run; the pipeline and the spacing rules mean operations only interact within 5
clocks. To keep that affordable the operations use two activation slots of the 64 (one of each
parity, picked by the solver). Getting there took three tries: comparing only after the pipeline
drained needed 14 clocks from reset and the solver gave up at 11; checking every clock from reset
finished at 10 clocks but missed a planted bug (dh written to the wrong slot) because from a zeroed
start no non-zero activation could reach it in time. The mutants (formal/mutate.py) are how that
showed up.

Two bugs the model comparison found that a "does it learn?" test would have missed: a part-select
`w[23:8]` in SystemVerilog is **unsigned**, so negative weights multiplied as large positive ones
(Q saturated at the top); and the game's reward was read one clock late, so hits were credited to
the next move. Both still learned a little. Only the bit-exact comparison made them obvious.

## 92.9 How well does it learn

Full table: rl/EVAL.md (`make compare`). Each seed gives its own first weights, exploration,
replay sampling and training game; after 400,000 decisions (8 seconds of the chip) each learner is
scored greedily on four games it never trained on.

| player | hit rate |
|---|---:|
| random | 11.5% |
| follow the ball, every step / every 4 steps | 73.5% / 41.5% |
| predict the landing (hand-written) | 99.8% |
| **chip (fixed point)**, 12 seeds | mean 95.6%, median 97.2%, 11 of 12 >= 90% |
| float64, same 12 seeds | mean 94.2%, median 96.7%, 10 of 12 >= 90% |

Seeds that failed (below 90% at 400,000): chip seed 7 (84.4%), float seeds 2 (80.1%) and 11
(84.7%). The two float seeds had passed 90% earlier (seed 2 was at 97% at 350,000) and dipped at
the last exam; chip seed 7 was still low and noisy (60-84% over its last 125,000). The fixed-point learner is as good as the float one here (12
seeds can't tell them apart; averaged over every checkpoint from 200,000 to 400,000 both are near
90%, with 74% of checkpoints at or above 90%), every run ends well above the ball chaser, and none reaches the
hand-written predictor on average. The curves are noisy: a greedy policy can lose 20-40 points
between two exams and recover, which you will see on the board too. That is a well-known trait of
DQN, not a hardware effect: the float curves do the same.

**Left running.** The board is meant to be left on, so the review ran the model (bit exact with
the chip) of seed 1 for 8 million decisions (about 2.5 minutes at full speed): it kept playing well
(greedy score 95-99% at every million), and nothing it sums came near its register width. The
largest weight keeps creeping up, though, by about 6% of the 24-bit range for every doubling of
the run (46% at 1M, 58% at 4M, 64% at 8M). At that pace one would reach the limit after a few
hundred million decisions, roughly 2 hours at full speed or a day at the power-up speed. The chip
then clamps the weight (it never wraps), and what learning does after that has not been simulated.
The counters are safe: epsilon's and the learning rate's counters stop at their last value, the
decisions shown on screen stop at 99,999,999 (about 32 minutes at full speed), and only the
decision count in the UART lines wraps, after 2^32 (about 23 hours at full speed); the target copy
and the exams only look at its low bits, so they carry on unchanged.

## 92.10 Size and timing

Vivado has not been run on this design yet. The open-source estimate (`make est`, guide 31's
flow: Yosys + nextpnr-xilinx; estimates, not sign-off) for the whole board top:

| | Yosys (flattened) | of the XC7A100T |
|---|---:|---:|
| LUTs (logic) | ~23,900 | ~38% |
| LUT RAM cells | 1,298 RAM32M + 384 RAM64M (the lanes' parameters, sums, activations) | |
| flip-flops | ~16,400 | 13% |
| DSP48 | 83 (64 lane multipliers, the rest constant multiplies) | 35% |
| block RAM | 28 RAMB36 + 1 RAMB18 (replay memory 16,384 x 64 bits, curve) | 21% |

Timing: guide 31's depth estimate put the worst paths at about 13-14 ns (the adder tree into the
error e, the game's one-step logic, the screen's text), and nextpnr-xilinx, which guide 31 found
30-45% pessimistic, first said 32 MHz: two multipliers in a row on the screen's numbers. Those were
registered (and the text lookups, which the pixel pipeline allows because a pixel lasts 2 clocks),
giving 40.8 MHz in nextpnr before the text change. A rerun with every change in (the review's,
seed 1) gave 44.1 MHz routed, and the depth estimate 12.3 ns at worst (the adder tree into the
error), against the 20 ns of 50 MHz. So the board runs on **50 MHz** from an MMCM:
half the decisions a second of 100 MHz, still thousands of times faster than real time. Getting to
100 MHz would mean pipelining the error calculation after the tree and the game step, which the
bit-exact tests would check for free (they compare decisions, not clock cycles). PC steps:
/mnt/project-files/rl/pc-steps.md.

## 92.11 Try it

    make -C rl model     # the model's checks (~1 min)
    make -C rl test      # the core vs the model, bit for bit (~6 min)
    make -C rl board     # the board top on its pins (~4 min)
    make -C rl formal    # formal/rl_game + formal/rl_lane
    make -C rl compare   # the comparison table (~1 h on 4 cores)
    make -C rl demo      # a picture of the screen after ~140,000 decisions (~20 min)
    make -C rl est       # open-source size/timing estimate

On the board: build with Vivado (`rl/scripts/build.tcl`), program, plug in a VGA monitor and a USB
keyboard, and watch it learn. Press R to see another seed learn differently, T to see the same
seed learn exactly the same way again, 5 to let it run flat out, and the arrows to find out whether
you can beat it.

Things to try next: a harder game (two balls, a faster ball, bricks), a bigger network (the lanes
are a parameter in spirit; the tree and the LUT RAMs grow with it), Double DQN (pick the next
move with the online network, value it with the target network, a small change to the T phase),
or prioritized replay.
