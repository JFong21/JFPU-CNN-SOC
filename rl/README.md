# Self-teaching game player (rl/)

A paddle-and-ball game and a neural network that learns to play it from its own score, trained
entirely on the chip with no CPU (Nexys A7-100T, 50 MHz). Deep Q-learning: a 6 -> 64 -> 3
network, replay memory of 16,384 moves, a target network, epsilon-greedy exploration, minibatch 32
per decision, all in fixed point. About 52,000 training decisions a second at 50 MHz, ~3,500x real time.
VGA shows the game, the network's Q values and the learning curve; a USB keyboard takes over the
paddle, sets the speed or starts learning again. Guide: [docs/learn/92](../docs/learn/92-self-teaching-player.md).
Results: [EVAL.md](EVAL.md).

| | |
|---|---|
| model/rl_game.py | the game (spec for rtl/rl_game.sv) |
| model/rl_model.py | the learner: `Agent(fixed=True)` is the RTL bit for bit, `fixed=False` its float64 twin |
| model/compare.py, plot.py | the comparison (chip, float, random, hand players; 12 seeds) -> EVAL.md, results.json |
| model/gen.py | screen text tables -> rtl/rl_tables.svh |
| model/rl_float.py | the first float exploration (one-sample updates; kept for the record) |
| rtl/rl_core.sv | the sequencer: games, replay memory, minibatch phases, exams, demo forward passes |
| rtl/rl_lane.sv | one hidden unit: parameters in LUT RAM, one DSP, a 5-stage pipeline (x64) |
| rtl/rl_tree.sv | 64-input adder tree |
| rtl/rl_sys.sv, rl_vga.sv, rl_keys.sv, rl_seg.sv | board side: speed, demo game, curve memory, screen, keys, UART, 7-seg |
| board/, constraints/ | Nexys A7 top and pins |
| dv/ | Verilator tests against the model (pytest), demo_screen.py |
| ../formal/rl_game, ../formal/rl_lane | formal checks |

Run: `make model | test | long | board | demo | formal | compare | lint | est` (see Makefile).
Needs Verilator, numpy, pytest; Pillow for demo, matplotlib for plot.py.
Board: `vivado -mode batch -source scripts/build.tcl` in rl/, then see the guide's section 92.11.
