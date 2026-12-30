# wind: a wind tunnel in hardware

Air flows through a channel 256 cells long and 64 high, past obstacles you draw with a USB
keyboard, and the Nexys A7 shows the flow live on a VGA monitor: speed on top, vorticity
(spin) below. The flow is a D2Q9 lattice Boltzmann fluid computed in RTL, one cell per clock,
~6,100 time steps a second at 100 MHz. No CPU. Learning guide:
[docs/learn/80-wind-tunnel.md](../docs/learn/80-wind-tunnel.md).

| | |
|---|---|
| `model/wt_model.py` | the specification: a bit-exact integer model of the solver (numpy, ~2 ms a step on the board's grid) and a floating-point solver of the same scheme |
| `model/wt_tables.py` | writes `rtl/wt_tables.svh`: speed and tau tables with their digits, colour maps, obstacle presets (a painter program), the airfoil bitmap |
| `model/wt_screen.py` | what the VGA shows, and pictures (`make picture`) |
| `rtl/` | `wt_core` (the solver: in-place streaming, gather, picture stencil), `wt_collide` (20-stage collision), `wt_prims` (RAM, delay line, position counter, square root, delay), `wt_ctl` (settings, cursor, painter), `wt_keys`, `wt_vga`, `wt_seg` |
| `board/`, `constraints/`, `scripts/build.tcl` | Nexys A7 top and the Vivado build |
| `dv/` | model, unit, solver and whole-board tests against the model |
| `../formal/wind/` | k-induction proofs of the stage counters and of the painter/solver hold protocol |

Run: `make -C wind model | model-slow | units | test | board | formal | picture | cov | lint | est | tables`
(see the Makefile header). Tests need Verilator 5 and `pip install numpy pytest pillow`.

Physics (model): plane Poiseuille flow u_max/u_mean = 1.4999, profile within 0.1%; the
Schafer-Turek 2D-2 cylinder benchmark (Re 100) Strouhal number 0.294 (published
0.295-0.305); the board's default (cylinder 13 cells, u 0.1, tau 0.54, Re ~98) sheds every
560 steps (St 0.23). Integer vs double precision: 0.04% of the inflow speed rms.

Numbers: populations stored as 16-bit deviations from rest (2^-17 units), incompressible
equilibrium (no division), collision conserving mass and momentum exactly. Walls and
obstacles bounce back, velocity inlet (plug or parabolic), density-1 outlet.

Controls: arrows move the cursor, Space draws, Delete / Backspace / X erases, [ ] brush
size, W/S wind speed, A/D tau (viscosity), - = picture gain, P pause, N one step (paused),
R restart the flow, F parabolic/plug inflow, 0..7 presets (empty, cylinder, airfoil, plate,
backward step, two cylinders, blocks, slit; each also loads a wind and tau it is stable at:
at the default u 0.1 / tau 0.54 the plate, blocks and slit turn to noise), C or Home cursor to the middle. BTNU/BTND wind,
BTNC restart, BTNL/BTNR presets. SW0 parabolic inflow, SW1 pause. 7-segment: inflow speed
(cells/step) and tau. LEDs: brush radius, paused, parabolic, painter, running, gain, step
heartbeat.

Clock 100 MHz (no MMCM; `-clk_mhz 75` or `50` builds one).

Open-source estimate (`make est`, Yosys 0.60, no nextpnr; docs/learn/31): ~3.5k LUT + 690
SRL, 3.2k FF, 36 DSP48, 74 RAMB36 + 8 RAMB18 (the lattice alone is 72 RAMB36), worst path
8.9 ns est (wt_ctl painter bitmap/rectangle select, 13 levels), next 7.4 ns (collision DSP
-> register).

Vivado 2023.2 (aba6b29, the reviewed RTL): 100 MHz met, WNS +0.081 ns (wt_ctl preset pc enable,
15 levels, 60% routing: the place to work for more margin), WHS +0.024 ns; 3,606 LUT, 4,278 FF,
84 RAMB36 + 5 RAMB18 (lattice 72, display 8), 20 DSP48. The first build (ea4a599) missed by
2.0 ns: the painter's disc test was a two-DSP cascade and a compare in one clock (the estimate
missed it), and one `held` flop drove the clock enable of ~13k flops and the lattice BRAMs
(~9.8 ns of routing); d2bfec0 pipelines the test and keeps six copies of the enable. Board not
run yet.
