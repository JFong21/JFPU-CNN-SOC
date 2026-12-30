# 80. A wind tunnel in hardware

`wind/` turns the Nexys A7 into a small wind tunnel. Air blows in from the left of a channel
256 cells long and 64 high; you draw obstacles into it with a USB keyboard (a brush, an
eraser, or presets: a cylinder, an airfoil, a plate, a step, blocks, a slit), and the board
shows the flow live on a VGA monitor: how fast the air moves, and where it spins. Behind the
cylinder a row of vortices peels off, first on one side then the other, as behind a real
one. The FPGA computes about 6,100 time steps of the flow every second. There is no CPU: the
physics is RTL.

What you'll meet:

- what a fluid simulation computes, and the **lattice Boltzmann** method: fluid as little
  packets of particles that hop between cells and collide
- the **Reynolds number**, and why the same picture appears in a pipe, behind a bridge pier
  and in a wind tunnel
- fixed-point physics: storing deviations from rest, an equilibrium with no division, and a
  collision that conserves mass and momentum exactly in integers
- boundaries: walls, obstacles, an inlet and an outlet, and an outlet that looked fine but
  slowly ruined the physics
- **in-place streaming**: updating a whole grid in one block RAM, one cell per clock, with
  two delay lines instead of a second copy of the grid
- checking a simulator three ways: bit-exact against a model, the model against
  floating point, and both against published experiments

![the cylinder preset: speed on top, vorticity below](img/80-cylinder.png)

## 80.1 What a fluid simulator computes

At every point of the air we want its **velocity** u (a vector: how fast and which way) and
its **pressure**. They obey the Navier-Stokes equations: the air keeps its mass, it speeds
up where pressure pushes it, and **viscosity** (internal friction) smooths out differences
between neighbouring bits of air. Solved on a grid of cells, that means derivatives,
pressure solvers and a lot of division: not friendly to an FPGA.

The **lattice Boltzmann method** (LBM) gets the same flow from a much simpler picture. In
each cell, instead of one velocity, keep 9 numbers f_0..f_8: how much of the cell's fluid is
standing still (f_0), moving to one of the 4 neighbours (f_1..f_4) or to one of the 4
diagonal neighbours (f_5..f_8). This is **D2Q9**: 2 dimensions, 9 velocities c_i.

```
     6   2   5          c_0 = ( 0, 0)   rest
       \ | /            c_1 = ( 1, 0)   c_2 = (0,-1)   c_3 = (-1, 0)   c_4 = (0, 1)
     3 - 0 - 1          c_5 = ( 1,-1)   c_6 = (-1,-1)  c_7 = (-1, 1)   c_8 = (1, 1)
       / | \            (screen coordinates: y grows downwards, so 2 is up)
     7   4   8
```

The cell's density is the sum of its 9 numbers, its momentum the sum of each times its
velocity:

```
     rho = sum f_i          rho u = sum c_i f_i
```

One time step is two moves:

1. **Stream**: every f_i hops to the neighbour it points at. Nothing is computed; numbers
   just move.
2. **Collide**: in every cell, the 9 numbers relax towards the **equilibrium** for the
   cell's own density and velocity, by a fraction omega = 1/tau:
   `f_i <- f_i + omega (feq_i - f_i)`.

The equilibrium is a fixed formula of rho and u (a truncated Maxwell-Boltzmann distribution):

```
     feq_i = w_i rho (1 + 3 c_i.u + 9/2 (c_i.u)^2 - 3/2 |u|^2)
     w = 4/9 (rest), 1/9 (the 4 neighbours), 1/36 (the 4 diagonals)
```

That's the whole method. It is a remarkable result of kinetic theory that this hop-and-relax
game, averaged over many steps, behaves like the Navier-Stokes equations, with a viscosity
set by tau:

```
     nu = (tau - 1/2) / 3        (in cells^2 per step)
```

Everything is local: a cell needs only its own numbers and the ones arriving from its 8
neighbours. That is why LBM suits hardware: a stencil, a few multiplies, no global solve.

## 80.2 Reynolds number: why a toy tunnel shows real flows

How a flow looks depends on one number, the **Reynolds number**

```
     Re = U D / nu         U a speed, D a size, nu the viscosity
```

the ratio of the air's inertia to its friction. Two flows with the same Re and the same
shape look the same, whatever their size: that is how real wind tunnels test models. Behind
a cylinder:

| Re | what you see |
|---|---|
| < 5 | the flow closes smoothly behind it |
| 5 .. 47 | two still eddies sit behind it |
| 47 .. ~200 | the eddies break off in turn: a **von Karman vortex street** |
| higher | the street becomes turbulent (and 3D: beyond a 2D model) |

The vortices leave at a frequency f given by the **Strouhal number** `St = f D / U`, about 0.2
for a free cylinder (more in a narrow channel, which squeezes the flow). It is why wires sing
in the wind and why tall chimneys have spiral strakes.

The board's default is the cylinder preset (13 cells across), inflow u = 0.1 cells per step
and tau = 0.54 (nu = 0.0133): Re = 0.1 x 13 / 0.0133 ~ 98. W/S change the speed, A/D change
tau. Lower tau or higher speed raise Re; push too far and the simple collision goes
unstable: the picture fills with noise. That instability is real LBM behaviour (BGK's
stability limit), not a hardware bug: the double-precision model blows up at the same
settings. It comes sooner than the Re table suggests, because what matters is the fastest
air anywhere, not the inflow: the flow squeezes past an obstacle, and sharp corners make
strong small eddies. Measured with the model, 4,000 to 10,000 steps from a restart:

| shape | stays a flow | turns to noise |
|---|---|---|
| cylinder | u 0.1 at tau >= 0.515, u 0.15 at tau >= 0.55 | u 0.2 at any tau up to 0.58; tau 0.505 even at u 0.05 |
| plate, city blocks | u 0.08 at tau 0.54 .. 0.56 | u 0.1 at tau 0.54 (within ~6,000 steps) |
| slit (12 cells open in 64) | u 0.03 | u 0.1 (the jet through it is ~5x faster) |

So each preset loads its own wind and tau along with its shape (`PRESET_SET` in
`model/wt_tables.py`: u 0.08 / tau 0.56 for the plate and the blocks, u 0.03 / tau 0.56 for
the slit, the default for the rest), chosen to stay stable with one wind step to spare
(`test_presets_stable`). Drawing narrow gaps with the brush can do the same thing. Noise is
not stuck: lower the wind (S) or raise tau (D) and the flow comes back by itself, in the model within about a
thousand steps; R restarts it at once.

Units: everything is in cells and steps. u = 0.1 means a tenth of a cell per step; speeds
must stay well below the lattice "speed of sound" (1/sqrt(3) ~ 0.58) for the fluid to act
incompressible, which is why the speed table stops at 0.2.

## 80.3 Numbers: 16 bits per population

A cell holds 9 populations; the grid holds 16,384 cells. Block RAM is the tight resource
(135 RAMB36 on the board), so the number format was chosen first:

- **Store deviations from rest.** At rest every f_i equals its weight w_i, and in a flow
  they stay close to it. So the RAM holds `D_i = 2^17 (f_i - w_i)` as 16-bit signed numbers:
  the bits go to the flow, not to the constant 4/9 or 1/36. Range +-0.25, steps of 7.6e-6.
- **No division.** The textbook equilibrium needs u = momentum / rho. The **incompressible**
  variant (He and Luo, 1997) uses u = momentum / rho0 with rho0 = 1, which is accurate for
  slow flows and needs no divider:

```
     Deq_i = w_i (rho' + 3 c_i.j + (9 (c_i.j)^2 - 3 |j|^2) / 2)      rho' = sum D_i, j = sum c_i D_i
```

- **Conserve exactly.** Multiplying by w = 1/9 or 1/36 in fixed point is never exact
  (2^16 / 9 = 7281.8 is stored as 7282). The error is tiny but systematic: the momentum
  after a collision came out 0.006% too small, every step, in every cell, which over
  thousands of steps works like a brake. The fix costs a few adders: relax directions 3..8,
  then set D1 and D2 so the momentum is exactly what it was, then D0 so the mass is:

```
     D1 = jx + D3 - D5 + D6 + D7 - D8        (sum c_x D = jx again)
     D2 = -jy + D4 - D5 - D6 + D7 + D8       (sum c_y D = jy again)
     D0 = rho' - (D1 + ... + D8)             (sum D = rho' again)
```

  `test_collision_conserves_mass_and_momentum` checks this on 100,000 random cells.

The model's every intermediate has the RTL's width (`test_number_ranges` feeds random
saturated populations, the worst case). In the normal range the integer solver tracks a
double-precision solver of the same scheme to 0.04% of the inflow speed (rms) after 3,000
steps.

## 80.4 Boundaries

The grid has edges, and the obstacles are cells too.

- **Obstacles and walls: bounce-back.** A population that would come from a solid cell
  instead comes from the cell itself, reversed: f_i(x) = f_opp(i)(x). The fluid that
  hit the wall bounces straight back, and the velocity at the wall is zero (no slip). The
  wall sits half way between the fluid cell and the solid one. The top and bottom walls of
  the channel are the same rule applied to the rows outside the grid. Solid cells store
  zeros, so a cell you erase starts as still air.
- **Inlet (x = 0):** the cell is set to the equilibrium of the inflow velocity (plug, or a
  parabola with F or SW0) and its own density.
- **Outlet (x = W-1):** the equilibrium of its own velocity and density 1.

Populations that would come from beyond the left or right edge are taken from the edge cell
itself, so it can measure its own density and velocity.

The outlet was first a plain zero-gradient one (copy the edge cell, no density fixed). Flows
looked fine, but the benchmark below showed the shedding period growing steadily: 1,950,
1,990, 2,040, 2,090 steps... With no pressure fixed anywhere downstream, mass slowly
built up in the channel, the flow at the cylinder slowed, and the vortex street with it.
Fixing the density at the outlet (and freeing it at the inlet) made the period steady at
1,090 steps, on the benchmark. A picture can look right while the numbers drift; only a
measurement against a known result shows it.

## 80.5 Checking the physics

Two classical results, both in `dv/test_model.py`:

**Channel flow.** Air pushed through a long straight channel ends up with a parabolic speed
profile across it (plane Poiseuille flow), fastest in the middle at exactly 1.5 times the
mean. With a plug inflow into a 256 x 32 channel, 200 cells downstream the integer model
gives u_max / u_mean = 1.4999 and the parabola within 0.1% of u_max.

**The cylinder benchmark.** Schafer and Turek (1996) defined a cylinder-in-a-channel test
that dozens of research codes have run: a channel 4.1 diameters high and 22 long, the
cylinder slightly off centre, a parabolic inflow, Re = 100. The published Strouhal number is
0.295 .. 0.305. The model with a 16-cell cylinder (a 352 x 66 grid, 30,000 steps) gives
**0.294**, integer and floating point alike; a finer grid would close the last percent.
`make -C wind model-slow` runs it (~2 minutes).

The board's own grid is too short for the benchmark, so `test_board_cylinder_sheds` just
checks that its default flow sheds with a steady period: 560 steps, St = 0.23 (the narrow
channel speeds it up from a free cylinder's ~0.17 at this Re).

## 80.6 In-place streaming: one grid, one RAM

The obvious hardware keeps two copies of the grid, reads one and writes the other. Two
copies of 16,384 x 144 bits would need ~145 RAMB36: more than the chip has. `wt_core` keeps
one copy and updates it in place.

Cells are read in raster order (row by row), one per clock. To update cell (x, y) we need
the populations arriving from its 8 neighbours, including the row below, which is read W
clocks later. So the cell is updated W + 1 reads after it was read, when its whole
neighbourhood has gone past. By then its old value is no longer needed from the RAM: every
neighbour that needs it holds a copy in a delay line. So the new value can be written over
the old one.

```
 read address r
      |  2 clocks (block RAM)
      v
     s0 -> s1 -> s2 --[RAM delay W-2]--> m0 -> m1 -> m2 --[RAM delay W-2]--> o0 -> o1 -> o2
    (x+1,y+1) .. (x-1,y+1)          (x+1,y) centre (x-1,y)           (x+1,y-1) .. (x-1,y-1)
```

When the centre cell is in m1, all 9 cells of its neighbourhood are in the 9 taps. Gather
takes from each tap only the population that streams into the centre: f_1 from the left
neighbour (m2), f_2 from the one below (s1), f_8 from the upper left (o2), and so on; a solid
source or a wall row gives the centre's own opposite population instead. Only the three
populations that come from the row above (f_4, f_7, f_8) need the second delay line, so it
is 49 bits wide, not 145.

The delay lines are circular buffers in block RAM (`wt_delay`): written at a pointer, read
one place ahead (the oldest entry), two output registers. The whole pipeline, RAMs included,
moves with one clock enable, so when the solver is held everything stops exactly where it
is and resumes without losing a cell. That one enable reaches about 13,000 flip-flops and
80 block RAMs; from a single register it took ~10 ns just in wiring, so `wt_core` keeps six
copies of it (one per block, marked `keep` so synthesis doesn't merge them back) and lets
`max_fanout` clone each further.

Steps follow each other with no gap: the reads of step n+1 start while the last row of step
n is still in the pipeline (its cells are written W + 24 clocks after they are read; the
next read of a cell is 16,384 clocks later). One cell per clock is 16,384 clocks per step:
6,100 steps per second at 100 MHz, about 100 steps per video frame.

## 80.7 The pipeline

```
   read -> taps -> gather -> wt_collide (20 stages) -> write back
                                  |
                                  +-> |j|^2 -> square root (9) -> curl stencil -> display RAM
```

`wt_collide` (C1..C20, all registered, each stage simple enough for 100 MHz):

| stages | work |
|---|---|
| C1-C2 | rho', jx, jy: adder trees over the 9 populations |
| C3 | edge overrides (inlet momentum, outlet density, restart), momentum to 18 bits |
| C4-C5 | jx^2, jy^2, jx jy: 3 DSP48 multipliers |
| C6-C8 | (9 (c.j)^2 - 3 |j|^2) / 2 for the axis and the two diagonal kinds, rounded |
| C9 | T_i = rho' + 3 c_i.j + that term, directions 3..8 |
| C10-C12 | Deq_i = w_i T_i: 6 DSPs |
| C13-C16 | D_i + omega (Deq_i - D_i): 6 DSPs |
| C17-C20 | D1, D2 from the momentum, D0 from the mass, zeros in a solid cell |

The inflow profile `(2y+1)(2H-1-2y)/H^2` is exact in integers when H is a power of 2, so
the parabola is computed, not stored.

**Settings per step.** Speed, tau, profile, gain and the restart request are copied into
one of two banks when a step's first cell is read; each stage looks up the bank of the cell
it holds (by the step's parity). A key press in the middle of a step changes nothing until
the next one, and the tail of the old step, still in the pipeline, keeps its old settings.
Five position counters (`wt_pos`) know which cell each stage holds; formal/wind proves they
can never drift apart.

**Editing whole steps.** The painter (`wt_ctl`) never writes the mask while the solver runs:
it raises `hold`, the solver stops after the next step's last read, the painter writes the
disc, rectangle or bitmap one cell per clock (the disc test dx^2 + dy^2 <= r^2 + r takes
two pipeline stages, and the painter waits for the last writes to drain), and lets go. A brush stamp costs at most one
step plus 225 clocks. Because edits fall between steps, the model can replay a whole
session exactly (the board test does), and formal/wind proves the rule.

## 80.8 Showing it

For each cell the solver also writes a display word `{solid, speed, vorticity}`:

- **speed** = sqrt(jx^2 + jy^2), from the squares the collision already made, shifted by the
  picture gain and put through a 9-stage integer square root
- **vorticity** (the curl, how fast the air spins) = d(jy)/dx - d(jx)/dy, from a second
  small stencil of two delay lines on the momenta

`wt_vga` shows both views at 2x (speed in the Turbo colour map; vorticity orange for
clockwise, blue for anticlockwise), colour bars, setting bars, the solid cells from a live
copy of the mask (so drawing shows even while paused) and the brush in inverted colours.

![the airfoil preset (NACA 2412 at 8 degrees)](img/80-airfoil.png)

Controls: arrows move the cursor, Space draws, Delete / Backspace / X erases, [ ] change the
brush, W/S the wind, A/D tau, - = the picture gain, P pause, N one step while paused, R
restart, F the inflow profile, 0..7 presets (each also sets its wind and tau), C or Home the cursor to the middle. Buttons:
BTNU/BTND wind, BTNC restart, BTNL/BTNR presets. SW0 parabolic inflow, SW1 pause. The
7-segment display shows the inflow speed and tau.

## 80.9 How it's checked

| what | how |
|---|---|
| the physics | `make model`: conservation, equilibrium, number ranges, integer vs float, Poiseuille, the board's vortex street, every preset stable at its own settings (6,000 steps); `make model-slow` adds the Schafer-Turek benchmark and the presets for 10,000 steps, also one wind step faster |
| building blocks | `make units`: delay lines of every length the core uses (and the shortest), random clock enables; the square root on all 65,536 inputs |
| the solver | `make test`: lattice and display words == model after every checked step, on random 16-bit states (saturation everywhere) and random obstacles on 5 grid shapes, solid cells on every edge and corner, settings, edits and restarts between steps, 600 steps on the board's grid; no idle clock while running |
| the board | `make board`: keys on the PS/2 pins, VGA grabbed off the pins: display RAM == model replay of the logged settings and edits; picture == `wt_screen.render`; switches, buttons, 7-segment, LEDs; 75 and 50 MHz builds |
| the controls | `make formal`: stage counters locked (k-induction); the painter writes only while the solver is held, single steps run exactly one step; a preset's restart is never taken before its obstacles are drawn, and a restart key is never lost to an acknowledge of the previous one; 8 mutants caught |

The solver was bit exact on its first run: the model was written first, to the bit, and the
RTL followed it stage by stage. The bugs were in the physics (the outlet, the momentum leak)
and only measurements against known flows showed them.

## 80.10 Resources and timing

See `wind/README.md` for the current open-source estimate and Vivado numbers. The budget:
the lattice is 16,384 x 144 bits = 72 RAMB36 when packed 16K deep (16K x 2 each) (the grid is a power of 2
for this reason), plus the display RAM, the delay lines and the masks; the open-source estimate counts 74
RAMB36 + 8 RAMB18 and 36 DSP48s (mostly the collision's multiplies) in about 3.5k LUTs:
a small design in logic, a big one in memory.

Vivado tells a sharper story than the estimate. The first build missed 100 MHz by 2 ns on
two paths the estimate didn't flag. The painter's disc test squared dx and dy in a cascade
of two DSP48s and compared the sum in the same clock. With no registers inside the DSPs,
that path is slow. And the single `held` flop fanned out to every clock enable in the
solver, which cost almost 10 ns in wiring alone. Pipelining the test and copying the enable
fixed both. The reviewed RTL meets 100 MHz with 0.08 ns to spare, on 3.6k LUTs, 84 RAMB36 and
20 DSPs. The worst path is now the preset program counter's enable in `wt_ctl`.

## 80.11 Things to try

1. Raise the speed with W until the vortex street appears behind the cylinder, then lower
   tau with A and watch the street tighten; find the speed where it starts (the critical
   Reynolds number, ~47 for a free cylinder).
2. Draw two cylinders side by side (preset 5) and watch the wakes lock together and flip.
3. Preset 4 is a backward-facing step: find the eddy behind it and how its length grows with
   the speed.
4. Add a passive dye: a tenth number per cell, carried along by the velocity, injected at
   the inlet in stripes. (Streaklines like a real smoke tunnel.)
5. Replace BGK with a two-relaxation-time collision (TRT) and see how much further tau can
   go towards 0.5 before the flow goes unstable.
6. Two cells per clock: the RAM is wide enough if you split the grid by columns. What else
   has to double?
