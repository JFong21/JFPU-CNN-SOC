# 87. A galaxy in hardware: gravitational N-body simulation

`gx/` turns the Nexys A7 into a small special-purpose supercomputer for gravity. A PC sends a few
thousand stars over Ethernet: a cluster, a spinning disc galaxy, or two galaxies on a collision
course. The board then works out every star's pull on every other star, moves them all, and draws
them on a VGA screen, live, while a USB keyboard turns and zooms the view. There is no CPU on the
chip. 32 force pipelines work through 3.2 billion star pairs a second, which is enough for 4,096
stars at 191 steps a second or 8,192 stars (the most the block RAM holds) at 47.7.

What you'll meet:

- the **N-body problem**, why the direct sum is N² work, and why astronomers built special chips
  for it (GRAPE)
- **softened gravity**, and the **leapfrog** integrator: why a simple kick-drift scheme keeps a
  galaxy's energy for millions of steps when a "better" one doesn't
- choosing **fixed point** for a physics problem: positions, velocities, the time step and G as
  powers of two
- computing **r^-3/2** with a leading-one detector, a 2,048-entry table and a shift, to 0.02 %
- a **20-stage force pipeline** with 7 DSP slices, and 32 of them fed by one broadcast stream
- the **i-parallel, j-broadcast** schedule, double-buffered positions, and the exact clock count
  of a step
- a renderer that **snoops** the same stream to draw, and trails made by the VGA scan itself
- the network side and a **formal check** of its protocol; Vivado timing at 100 MHz

![two disc galaxies of 1,024 stars each, 1,920 steps after the start: the blue one seen from above,
the gold one tilted almost edge-on. They have passed through each other once, and the stars flung
out by the encounter form tidal tails. A frame of the bit-exact model's movie (`make -C gx demo`);
the board's VGA picture is the same, pixel for pixel, in the board test](img/87-collision.png)

## 87.1 The N-body problem

Every star pulls on every other star. Newton's law gives the acceleration of star i:

    a_i = G Σ_j m_j (x_j - x_i) / |x_j - x_i|³

To move N stars one step you need all N² pairs. A galaxy has a hundred billion stars, so real
simulations use approximations (a tree that lumps distant stars together, or a grid and an FFT).
But the direct sum is exact, simple, and the reference everyone checks the approximations against,
and for a few thousand stars it is the right tool. It is also the perfect hardware problem: the
same small formula, billions of times, on data that fits on the chip.

Astronomers noticed this in the 1980s. The University of Tokyo's GRAPE ("GRAvity PipE") boards
did nothing but this formula in custom chips. GRAPE-4 (1995) was the first machine of any kind
to pass a teraflop, and GRAPE-6 won Gordon Bell prizes. The host computer kept the stars and
did the bookkeeping; the pipelines did the pairs. This project copies the GRAPE idea onto an FPGA
and also moves the host's work (integration, display) into RTL.

## 87.2 The physics, kept small

**Softening.** Two stars that pass very close would get an enormous kick (1/r² blows up), which
needs a tiny time step. Simulations of galaxies, where stars almost never really collide, soften
the force instead:

    a_i = G Σ_j m_j d_ij / (|d_ij|² + ε²)^1.5

ε is about the spacing between stars. It turns each star into a small fuzzy ball: far away
nothing changes, but a close pass gives a bounded kick. The sum can include j = i, because
d_ii = 0 adds nothing, so the hardware never has to skip a pair.

**Leapfrog.** The simplest way to move stars is Euler's: x += v dt, v += a dt. It drifts: orbits
spiral out and energy grows every orbit. Leapfrog staggers the two by half a step:

    v(t + dt/2) = v(t - dt/2) + a(x(t)) dt          (kick)
    x(t + dt)   = x(t) + v(t + dt/2) dt              (drift)

It costs the same as Euler (one force sum a step) but it is **symplectic**: it exactly conserves a
slightly different energy, so the real energy wobbles but never drifts. A galaxy can run for
millions of steps. The PC starts velocities half a step back (`gx_scene.half_kick_back`), so the
board only ever does kick, then drift.

**Units.** Everything is fixed point, and the time step, G and the conversions are powers of two
so that every multiply by them is a shift:

| quantity | format | note |
|---|---|---|
| position | int32, 18.14 | the pipelines use the top 18 bits: a world ±131,072 units across |
| velocity | int32 | |
| mass | uint16 | |
| acceleration sum | 48 bits, 32 fraction bits | per star, in its pipeline |
| a step | v += acc >> (ks + k), x += v >> (ds + k) | rounded, saturating; dt = 2^-k |

That makes G = 2^(18 - ks - ds) in these units. The keys `[` and `]` change k, halving or doubling
the time step without touching anything else. k runs from 0 to 7 and starts at 0, so dt starts at its
longest: `]` only undoes a `[`.

## 87.3 r^-3/2 in fixed point

The hard part of the formula is (r² + ε²)^-1.5. Dividers and square roots are slow and big, but
this one function can be done with a table, because floating point splits it cleanly. Write the
36-bit integer r2 = 2^e (1 + f) with 0 ≤ f < 1 (e is the position of its leading one, found with a
leading-zero count). Then

    r2^-1.5 = 2^(-1.5 e) (1 + f)^-1.5

The second factor only needs f, and a 1,024-entry table of its top 10 bits gives it to 0.05 %.
The first factor is a shift when e is even. When e is odd there is a leftover 2^-1.5, so the table
has a second half with that factor built in: 2,048 entries of 17 bits, one block RAM, shared by
two pipelines through its two ports. Each entry is taken at the middle of its interval,
2^17 (1 + (f + 0.5)/1024)^-1.5, which halves the worst error.

The pipeline then multiplies: F = m T (the mass times the table value, a 17 × 18 multiply), and
P = F d for each of x, y, z (25 × 18 multiplies). The shift that the exponent asks for, 3h - 24
where h = e/2, is applied last, to P, with round-half-up from the bit below. The model
(`gx_model.pair_terms`) does exactly this in integers, and checks that no value ever leaves its
width (`chk_ranges`, run on the worst corners of the world in `test_model.py`).

How good is it? Against double precision, a single star's total force is off by 0.02 % (median)
and 0.05 % at worst, relative to the largest force. A two-star circular orbit closes after a full
turn to within 0.5 % of its radius and 2 degrees of phase, and a 256-star cluster keeps its energy
within 1 % over 300 steps. Below ε² = 2^16 the shift would have to be negative, so the pipeline
stops at zero: close pairs then pull a little more weakly than the law, never more strongly.

## 87.4 The force pipeline

`gx/rtl/gx_pipe.sv` is the formula as 20 stages, one pair a clock:

| stages | work |
|---|---|
| 1 | d = x_j - x_i (three 18-bit saturating subtractions) |
| 2..6 | r2 = dx² + dy² + dz² + ε², three DSP slices chained through their cascade ports |
| 7..9 | leading-one of r2 → e; the table address {e & 1, 10 bits of f}; the shift 3h - 24 |
| 10..11 | the table's block RAM read (two registers) |
| 12..14 | F = (m T + 256) >> 9 |
| 15..17 | P = F d, three DSPs |
| 18..19 | P >> shift, with the rounding bit |
| 20 | add into the 48-bit sums |

Seven DSP slices a pipeline, 224 for 32 pipelines, out of the chip's 240. That is the real limit on
how many pipelines fit, and why there are 32.

## 87.5 The schedule: one stream, 32 listeners

Each pipeline holds one star, i, for a whole **pass**. The engine streams every star j past all
32 at once, one a clock, from the position memory: a broadcast through a small register tree so
that one memory output can drive 32 pipelines at 100 MHz. After N clocks each pipeline holds the
total force on its star. Then the next 32 stars take their places and the stream starts again.

A pipeline catches its next star from the stream itself: each star in the stream carries a tag
saying which pipeline should keep it for the next pass (`sh`, `shk`), so loading costs no extra
clocks. The first 32 stars come from a short mini-pass at the start of each step. When a pass
ends, the 32 results shift out one a clock along a chain to the update unit, which does the kick
and drift for each star and writes it back, while the next pass is already running.

That needs two copies of the positions. The pipelines must see every star's old position for the
whole step, but the update unit is already writing new ones. So the positions are double-buffered:
the step reads bank A and writes bank B, and the next step swaps. A whole step at N stars takes

    ceil(N / 32) × max(N, 48) clocks + a few dozen

(`gx_model.step_time`, which the tests compare with the RTL's own clock counter). Passes shorter
than 48 stars are padded, so that a pipeline's result never comes out before its previous one has
shifted away.

| stars | clocks a step | steps a second |
|---:|---:|---:|
| 1,024 | 32,863 | 3,043 |
| 2,048 | 131,167 | 762 |
| 4,096 | 524,383 | 191 |
| 8,192 | 2,097,247 | 47.7 |

## 87.6 Where 8,192 comes from

Each star needs its 54-bit pipeline position twice (the two banks), 18 bits of mass and colour,
and 138 bits of the rest of its state (the position's fraction bits and the three 32-bit
velocities). At 8,192 stars that is about 2.1 Mbit of the chip's 4.9 Mbit of block RAM. The
framebuffer (320 × 240 × 6 bits) and the 16 force tables take most of the rest. Doubling the star
count would need four times the step time anyway, so 8,192 is where both limits meet.

## 87.7 Drawing without a second copy

The picture needs every star's position every frame, and the position memory's ports are busy. But
the stars already go past, one a clock, in the pass stream. So the renderer simply listens: once
a frame it waits for the start of a pass, then takes each star in the next pass as it goes by
(`gx_render.sv`), projects it, and writes a pixel. While paused, the engine runs passes just for the
renderer.

The projection is a 3 × 2 matrix of rotation and zoom, worked out once a frame by `gx_view.sv` with
one shared multiplier (nine products, four clocks each), and applied by five DSPs in the renderer.
Yaw and pitch are 8-bit angles (256 to a turn) through a sine table; zoom is 2^(z/8) through a
table and a shift.

Each pixel stores a colour (2 bits) and a brightness (4 bits). A star writes full brightness. The
**trails** come from the VGA scan: the last time a pixel is shown in a frame, the VGA side writes it
back a little darker, through the framebuffer's other port. With trails off it goes straight to
black; with long trails it fades over 15 frames, and moving stars leave streaks.

## 87.8 Ethernet and the keyboard

The network side (`gx_udp.sv`, UDP port 28940) sits on netstack's UDP interface at 50 MHz, while the
engine runs at 100 MHz. Both clocks come from one MMCM and are edge-aligned, so commands can cross
with a simple toggle handshake: the network side sets the command's fields and flips `cmd_t`; the
core does the command and flips `cmd_a` to match. The fields never change while the two differ, and
timing analysis checks the paths between the clocks like any other.

Stars load 52 to a datagram (28 bytes each, inside one Ethernet frame). A load or read-back only
happens between steps, so the PC pauses first. The 'S' command runs a fixed number of steps and
answers when they are done, which is what the board check uses: load a disc galaxy, run 50 steps,
read every star back, and compare with the model bit for bit (`gx_host.py check`).

The keyboard comes from the Nexys A7's USB-to-PS/2 bridge, decoded by the synthesizer project's
PS/2 receiver (guide 53). The arrows turn the view, W A S D pan, Q and E zoom; keys held move
the view once a frame, so the speed doesn't depend on the keyboard's repeat rate.

## 87.9 Checks

| check | what it shows |
|---|---|
| `make -C gx model` (12 tests) | forces vs double precision; the table's error; widths at the world's corners; a two-body orbit; a cluster's energy, momentum and agreement with a double-precision run; a disc that stays a disc; the projection vs floating point |
| `make -C gx test` (7) | the engine vs the model bit for bit: star counts on both sides of the pass sizes (1, 31, 32, 33, 47, 48, 49, ...), all 8,192 stars with 32 pipelines, saturation at the edge of the world, settings changed between steps, loads between steps, the render stream |
| `make -C gx board` (2) | the whole board top, with a PC on its RMII pins: a galaxy loaded and read back over UDP, steps equal to the model, bad datagrams counted, run and pause, keys pressed on the PS/2 pins, and a VGA frame taken off the pins equal to the model's picture |
| `make -C formal gx_udp` | for any datagrams at any pace, any reply back-pressure and any core timing (bounded): a new command only after the last is taken, its fields held still; the stack kept waiting only on the core; loads and reads only inside the range the datagram named (never past 8,191), and an 'L' loads exactly the stars it carried; AXI-Stream replies of the right length |

The test that loads stars between steps found a real bug before any of this reached the board:
stars beyond the current count kept a stale position in the bank that wasn't current, so raising
the count picked up old positions. Loads now write both banks, and a new count copies the current
bank to the other before it is acknowledged.

## 87.10 What it reaches on the chip

Vivado 2023.2, xc7a100t, 32 pipelines, at ab017b5 (the reviewed head):

| | |
|---|---|
| timing | 100 MHz met: WNS +0.485 ns, WHS +0.021 ns (the 50 MHz network side +4.518 ns) |
| LUT | 30,949 of 63,400 (49 %) |
| FF | 35,883 (28 %) |
| block RAM | 102 of 135 tiles (76 %) |
| DSP | 233 of 240 (97 %) |
| build | 12 minutes, 0 critical warnings, DRC 0 errors |

The worst path is now plain wire: one register driving the address pins of the framebuffer's block
RAMs across the chip (0 logic levels, 95 % route). The first build met timing by only 0.084 ns:
its worst path was the view update doing zoom, pan step, pan add and clamp in one clock, and the
second was the 100 MHz counters feeding the network stack's checksum through the reply multiplexer
with only half a 50 MHz period to get there. Splitting the view update over two clocks and taking
the counters in on the 50 MHz side first gave 0.4 to 0.5 ns. DSPs are the real ceiling: 233 of 240
are used, so 32 pipelines is the most this chip holds.

The board itself hasn't been run yet. The PC steps are in the README.

## 87.11 Try it

- Change `P` (the board top's parameter, and `GX_P` for the board test) to 16 and see the step time
  double and the DSP count halve.
- Make a scene of your own in `gx_scene.py`: a galaxy falling into a bigger one, or a cluster with a
  black hole (one very heavy star) at its centre.
- The leapfrog keeps energy, but only if dt is small enough. The keys can't make the step longer
  than the default (k = 0), so send the collision with a stronger G instead:
  `gx_host.py send collision --ks 5 --ds 0` is the same pair of galaxies at a step about 5.7 times
  longer. Watch the cores fly apart as the step becomes longer than a close orbit (the model loses
  about 30 % of its energy in 800 steps, and a double-precision run does the same). Send it again
  and press `[` twice at once: at a quarter of the step its energy holds to 0.01 %.
- Turn the sum into a **tree code** (Barnes-Hut): the pipelines stay the same, but the stream sends
  groups of distant stars as one heavy star. How many more stars would fit?
