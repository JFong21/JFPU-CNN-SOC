# 71. A real-time ray tracer in hardware

`rtrace/` turns the Nexys A7 into a ray tracer. Eight shiny spheres stand on a checkered
floor that reflects them; the sun casts their shadows; a mirror ball shows the whole scene
bent around it. The FPGA traces every pixel of a 320 x 240 picture 60 times a second, and
you fly the camera through the scene with a USB keyboard. There is no CPU and no GPU: the
rays are followed by RTL.

What you'll meet:

- how ray tracing works: primary rays, the nearest hit, normals, diffuse and specular
  light, shadow rays, mirror rays
- why a ray tracer is a very different machine from the triangle rasterizer of guide 39
- fixed-point 3D maths: choosing binary points, where precision is lost, and a numerically
  stable ray-sphere test
- square roots and division one bit per clock, and 1/sqrt from a table plus Newton's method
- a **barrel pipeline**: 43 threads taking turns in one 43-stage ring, so a deep pipeline
  is busy every clock with no hazards and no stall logic
- a bit-exact reference model in numpy that renders the same frame in seconds
- random scenes finding a bug that a hand-made scene never shows

## 71.1 Following light backwards

A camera sees a pixel because light from somewhere in the scene arrived through it.
Ray tracing works backwards: for each pixel, send a **ray** from the eye through that pixel
into the scene, and ask what it hits first.

```
     eye ----> pixel ----> ray ----> nearest hit?
                                        |
                       no: sky colour   |  yes: what colour is the surface there?
                                        v
                    light from the sun? (shadow ray towards the sun: blocked?)
                    a mirror? (mirror ray: trace again from here)
```

At a hit we need the surface's **normal** n (the unit vector straight out of the surface)
and the direction L towards the sun:

- **diffuse** light: a matte surface is as bright as the sun is overhead, `max(n.L, 0)`
- **ambient** light: a little everywhere (0.18 here), so shadows aren't black
- **specular** highlight: a shiny surface shows a bright spot where the mirror direction
  r points at the sun, `max(r.L, 0)^32` (the power makes the spot small)
- **shadow**: before adding the sun's light, trace a ray from the hit towards the sun; if it
  hits anything, the point is in shadow and gets only ambient light
- **reflection**: a mirror shows what the ray `r = d - 2 (d.n) n` sees. Trace it like a new
  ray and mix: `colour = (1 - k) local + k reflected`, k the surface's reflectivity

Each reflection is another round of "nearest hit, shadow ray, maybe reflect". The board
allows up to 2 reflections (3 with SW3), so a pixel takes up to 3 rays and 3 shadow rays.

## 71.2 Rays vs triangles: two ways to draw 3D

Guide 39's graphics unit is a **rasterizer**: it takes each triangle, works out which pixels
it covers, and keeps the nearest one per pixel in a depth buffer. That is object order:
"for each triangle, for each pixel it covers". A ray tracer is image order: "for each pixel,
for each object". Rasterizers are why games run fast (one pass over the triangles, all
parallel), but shadows and mirrors are hard for them: a reflection needs the scene drawn
again from the mirror's point of view. In a ray tracer they are the same operation as the
first ray, so they come almost for free; the cost is testing every ray against every object.

With 8 spheres and a floor that's fine. Real ray tracers with millions of triangles sort
the scene into a tree of boxes (a BVH) so a ray tests only a few dozen objects; that's the
part of a modern GPU's "RT cores" that's done in hardware.

## 71.3 The scene and the numbers

The scene (`rtrace/model/rt_model.py`, `DEFAULT_SPHERES`): a big mirror sphere, red, green,
blue, yellow (bouncing), orange (orbiting the mirror), purple and chrome spheres, a floor of
1 m squares at y = 0, the sun up and behind your left shoulder, a sky that's pale at the
horizon and deep blue overhead. x is right, y up, z forward; 1 unit is 1 m.

An FPGA has no floating-point hardware worth using here, so every number is an integer with
an agreed binary point (**fixed point**, guide 2):

| quantity | format | range | resolution |
|---|---|---|---|
| positions, distances t | 24 bits, 12 fraction bits ("Q.12") | +-2048 m | 0.24 mm |
| directions, normals, dot products | 18 bits, 16 fraction bits ("Q.16") | +-2 | 1.5e-5 |
| camera steps per pixel | 18 bits, 24 fraction bits | | |
| colours | 8 bits per channel, sums with 4 extra fraction bits | | |
| weights, reflectivity | 0..256 (256 = 1.0) | | |

18 bits for directions isn't an accident: a DSP48 multiplier is 25 x 18 bits, so a
position (up to 25 bits) times a direction (18 bits) is exactly one DSP.

The world is limited so the widths are enough: the camera stays within +-60 m in x and z
and below 30 m, spheres have radius 0.5 to 15.9 m, the floor is drawn out to 128 m (then
sky). The model checks every intermediate result against its RTL width (`chk()`), and
`make -C rtrace model` renders 300 random scenes to prove nothing overflows.

## 71.4 The maths of one ray

**Primary ray** (`rt_gen.sv`). The camera has a forward unit vector f, and right and up
vectors scaled to half a pixel on the image plane (made once per frame by `rt_scene.sv`
from the heading and pitch with a sine table). Pixel (x, y) looks along
`v = f + (2x - 319) right + (239 - 2y) up`, which isn't unit length. Normalizing needs
`1/sqrt(|v|^2)`: for a 60 degree view |v|^2 is between 1 and 1.52, so a 256-entry table gives
a first guess good to 0.1%, and one Newton step `y1 = y0 (3 - q y0^2) / 2` squares the
error away (2^-14 left). That's 15 multipliers and 23 pipeline stages.

**Ray vs sphere** (`rt_sphere.sv`). A sphere is all points at distance r from its centre c.
The textbook test solves a quadratic: with `oc = o - c` and unit d, `b = oc.d`,
`disc = b^2 - |oc|^2 + r^2`, hit at `t = -b - sqrt(disc)`. In fixed point this is bad: at
7 m, b^2 and |oc|^2 are both about 49 m^2, and their difference (under 1 m^2 for a small
sphere) loses the low bits of both, about 1 cm of error. The first version of this design
did that and the sphere normals came out 2% too long. The stable form never subtracts two big
squares:

```
b = oc . d                 where along the ray it passes closest to the centre
h = oc - b d               centre -> that closest point (|h| = how far the ray misses by)
disc = r^2 - |h|^2         (half the chord)^2, < 0: miss
t = -b - sqrt(disc)        or -b + sqrt(disc) if the origin is inside the sphere
```

|h| is at most r for a hit, so the squares are small and exact. 9 multipliers, then the
square root.

**Square root, one bit per clock** (`rt_isqrt` in `rt_prims.sv`). The schoolbook method in
base 2: decide the result bits from the top. Keep the root so far r and the remainder
`x - r^2`; for the next bit b, the root grows by 2^b if `(2r + 2^b) 2^b` still fits in the
remainder. Each stage is one compare and one subtract, 16 stages for a 32-bit input. The
divider for the floor test (`rt_div`, `t = oy / -dy`) is the same idea: subtract `den << b`
where it fits, one quotient bit per stage, 19 stages.

**Shading** (`rt_shade.sv`, 40 stages, 32 multipliers): hit point `p = o + t d`, normal
`n = (p - c) / r` (a multiply by a stored 1/r), `n.L`, the mirror direction, the highlight
(5 squarings), the floor's checker colour (`p.x` and `p.z` bit 12 is which 1 m square)
fading to grey with distance so the far floor doesn't shimmer, the sky colour. The next
rays start 1/64 m off the surface along n, or they would hit the surface they start on.

**Seen from inside.** You can fly the camera into a sphere, and floor points right under a
sphere's contact start their bounce rays inside it. There the hit is the far root, and the
outward normal `(p - c) / r` is wrong: the next rays would start 1/64 m *outside* the wall,
the shadow ray would miss the sphere it is in, and the mirror ray would leave through the
wall, so the sphere looked like tinted glass. The sphere unit reports which root it took
(`ins`), the thread carries it, and the shader negates 1/r for such hits: the normal points
at the centre, the inside is in shadow, and mirrors reflect only the inner wall. A
floating-point model alone would not have caught it: the first version of both models had
the same mistake, and the RTL matched them bit for bit.

One more fixed-point lesson: the mirror direction `d - 2 (d.n) n` comes out ~1e-3 off unit
length because n is only that exact. That sounds harmless, but the sphere test assumes |d|=1
and its error grows with distance; random scenes with three bounces made rays 20% too short
and overflowed a register. One Newton step from 1, `r (3 - |r|^2) / 2`, three multipliers,
fixes it for good. The board's own scene never showed the problem.

**Light** (`rt_light.sv`, 16 stages): `I = ambient + (1 - ambient) n.L`, local colour
`base I + spec (r.L)^32`, faded into the horizon colour beyond 64 m on the floor, added to
the pixel with weight `w (1 - k)`; the mirror ray continues with weight `w k`. Finally the
8-bit colour is cut to the board's 4 bits per channel with a 4 x 4 ordered dither, which
looks like many more colours from a normal viewing distance.

## 71.5 The barrel: 43 threads in one ring

Each step above is a long pipeline: a sphere test takes 35 clocks, shading 40. A ray needs
several steps in a row, and each depends on the last (you can't shade before you know the
nearest hit). A normal pipeline would stall 40 clocks between steps.

The trick (`rt_core.sv`) is to work on 43 pixels at once and let them take turns:

```
         +------------------------------------------------------------+
         |                                                            |
   S0 -> S1 -> [ rt_gen | rt_sphere x2 | rt_plane | rt_shade | rt_light ] -> S41 -> CA -> S42 -> CB
  ring    fetch          all units, 40 clocks, every thread             next   dispatch
 register spheres        (the thread's record waits beside them)        state  pixels
```

A **thread** is one pixel being traced, a 315-bit record (`thr_t` in `rt_pkg.sv`): the ray,
the nearest hit so far, the colour so far, the weight, what to do next. The ring is exactly
43 stages long and holds 43 threads, one per stage. Every clock one thread enters the units,
and it comes back round 43 clocks later, just in time for its next step. So:

- every unit is busy every clock (no bubbles), whatever mix of steps the threads are on
- a thread can never meet its own unfinished result: no hazards, no forwarding, no stalls
- all the units run on every thread; the next-state logic (CA) keeps only what this
  thread's step asked for. Simpler than steering threads to units, and the units are cheap
  next to what a stall would cost

The steps (`op`):

| op | units used | next |
|---|---|---|
| GEN | rt_gen | TEST |
| TEST | rt_sphere x2 (spheres obj, obj+1), rt_plane | TEST (next pair) or SHADE; a shadow ray: SHADE2 as soon as anything blocks the sun |
| SHADE | rt_shade | sky: pixel done; hit: TEST (shadow ray) or SHADE2 if the surface faces away |
| SHADE2 | rt_light | TEST (mirror ray) or pixel done |

When a pixel is done, CB writes it to the framebuffer and gives the thread the next pixel
(as a GEN). This is the same idea as a **barrel processor** (the CDC 6600's peripheral
processors, Sun's Niagara, GPU warps): many threads hide one long latency.

The board's scene takes 16.7 steps per pixel: 1,282,895 clocks a frame, 12.8 ms at 100 MHz,
so the picture runs at the monitor's full 60 frames per second. With one sphere unit it was
28.9 steps, 22 ms, which only gives 30 frames per second (a frame must wait for a vsync
before it is shown).

## 71.6 Frames, keyboard, VGA

`rt_fb.sv` holds two 320 x 240 pictures of 12-bit pixels in block RAM (60 RAMB36). The
tracer writes the back picture while the VGA scan (`rt_vga.sv`, 640 x 480, each pixel shown
2 x 2) reads the front one; they swap in vertical blanking, so you never see half a frame.
The frame loop in `nexys_a7_rt_top.sv`: setup -> render -> wait for blanking -> swap.

Setup (`rt_scene.sv`, ~110 clocks with one shared multiplier) moves the camera by the keys
held (`rt_keys.sv` turns PS/2 make/break codes into held flags), scaled by how many vsyncs
went by, so the speed doesn't depend on the frame rate; moves the orbiting and bouncing
spheres; and works out the camera vectors.

| control | what |
|---|---|
| W/S or Up/Down | forward / back |
| A/D | sideways |
| Q/E or Left/Right | turn |
| PgUp/PgDn | look up / down |
| R/F | rise / sink |
| Home or BTNC | back to the start |
| BTNU/BTND, BTNL/BTNR | forward / back, turn |
| SW0, SW1, SW2, SW3 | reflections off, shadows off, stop the animation, 3 bounces |
| 7-segment | frames per second, last frame's render time in ms |

Try SW0 and SW1 to see what reflections and shadows add, and watch the render time.

## 71.7 How it's checked

`rt_model.py` is the specification. It renders a frame with numpy (every pixel at once, a
second for 320 x 240) using exactly the RTL's integers, shifts and saturations, so the RTL
must produce **the same pixels bit for bit**, and the same number of thread steps:

- `make -C rtrace model`: the fixed-point model against a floating-point ray tracer of the
  same scene (`render_float`): a peak signal-to-noise ratio above 28 dB after a 4 x 4 blur
  (dither and checker aliasing set the floor); unit primary rays; number ranges on 300 random
  scenes; camera rules
- `make -C rtrace units`: square root and divider against Python on 40,000 inputs
- `make -C rtrace test`: the core against the model. The board's scene at full size, 320
  random scenes (0..8 spheres of any size and material, random sun, floor, camera, bounces,
  shadows on/off, 1 or 2 spheres a pass), hand-picked edge cases (camera inside a sphere, no
  spheres, all mirrors, a sun on the horizon), and the camera after 120 random key sets
- `make -C rtrace board`: the whole board top with only its pins driven: PS/2 scan codes in,
  the VGA picture captured off the pins and compared with the model for the camera of the
  frame on screen, the 7-segment display read off its pins, the 75 MHz build

Two bugs were found this way. The full-size frame first differed from the model in one
pixel: a highlight that went past 17 bits (r.L slightly above 1, raised to the 32nd power),
now clamped to 1 in both. And random scenes with three bounces found the mirror-direction
drift of 71.4, as a model overflow, before the RTL ever ran them; the board's own scene
never showed it.

## 71.8 Timing

Planned for 100 MHz from the start: every multiply is a DSP48 with its three pipeline
registers, every wide add gets its own stage, the square root and divider do one bit per
stage, and the RAM addresses are registered before they fan out to 60 block RAMs. Deep
pipelining is cheap here because the barrel hides latency completely: more stages only
means more threads in flight. If Vivado can't close 100 MHz, `-clk_mhz 75` builds with an
MMCM (30 frames per second; the model and the tests are the same).

The open-source estimate (`make -C rtrace est`, guide 31) puts the worst path at about
6.7 ns, a shift register feeding the CA next-state logic. The first estimate was 7.9 ns
through the reciprocal square-root table in rt_gen; one more register in front of the table,
precomputing the camera products in rt_scene, and keeping the delay lines' first and last
stages in flip-flops (`srl_style`) took it down. nextpnr-xilinx says 76-81 MHz, but it has
read 30-45% slow against Vivado on this repository, so only Vivado will tell.

Vivado 2023.2 did tell (commit 55281f5, default effort): 100 MHz met with 0.297 ns to spare
(hold +0.013 ns), 7,886 LUTs (1,607 of them as shift registers and LUT RAM), 8,733 flip-flops,
61 block RAMs and 83 DSP48s. The slowest paths aren't in the tracer at all: they are the
framebuffer's registered address bits fanning out to the block RAMs, with no logic between and
almost all of the delay in the wires. The tracing pipeline isn't in the worst 20. If a change ever
pushes those over, the fix is one more copy of the address register per group of RAMs.

## 71.9 Things to try

- Add a light colour, or a second light (a second shadow ray per hit).
- Add a box or a cylinder: a new unit beside rt_sphere and a new candidate in CA.
- Soft shadows: jitter the shadow ray's direction per frame and average.
- Anti-aliasing: 4 rays per pixel at 1/4 the frame rate.
- Load scenes over the UART into `rt_scene`'s cfg port (the testbench already does).
