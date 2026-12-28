# 39. A 3D graphics unit

A 3D picture on a screen is a pile of triangles. Software works out where each corner lands on
the screen and what colour it is; hardware then fills in every pixel inside each triangle, keeps
the nearest one where triangles overlap, and sends the finished picture to the monitor. This
guide builds that hardware for the Nexys A7: a **triangle rasterizer** with a **depth test** and
**Gouraud shading** (colours blended smoothly between the corners), drawing into a **double-buffered
framebuffer** in DDR2 that a **VGA scanout** shows at 640x480. The demo is a spinning, lit torus.

![a frame of the torus, as it comes off the simulated VGA pins](../../gfx/docs/img/torus.png)

Files: `gfx/` ([README](../../gfx/README.md)), `fw/gfx.c`, `fw/gfx3d.h`, `board/nexys_a7_gfx_top.sv`.
The spec of truth is `gfx/model/gfxmodel.py`; the RTL matches it bit for bit, every framebuffer
word and every VGA pixel. **Every result here is from simulation.** Vivado has not been run and
nothing has been on a monitor.

## 39.1 Who does what

| step | where | why there |
|---|---|---|
| rotate, project, light 288 corners | CPU (`fw/gfx3d.h`) | few numbers, many different formulas: software is cheap and easy to change |
| set up each triangle (edges, slopes) | hardware, `gfx_setup` | ~32 multiplies and 8 divides per triangle, 576 triangles a frame |
| fill pixels, depth test, blend colours | hardware, `gfx_raster` | ~33,000 pixels a frame, the same few additions each |
| write finished pixels to DDR2 | hardware, `gfx_drain` | 150 KB a frame |
| send pixels to the monitor | hardware, `gfx_scan` | 25 million pixels a second, on time, forever |

The split follows the counts. Per frame the CPU handles 288 vertices; the hardware handles
33,000 pixels plus 18 million scanout pixels a second. On this RV32IM core the geometry takes
181,000 cycles and pushing the triangles 72,000; the hardware renders in 140,000. At 100 MHz
that is ~4 ms of work, so the demo runs at the monitor's 60 frames a second with time to spare.

## 39.2 Numbers on the screen: fixed point

Corners arrive as 12.4 fixed point: x = 1000 means pixel 62.5. A sixteenth of a pixel is fine
enough that slow rotation doesn't make edges jump (try 1/1 and watch them crawl). Pixel (px, py)
is sampled at its centre, (16 px + 8, 16 py + 8). Depth is 16 bits (0 near, 65535 far), colours
8 bits each. One triangle is 9 words: x, y, z, colour for each of three corners.

The screen is 320x240 in RGB565 (5 bits red, 6 green, 5 blue: two bytes a pixel, 150 KB a
frame). That fits DDR2 easily, and the scanout doubles every pixel to 640x480.

## 39.3 Inside or outside: edge functions

For an edge from A to B, the **edge function** E(x, y) = (yA - yB) x + (xB - xA) y + c is zero on
the line, positive on one side, negative on the other. A pixel is inside a triangle when all three
edge functions are >= 0. The key property: E is **linear**. Moving one pixel right adds the same
number every time (16 (yA - yB) in our units), so the inner loop needs only additions:

```
E(x+1, y) = E(x, y) + 16 (yA - yB)
```

Two neighbouring triangles share an edge. A pixel centre exactly on it must be drawn by one of
them, never both (a double-drawn pixel shows up as a seam in see-through surfaces, and our
`PIX_IN` counter would be wrong) and never neither (a crack). The **top-left rule** decides:
a centre on an edge counts only if the edge is a top edge (horizontal, above) or a left edge.
In the setup that is a single `- 1` on the edge's constant term for the other edges, so the test
stays `E >= 0`. `test_shared_edges` draws a jittered 8x8 mesh and checks every pixel of the square
is drawn exactly once.

**Back faces.** The sign of the triangle's doubled area, (x1 - x0)(y2 - y0) - (x2 - x0)(y1 - y0),
says whether the corners run clockwise or anticlockwise on the screen. For a closed object, the
triangles facing away run the other way round. `CONFIG.CULL` drops them (about 320 of the
torus's 576 every frame); with culling off they are drawn with two corners swapped.

## 39.4 Colours and depth: more planes

Depth and each colour are also linear across a triangle, so they work the same way: a value at
pixel (0, 0) plus a step per pixel in x and in y. The slope of an attribute a is

```
da/dx = ((a1 - a0)(y2 - y0) - (a2 - a0)(y1 - y0)) / area
```

and similar for y. This is the only division, done once per triangle per slope: 8 slopes, each a
40-bit result with 20 fraction bits. `gfx_setup` runs eight small serial dividers side by side
(one quotient bit per clock, 54 clocks) and one shared 41x18 multiplier for everything else
(32 products, each on a 4-clock schedule).

Why 20 fraction bits and 40 bits in all? Adding a slightly wrong slope 320 times drifts. With 20
fraction bits the drift across the screen stays below one unit of the final 8- or 16-bit value,
and the model and RTL use the same integer arithmetic, so they agree exactly anyway. The values
are allowed to wrap around modulo 2^40 outside the triangle: only inside pixels are ever used,
and there the true value fits. `test_extreme_triangles` throws a needle of area 1/256 pixel^2 at it,
whose slopes are around 2^51.

A **guard band** of +-1024 pixels (16384 in 12.4) keeps every product inside the multiplier;
triangles beyond it are dropped and counted. The CPU's projection keeps the torus well inside.

## 39.5 Tiles: keeping depth off the DDR2

The obvious design keeps a depth value per pixel in DDR2 next to the colour. Every drawn pixel
then reads depth, compares, and writes depth and colour back: three DDR2 accesses per pixel, in
random order. DDR2 hates random order.

Instead the screen is cut into **tiles** of 32x32 pixels (10x8 of them; the last row is 16 lines
high). The raster draws one tile at a time into an on-chip **tile buffer**: 1024 entries of
{colour, depth}, one block RAM. For each tile it walks the whole triangle list, skips the
triangles whose bounding box misses the tile, and for the rest:

1. **prologue** (9 clocks): the seven functions (3 edges, depth, R, G, B) at the tile's first pixel,
   `base + sx * x + sy * y`, by a small multiply each;
2. **scan**: one pixel per clock across the overlap of the box and the tile, each function stepped
   by one addition;
3. **pixel pipeline**: inside? clamp the values, pack RGB565, read the buffer, keep the pixel if
   `z < stored z`, write.

Depth never leaves the chip. When the tile is done, `gfx_drain` copies its colours out to DDR2 as
128-bit words in address order (the friendliest access DDR2 has), and clears the entry behind it to
the background colour and depth 0xFFFF. Two tile buffers ping-pong: the raster draws tile n+1 while
tile n drains. The triangle list (512 set-up triangles, 712 bits each) sits in its own block RAMs.

The price: each triangle is visited once per tile it touches, and each tile walks the list. For
the torus that is cheap (a few hundred triangles, 80 tiles); for scenes with thousands of
triangles a real GPU sorts them into per-tile bins first (look up "tile-based deferred rendering").

## 39.6 Two framebuffers and a scanout that is never late

The monitor takes a pixel every 40 ns whatever happens. `gfx_scan` makes 640x480 at 60 Hz from
100 MHz (a pixel every 4 clocks), reads one framebuffer row of 40 words from DDR2 two VGA lines
ahead into a line buffer, and has priority over the tile writes on the DDR2 port. Each row is shown
on two lines and each pixel twice, and RGB565 becomes the board's RGB444 with a 2x2 ordered dither:
the four pixels of a 2x2 block get different small offsets (a Bayer pattern) before the low bits are
cut off, so the block averages back to the 5- and 6-bit value.

**Double buffering**: the CPU draws frame k+1 into one framebuffer while the monitor shows frame k
from the other. Writing `SCAN_BASE` doesn't switch at once; the new base is taken at the start of
the next vertical blank (STATUS.SWAP_PENDING until then), so the screen never shows half of one
frame and half of the next. `test_double_buffer` checks that off the pins.

If the DDR2 ever answers too slowly the line buffer runs dry; `UNDERFLOW` counts it (0 in every
normal test; `test_scan_underflow` makes the memory refuse everything to prove the counter and the
sync timing).

## 39.7 The CPU's side

`fw/gfx3d.h` does, per frame, in integers only:

- a rotation matrix from two angles (sine table, Q14), applied to 288 vertices and normals;
- perspective: x_screen = cx + f x / z, with an integer divide (the M extension);
- depth for the hardware: z16 = A - B / z, so near things get more of the 16 bits (equal steps
  in 1/z are equal steps on the screen, the same reason real GPUs store 1/z);
- lighting per vertex: diffuse (N.L) plus a Blinn-Phong highlight ((N.H)^32 by five squarings),
  scaling the vertex colour.

The same header compiles on the PC (`gfx/model/geom_host.c`) and produces the identical 9 words
per triangle, which is how the full-chip test knows what every frame must look like.

The loop (`fw/gfx.c`): transform; `FB_BASE` = the back buffer; `CLEAR`; push 576 triangles
(polling `STATUS.ROOM`, a 64-word FIFO); `RENDER`; wait for not BUSY; `SCAN_BASE` = that buffer;
wait for the swap. Setup runs while the CPU is still pushing, so it costs no time of its own.

## 39.8 Checking it

| test | what it proves |
|---|---|
| `make -C gfx test` (16 block tests, ~1.5 min) | random scenes with and without culling, the mesh, the full list, push overflow and CLEAR, RENDER with a part-pushed triangle, DDR2 stalls (30% and 90% refused, the second filling the tile writer's queue), a framebuffer at the top of the 128 MB, register read-back, double buffering, and the board top from its VGA pins: all bit exact |
| `make gfx-test` | the whole SoC running `fw/gfx.c`: every VGA frame off `soc_top`'s pins equals a model frame, in order, and the firmware's counters match |
| `make -C gfx cov` | 100% line, branch and toggle coverage of the unit, with each waived point explained in `gfx/dv/coverage_waivers.txt` |

Things the tests found while this was built: the tile writer's clear mode stayed on after the
first frame and blocked tile 0; CLEAR left a half-pushed triangle in the FIFO, which would have
shifted every later triangle by a few words (CLEAR now empties the FIFO and abandons a triangle in
setup); the first capture at reset started mid-frame. The review found two more: RENDER waited
for an empty FIFO, so a part-pushed triangle hung the unit for good (CTRL, CLEAR included, is
ignored while busy; RENDER now waits only for the whole triangles), and the tile writer's full
queue had never been tested (now DDR2 refusing 90% of commands).

## 39.9 Size and speed (estimates)

From `study/timing/gfx/run_gfx.sh` (Yosys, guide 31's calibration): the unit alone is about
5,300 LUTs, 3,200 flip-flops, 8 DSPs and 14 RAMB36 (10 for the triangle list, 2 tile buffers,
the line buffer, the push FIFO in LUT RAM). The first estimate had a 12.9 ns path: the setup used
the multiplier's sum in the same clock it was added, and computed the bounding box from the corners
in one go. Giving each its own clock (one more clock per product, and two register stages for the
box, which isn't needed for 8 clocks anyway) brought the worst path to 8.4 ns, against 10 ns at
100 MHz. The first Vivado build of the board top then missed by 0.63 ns from the triangle RAM
through the 7:1 pick of the prologue function into its multiply, so the function now gets its own
register a clock before the multiply (one more prologue clock per triangle and tile, same pixels).

## 39.10 Try this

- Make the tiles 16x16: four times as many list walks, a quarter of the tile RAM. Count the cycles.
- Texture mapping: one more pair of planes (u, v) and a small texture ROM read per pixel. Why does
  it look wrong under perspective, and why do real GPUs interpolate u/z, v/z and 1/z instead?
- Bin the triangles per tile during setup so the raster stops walking the whole list for every tile.
