# gfx: a 3D graphics unit

Triangle setup, a 32x32 tile rasterizer with depth test and Gouraud shading, a tile writer into a
double-buffered 320x240 RGB565 framebuffer in DDR2, and a 640x480 VGA scanout with a 2x2 dither to
the Nexys A7's RGB444. The CPU does the geometry (`fw/gfx3d.h`). The beginner's guide is
[docs/learn/39-3d-graphics.md](../docs/learn/39-3d-graphics.md).

![a frame of the torus](docs/img/torus.png)

**Status: simulation only.** Every framebuffer word and VGA pixel is bit exact with
`model/gfxmodel.py`, in the block tests, the full SoC and the board top. Vivado and a real monitor
are still to do (testplan GFX-08).

## Files

| file | what |
|---|---|
| `rtl/gfx_pkg.sv` | sizes, the 712-bit set-up triangle record |
| `rtl/gfx_setup.sv` | cull, guard band, bounding box, edge functions with the top-left rule, Z/R/G/B planes (one 41x18 multiplier, 8 serial dividers `rtl/gfx_div.sv`) |
| `rtl/gfx_raster.sv` | per tile: walk the list, 8-clock prologue, one pixel per clock, depth test into the tile buffer |
| `rtl/gfx_tbuf.sv` | a tile buffer: 1024 x {RGB565, Z16} |
| `rtl/gfx_drain.sv` | finished tile -> 128-bit DDR2 writes, clearing behind it |
| `rtl/gfx_scan.sv` | VGA timing, row fetch into a line buffer, pixel doubling, dither, buffer swap at vblank |
| `rtl/gfx_unit.sv` | registers, push FIFO, triangle RAM, tile buffer ping-pong, DDR2 port (scan first) |
| `model/gfxmodel.py` | the bit-exact model (setup, raster, scanout) |
| `model/gen.py` | writes `fw/gfx_mesh.h` (the torus: 288 vertices, 576 triangles) |
| `model/geom_host.c` | `fw/gfx3d.h` built for the PC: the triangles the firmware will push |
| `dv/test_gfx.py` | block tests (Verilator + `dv/tb/gfx_tb.sv`) and the board-top test (`dv/tb/gfx_board_tb.sv`) |
| `dv/gfx_soc_test.py` | `make gfx-test`'s checker: every VGA frame off `soc_top` against the model |

## Registers (slot 8, 0x1800_0000)

| offset | name | |
|---|---|---|
| 0x00 | CTRL / STATUS | write: bit 0 RENDER, bit 1 CLEAR (empties the list and the push FIFO; ignored while busy). read: 0 BUSY, 1 SETUP (setup busy or a whole triangle in the FIFO); RENDER waits for setup to take every whole triangle (a part-pushed one waits in the FIFO, CLEAR drops it), 2 SWAP_PENDING, 3 OVERFLOW (list or FIFO), 4 ROOM (a whole triangle fits in the FIFO), 5 VBLANK, 6 DDR2 calibrated |
| 0x04 | CONFIG | bit 0 CULL back faces (reset 1), bit 1 SCAN on (reset 0) |
| 0x08 | FB_BASE | DDR2 byte address of the framebuffer to draw into (16-byte aligned) |
| 0x0C | SCAN_BASE | framebuffer to show, taken at the next vblank |
| 0x10 | BG | background RGB565 |
| 0x14 | TRIS | triangles in the list |
| 0x18 | FRAMES | VGA frames shown |
| 0x1C | DROPPED | triangles dropped by setup (back face, zero area, off screen, guard band) |
| 0x20, 0x24 | PIX_IN, PIX_WR | pixels inside a triangle, pixels that passed the depth test (last render) |
| 0x28, 0x2C | R_CYCLES, S_CYCLES | clocks of the last render, of setup since CLEAR |
| 0x30 | UNDERFLOW | scanout rows that weren't fetched in time |
| 0x40 | PUSH | triangle words, 9 per triangle: per corner {x, y} (12.4 fixed point, 16 bits each), {z16}, {R, G, B} |

A render: CLEAR, push the triangles (poll ROOM every 9 words), RENDER, wait for not BUSY.

## Running

```sh
make -C gfx test       # block tests + board top, ~1 min
make -C gfx cov        # with coverage, ~8 min: 100% line/branch/toggle (waivers in dv/coverage_waivers.txt)
make -C gfx lint
make gfx-test          # the whole SoC on fw/gfx.c, 3 frames, ~20 s
make -C gfx picture    # gfx-test, then keep a frame as docs/img/torus.png
study/timing/gfx/run_gfx.sh   # Yosys size and path estimate (needs the guide 31 tools)
```

On the board (untested): `vivado -mode batch -source scripts/build.tcl -tclargs -top nexys_a7_gfx_top -prog gfx`,
a VGA monitor on the VGA port; SW7..0 = number of frames (0 = forever), SW8 freezes the rotation,
the 7-segment shows the render time in microseconds.

## Numbers (simulation, estimates)

- Per torus frame: ~255 triangles kept, ~321 back faces dropped, ~32,700 pixels; CPU geometry
  181k cycles, push 72k, render 140k (setup overlaps the push). Display limited at 60 frames/s.
- Yosys, unit alone: ~5.3k LUT, 3.2k FF, 8 DSP48, 14 RAMB36; worst path 8.4 ns estimated
  (`study/timing/results/gfx_paths.txt`).
