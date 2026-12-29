# rtrace: a real-time ray tracer in hardware

Eight spheres on a checkered mirror floor, sun shadows and reflections, traced pixel by pixel
in RTL at 320 x 240 and shown 2x on a VGA monitor; fly the camera with a USB keyboard. No CPU,
no program. Learning guide: [docs/learn/71-ray-tracer.md](../docs/learn/71-ray-tracer.md).

| | |
|---|---|
| `model/rt_model.py` | the specification: a bit-exact fixed-point model (numpy, a frame in ~1 s) and a floating-point ray tracer of the same scene |
| `model/rt_tables.py` | writes `rtl/rt_tables.svh` (constants, sine and 1/sqrt tables, the default scene) from the model |
| `rtl/` | `rt_core` (the 43-thread ring), `rt_gen` (primary rays), `rt_sphere` (x2), `rt_plane`, `rt_shade`, `rt_light`, `rt_prims` (pipelined multiply, delay, square root, divider), `rt_scene` (scene, camera, frame setup), `rt_fb` (double framebuffer), `rt_vga`, `rt_keys`, `rt_seg` |
| `board/`, `constraints/`, `scripts/build.tcl` | Nexys A7 top and the Vivado build |
| `dv/` | model, unit, core and whole-board tests against the model |

Run: `make -C rtrace model | units | test | board | picture | cov | lint | est | tables`
(see the Makefile header). Tests need Verilator 5 and `pip install numpy pytest pillow`.

Clock 100 MHz (no MMCM; `-clk_mhz 75` builds one). The board's scene takes 16.7 thread steps
per pixel, 1.28 M clocks a frame = 12.8 ms, so 60 frames per second. Open-source estimate
(`make est`): ~93 DSP48, ~57 RAMB36 (the framebuffer), ~7k LUTs + 2.6k shift-register LUTs,
5k FFs; worst path ~6.7 ns by the calibrated depth estimate. Vivado 2023.2 (commit 55281f5,
default effort): 100 MHz met, WNS +0.297 ns, WHS +0.013 ns; 7,886 LUTs (1,607 as memory),
8,733 FFs, 61 BRAM, 83 DSP. The board has not been run yet.

Controls: W/S or Up/Down move, A/D sideways, Q/E or Left/Right turn, PgUp/PgDn look up/down,
R/F rise/sink, Home (or BTNC) start position; BTNU/BTND/BTNL/BTNR move and turn. SW0
reflections off, SW1 shadows off, SW2 stop the animation, SW3 three bounces. 7-segment:
frames per second, last frame's render time in ms.
