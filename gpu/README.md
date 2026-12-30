# gpu: a programmable SIMT graphics processor

Shader programs, written in a tiny language or in assembly, compiled on the PC and loaded over
the USB-UART, run once per pixel of a 320 x 240 picture on 16-lane warps in lockstep. Branch
divergence and reconvergence are handled by a hardware stack. The picture goes to VGA (2x),
60 frames a second when the shader is fast enough. No CPU.
Learning guide: [docs/learn/74-gpu.md](../docs/learn/74-gpu.md).

| | |
|---|---|
| `model/gp_isa.py` | sizes, opcodes, encodings, disassembler |
| `model/gp_asm.py` | two-pass assembler (`li`, `mv`, `j`, `nop`, `.equ`, `.data`) |
| `model/gpc.py` | shader compiler: `int` and Q16.16 `fix`, if/else, while, for, return, uniforms, const arrays, sin/cos |
| `model/gp_model.py` | the specification: clock-exact model of the core (barrel, pass kinds, divergence stack) |
| `model/gp_ref.py` | per-thread reference interpreter that knows nothing about warps |
| `model/gp_gen.py`, `gp_pictures.py` | random structured programs; the demo's pictures |
| `shaders/demo.gsl` | the power-up demo (`make mem` compiles it into `mem/`) |
| `rtl/` | `gp_core` (8-warp barrel), `gp_lane` (registers, constants, ALU, multiplier), `gp_simt` (divergence rules), `gp_fb`, `gp_vga`, `gp_uart`, `gp_load` (UART commands), `gp_gpu` (frame loop) |
| `board/`, `constraints/`, `scripts/build.tcl` | Nexys A7 top and the Vivado build |
| `host/gp_load.py` | compile/assemble and load a program, change uniforms, read status (pyserial) |
| `dv/` | model, core and whole-board tests; `../formal/gp_simt/` the stack proofs |

Run: `make -C gpu model | test | board | formal | cov | lint | est | mem | pictures` (see the
Makefile header). Tests need Verilator 5 and `pip install numpy pytest pillow`.

Sizes: 16 lanes (one warp = 16 neighbouring pixels of a row), 8 warps, 16 registers per thread,
2048 instructions, 1024 constant words per lane, 16-entry stack per warp. Clock 100 MHz
(`-clk_mhz 75` or `50` builds an MMCM). Frame times at 100 MHz: plasma 4.2 ms, Mandelbrot
zoom 28 ms (30 frames/s), Julia set 11.6 ms. Open-source estimate (`make est`): ~15.7k LUTs +
1.6k shift registers, 4.9k FFs, 65 DSP48, worst path ~8.45 ns. Vivado 2023.2 (commit 0576fad):
100 MHz met, WNS +0.445 ns, WHS +0.030 ns; 13,109 LUTs, 8,029 FFs, 64 DSP48, 93 of 135 BRAM
tiles (77 RAMB36 + 32 RAMB18). The board has not been run yet.

Board: SW2..SW0 pick the demo effect (plasma, Mandelbrot, Julia, rings, rotozoomer,
divergence map, colour bars), SW15 pauses, BTNC restarts from frame 0, BTNU/D/L/R are the
program's `btn`. 7-segment: frames per second and ms per frame. LEDs: average threads active
per instruction (16 = no divergence); the top two light on an error (undefined opcode, stack
overflow). PC steps: build, program, then
`python gpu/host/gp_load.py my.gsl --port COM6`.
