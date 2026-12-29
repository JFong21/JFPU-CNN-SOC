# manycore: 16 RISC-V cores on a network-on-chip

A 4 x 4 grid of tiles, each an RV32IM core (`ip/riscv-core`) with 8 KiB of code and 16 KiB of
data memory and a network interface, joined by a mesh of 5-port wormhole routers with XY
routing. No shared memory: cores talk by packets. Tile 0 also has the UART console. Guide:
`docs/learn/66-many-core-chip.md`.

```
rtl/noc_pkg.sv      flit format, port numbers, xy_route
rtl/noc_router.sv   one router: 2-flit input buffers, XY route, round-robin output holding, crossbar
rtl/noc_mesh.sv     W x H routers wired to their neighbours
rtl/noc_fifo.sv     block-RAM FIFO (the receive buffer)
rtl/noc_ni.sv       network interface: TXDATA / SEND / STATUS / RXDATA / ID / LED registers
rtl/mc_tile.sv      core + network interface (+ the UART's port on tile 0)
rtl/mc_soc.sv       W x H tiles on the mesh, the UART
board/              Nexys A7 top (50 MHz MMCM, USB-UART, 16 LEDs = 16 tiles)
fw/                 mc.h (library), demo.c (ping map, Mandelbrot and heat speed-up), nitest.c
model/mc_model.py   the demo's results in Python
dv/                 test_noc.py (random traffic on meshes, scoreboard), test_demo.py (whole chip)
formal/             router + network interface proofs, mesh bounded checks, cdg.py (no deadlock), mutate.py
scripts/build.tcl   Vivado build, constraints/ the XDC
```

```
make -C manycore run              # the demo on the 4 x 4 chip in Verilator (~1.5 min)
make -C manycore W=2 H=2 run      # another grid;  PROG=nitest for the interface self-test
make -C manycore test             # random-traffic network tests (~6 min on 4 cores with -n 4)
make -C manycore demo-test        # the whole chip: nitest on 4 grids, demo on 2 x 2 and 4 x 4
make -C manycore/formal           # router proofs (16 kinds of position) + interface proof + mesh checks + link graph (~40 min)
python3 manycore/formal/mutate.py # 7 broken routers + 6 broken interfaces, each must fail a proof
make -C manycore est              # open-source size/timing estimate (ESTIMATES, guide 31)
```

Status: Vivado 2023.2 built the first version (33c64c3): 53,475 LUTs (84%), 33,904 FF, 104 BRAM,
64 DSP, 50 MHz met (WNS +5.045, WHS +0.024 ns), slices 97.4% full. Board: not run yet. Current
version not yet through Vivado (estimate ~47.8k Yosys LUTs
with the tiles' registers in LUT RAM (`RF_RESET=0`), ~60-70% of the part by this repo's
Vivado/Yosys ratios; worst path ~11.4 ns est at a 50 MHz clock).
Tools: Verilator 5.020, riscv64-unknown-elf-gcc, pytest (+ pytest-xdist), formal/setup.sh, and
a yosys-abc from a Yosys >= 0.60 build (study/timing/setup.sh) for the PDR proofs.
