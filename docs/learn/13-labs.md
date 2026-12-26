# 13. Hands-on labs

Reading only gets you so far. These labs go from "run a script" to "change the hardware",
and each one builds on a guide. They're ordered by difficulty. Labs 1 to 5 need only Python
and numpy. Labs 6 and up need the simulation tools (Verilator, cocotb, the RISC-V GCC, all
installable with `apt` and `pip`; see guide 12), or the board and Vivado.

Each lab says what you should see, so you know when you're done.

---

## Lab 1: watch a convolution become a matrix multiply (guide 3)

```sh
python3 docs/learn/examples/dataflow_demo.py
```

You should see all three methods (im2col, the tile loop, the cycle-level systolic array)
match `intmodel.conv_acc`, and one tile taking 72 + 16 = 88 cycles.

**Try:** in `main()`, change the kernel to 5x5 (`KH, KW = 5, 5`) or to 1x1. It still
matches. The array doesn't care about the kernel shape, and only K changes. Then print
`feeds` for 3x3 and 1x1 and explain the ratio.

## Lab 2: requantize by hand (guide 2)

```sh
python3 docs/learn/examples/quant_demo.py
```

**Try:** change `S` to `S - 1` and `M` to `M // 2` in the requant call. The result barely
changes, since it's the same ratio with less precision. Now change only `S`. What happens to
the output, and why? Then find the smallest `M` change that alters the byte for that pixel.

## Lab 3: cycle counts from the formula (guide 3.5)

```sh
python3 ml/det_netdef.py
```

**Try:** using `RUN_CYCLES = 10 + n_nt*(9 + tiles*(K + 24 + RD_LAT))`, compute by hand the
cycles for detector c3 (24x30x40 → 48x30x40, stride 1, K = 216) and check against the
printout (219,664). Then: if the array had 16 columns (16 kernels per tile), what would
c3's `n_nt` be, and roughly how many cycles?

## Lab 4: decode a grid by hand (guide 9)

```python
import numpy as np, sys; sys.path.insert(0, 'ml')
import det_netdef as nd
g = np.load('golden/det_golden.npz')['head']        # the golden frame's int8 grid [5][8][10]
print((g[0] >= 0).sum(), 'cells with objectness >= 0.5')
print(nd.decode(g, 0.0937729, conf=0.4))           # s_out from mem/det/meta.json
```

**Try:** pick the highest-objectness cell and compute its box with the formulas in guide 9.1
by hand. You should get the same numbers as `decode`.

## Lab 5: make the scheduler lie (guide 3)

In `dataflow_demo.py`'s `tiled_conv`, swap the order of the `r` and `s` loops (so `k` goes
`s` before `r`) but keep the weight slicing the same. The check fails. Explain why the
hardware's weight packing (`netdef.flatten_kernel`) and the AGU's loop order must agree.

---

## Lab 6: run the digit network on the simulated SoC (guide 7)

```sh
git submodule update --init
make run PROG=infer
```

You should see `diag conv1 ... ok` for 3 lines, then `img 0 pred 7 label 7 match cycles ...`
for 100 images, and `correct 100/100, mismatches vs intmodel 0` (or close; it's the
integer model's own accuracy on these images).

**Try:** `make TRACE=1 run PROG=count`, then open `soc.fst` in GTKWave and find a Wishbone
write to `LEDS`: `stb` high for one cycle, `ack` the next.

## Lab 7: break the accelerator and watch the tests catch it (guide 12)

In `rtl/accel/requant.sv`, take out the rounding: change `assign q3p1 = q3[8:0] + 9'd1;` to
`+ 9'd0` (truncate instead of round half up; guide 52 explains why that `+ 1` is the rounding).

```sh
make -C dv requant
make -C dv accel N_IMAGES=2
```

Both fail, with the first mismatching value. Revert, then run
`python3 dv/scripts/mutate.py --list` to see the 29 bugs the suite is known to catch.

## Lab 8: add a firmware feature (guide 7)

Make `fw/infer.c` show the **second-best** digit on 7-seg digit 3 next to the prediction.
You'll need a small loop over `scores[]`. `*` and `/` are fine: the core has the M extension
(a 5-cycle multiply, a 36-cycle divide, [guide 28](28-hardware-multiply.md)).

```sh
make fw && make run PROG=infer
```

Check the console output still says `match`, since your change mustn't disturb the scores.

## Lab 9: the host talks to the simulated board (guide 8)

```sh
make uart-sim UART_N=20
```

The real `host/cnn_host.py` sends 20 images over a pseudo-terminal into the Verilator model,
and every score is compared with `intmodel.py`. This is exactly what happens on the board,
just slower.

---

## Lab 10: build and program (guide 11; on the PC with Vivado)

```powershell
vivado -mode batch -source scripts/build.tcl -tclargs -prog infer -clk_mhz 100
vivado -mode batch -source scripts/program.tcl -tclargs build/infer/nexys_a7_infer.bit
python host/draw_digit.py
```

**Try:** open `build/infer/timing.rpt`. Find WNS, the worst path's source and destination,
its logic levels and its route %. Is it in the CPU or the accelerator?

## Lab 11: move the worst path (guide 11.8)

Try one timing fix on a branch and compare against your baseline:

- easiest: `-effort ExtraTimingOpt` vs `ExtraPostPlacementOpt` (both are on your PC under
  `build/detect_*`; compare their `timing_summary.txt`)
- medium: add `(* max_fanout = 24 *)` to the PC enable in the core (in a scratch copy of the
  submodule, since the core repo is the place for real changes) and see if the `fo=95` net splits
- harder: register `redirect_taken` (guide 11.8), fix the hazard unit for the extra slot,
  run the core's `make -C dv regress`, then rebuild and compare WNS

Write down WNS, the new worst path, and the route % each time. That habit is most of timing
closure.

## Lab 12: check the real board bit-exactly (guide 9)

With the detector bitstream loaded:

```sh
python host/detect_cam.py check -n 100
```

You should see `100 frames, 0 mismatches against the integer model`, the on-board cycles
(about 1.08M), the round-trip fps for your link, and the AP50 on those frames.

---

## Where to go next

- **Hardware pooling** for the digit build: about 64k of the 74k cycles per image are the CPU's
  pooling. A 2x2 max unit in the writeback path would remove most of them.
- **The mutants for the BIG build** in `dv/scripts/mutate.py` (see guide 12.7).
- **A camera**: a module that writes RGB565 → planar `>> 1` bytes into the frame RAM's port and
  pulses FRAME_READY (guide 6.5).
