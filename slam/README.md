# Hardware robot mapper (2D laser SLAM)

A robot mapper in RTL, with no CPU, on the Nexys A7. The PC simulates a robot driving through an
office floor: a 360-beam lidar (10 scans a second) and wheel odometry that slowly goes wrong (one
wheel 0.3% bigger than the other, random slip). Each scan goes over Ethernet (the repository's own
UDP/IP stack, `netstack/`) with the odometry's pose. The board works out where the robot really is
by matching the scan against the map it has built so far, adds the scan to the map, sends the pose
back, and draws the map, the robot, the lidar's hits, its own path and the odometry's path on VGA,
live. This is SLAM: simultaneous localisation and mapping. The beginner's guide is
[docs/learn/89-robot-mapper.md](../docs/learn/89-robot-mapper.md).

![the VGA screen after 1,300 scans](../docs/learn/img/89-screen.png)

## What it reaches

Whole tours of the office (2,137 scans, 3.5 minutes of driving), bit-exact model = the board
(`make eval`, [model/results.md](model/results.md)):

| drive | board's position error, rms / max | heading max | odometry alone, rms / max | map walls right / walls found |
|---|---|---|---|---|
| seed 1 | 5.6 cm / 10.9 cm | 1.1° | 4.5 m / 9.6 m | 73% / 85% |
| seed 2 | 3.7 cm / 6.5 cm | 0.7° | 3.8 m / 8.4 m | 85% / 97% |
| seed 3 | 5.2 cm / 8.0 cm | 0.9° | 4.2 m / 9.1 m | 76% / 92% |
| odometry 3x worse | 6.5 cm / 10.7 cm | 2.4° | 12.1 m / 24.4 m | 68% / 80% |

In a warehouse (`make eval-wh`, [model/results_warehouse.md](model/results_warehouse.md): 12 m
shelf aisles, a 10 m lidar, turns 3 % wrong, five drives each with nobody, three and five people
walking): never more than 0.5 m off in any of the 15 drives, 4-14 cm rms, 33 cm at worst. The
first version was lost within about a second in all ten drives with nobody or five people; guide 89.12 says why (dotted walls
at grazing angles) and what's left.

Mapping with the odometry alone (the board with matching off) gives a smeared map: 12% of its wall
cells are near a real wall ([model/results.png](model/results.png)).

A scan takes about 190,000 clocks (3.8 ms at 50 MHz, mean 191,733 and at most 198,039 over the first 60 tour scans; joining wall hits added about 0.7 %):
about seven tenths matching (21 headings x 360 beams x 19 map rows, each row's 19 cells in one clock), the
rest updating the map (about 2 clocks a cell along every beam). The lidar sends a scan every
100 ms, so the board idles 96% of the time.

Vivado 2023.2 (50 MHz): 9,687 LUTs, 8,446 FFs, 93.5 of 135 block RAM tiles (the map 64, the three
overlay layers 24), 14 DSPs; worst setup slack +0.80 ns (the score blur, penalty and 17-way compare
in `sl_acc`), hold +0.011 ns. Not run on the board yet.

## How it works

Per scan (the full definition is the docstring of [model/sl_model.py](model/sl_model.py)):

1. **Predict**: move the last pose by what the odometry says changed since the last scan, turned
   into the map's frame (`rot`, one DSP).
2. **Match** (correlative scan matching): for every candidate heading (pred ± k x step), turn every
   beam's end into a map cell, then add up the map's values (walls only, `max(L, 0)`) under it for
   every shift in a 19 x 19 window. The window's sums are blurred by [1 2 1] x [1 2 1] (so a beam a
   cell off a wall still counts), giving 17 x 17 scores; a penalty for moving away from the
   prediction that grows with the beams used; the best wins.
3. **Update** the map: every beam walks the cells from the robot to its end (Bresenham,
   `sl_line.sv`): free cells go down by lfree, the end cell (a hit) up by locc, clamped to ±lmax;
   a hit on a cell the map has as free (someone walking past) only by ldyn. A wall hit less than
   gap cells from the previous beam's wall hit is joined to it by a second line (the cells between
   get locc), so a wall seen at a shallow angle is a line, not dots.
4. The screen's overlays: the scan's hits, a line from the last pose to this one, the same for the
   dead-reckoning pose (the odometry alone).

No loop closure: the map the robot keeps coming back to is what keeps it right.

## Numbers

* Map: 512 x 512 cells of 5 cm (25.6 m square), int8 log-odds L in [-lmax, lmax] (> 0 a wall,
  < 0 free, 0 unknown), 256 KB in two banks of even and odd 32-cell words, so any 19 cells of a row
  come out in one clock.
* Pose: x, y in cells with 8 fraction bits (Q9.8), heading in 1/65536 of a turn.
* cos/sin: one 4096-entry table of cos(θ) x 2^22 / 50 (already divided by the cell size), so
  mm x table >> 14 is a position in 1/256 cells.
* Score: 17-bit sums a shift, 21 bits after the blur; the reply carries the raw best score.

## Protocol (UDP port 28960)

Every datagram starts `S` `L` and a command byte; numbers are big-endian (`sl_model.scan_bytes`,
`cfg_bytes`, `parse_reply`, `parse_stats`, `parse_map`).

| request | bytes | reply |
|---|---|---|
| scan | `SLS` 0 seq(32) ox(32) oy(32) oth(16) n(16) a0(16) da(16) + n ranges(16) | `SLP` mode seq(32) x(32) y(32) th(16) drx(32) dry(32) drth(16) score(32) dx(8) dy(8) k(8) 0 used(16) clocks(32), when done |
| config | `SLC` k(8) step(16) lxy lth locc lfree lmax (8 each) rmin(16) rmax(16) flags(8) sx(32) sy(32) sth(16) gap(8) ldyn(8) | counters |
| reset | `SLR` | counters (clears the map, back to the start pose sx, sy, sth) |
| map | `SLM` row(16) | `SLM` row(16) + 1024 cells (int8): rows row and row + 1 |
| counters | `SLQ` | `SLQ` 0 + 16 counters (32 bits each) |

* Scan: odometry pose ox, oy in mm and oth in 1/65536 turn; beam i at angle a0 + i da (robot
  frame, 1/65536 turn); ranges in mm, 0 = nothing came back; 1 ≤ n ≤ 720. The board has two range
  buffers: a scan arriving when both are full is dropped (counted), so keep at most two in flight
  (`sl_host.Client.run` does). The reply goes to the sender of the latest scan.
* Config: flags bit 0 matching on, bit 1 mapping on (both off: dead reckoning; matching without
  mapping: localising on a fixed map). k ≤ 15. lxy and lth are penalties per cell of shift and
  per heading step for every 16 beams used; gap joins wall hits of neighbouring beams up to gap
  cells apart (0: off); ldyn is added instead of locc to a hit on a cell the map has as free.
  Defaults: k 10, step 64 (0.35°), lxy 128, lth 2, locc 24, lfree 3, lmax 100, rmin 150 mm,
  rmax 12,000 mm, start (256, 256) cells, heading 0, gap 20, ldyn 2. Taken at the next scan or
  reset.
* Counters: scans, bad datagrams, scans dropped, replies, busy clocks, the last scan's match
  clocks, update clocks and total clocks, resets, map reads, configs, datagrams received, beams
  used, score, VGA frames, replies replaced (a reply that hadn't gone out when the next was ready).
* Bad (counted, ignored; a datagram under 3 bytes is ignored without counting): not `SL`, an unknown command, a scan whose length isn't 24 + 2n or whose
  n is 0 or over 720, a config that isn't 28 bytes, a map request that isn't 5 bytes or comes while
  the last one is still being answered.

## The screen

Left 480 x 480: the map at one pixel a cell, following the robot (grey: white free, black wall,
mid grey unknown), the lidar's hits of this scan in red, the board's path in green, the odometry's
in orange, the robot as a blue square. Right: scans, x, y, heading, score, the last correction
(dx, dy in cells, k in heading steps), the last scan's clocks, scans dropped, the mode.

## The board

* Address 192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0. It answers ping.
* 7-segment: scans | score / 256; with SW8 up, scans dropped | beams used; BTNC held: the last
  scan's clocks.
* LEDs: 0/1 a frame received/sent, 2 a scan done, 3 working, 4 matching on, 5 mapping on, 15..8
  the address's last octet.
* One 50 MHz clock (the RMII clock), the VGA pixel every other clock.

## Files

| | |
|---|---|
| `model/sl_world.py` | the simulator (floating point): the building, the tour, the robot, odometry errors, the lidar |
| `model/sl_model.py` | the bit-exact specification: prediction, matching, map update, overlays, screen, datagrams |
| `model/gen.py` | writes `rtl/sl_tables.svh` (cos table, screen text) |
| `model/evaluate.py` | whole tours vs the truth -> `results.md`, `results.png` |
| `model/sl_warehouse.py` | a second world: a warehouse with 12 m shelf aisles, a 10 m lidar, turns that come out wrong, people walking |
| `model/evaluate_warehouse.py` | whole warehouse tours vs the truth -> `results_warehouse.md`, `results_warehouse.png` |
| `rtl/sl_pkg.sv` | sizes, the configuration, the scan header, the result |
| `rtl/sl_rot.sv`, `sl_line.sv`, `sl_ram.sv` | the rotation pipeline, the line walker, the map banks |
| `rtl/sl_acc.sv` | the 19 x 19 ring of sums, the blur, the penalty and the best |
| `rtl/sl_core.sv` | the scan state machine: predict, match, update, overlays, clear |
| `rtl/sl_text.sv`, `sl_vga.sv` | the screen's numbers, the picture |
| `rtl/sl_udp.sv` | the network side |
| `board/nexys_a7_sl_top.sv` | the board top: MMCM, netstack, LEDs, 7-segment |
| `host/sl_host.py` | the PC side: demo (drive the tour, compare with the model, save the map), map, stats, config, reset |
| `dv/` | Verilator tests: `test_model.py`, `test_core.py`, `test_line.py`, `test_board.py` |
| `../formal/sl_line/` | proof that each step of the line walker keeps to a digital line (`dv/test_line.py` checks the length on every line shape) |

## Running

```
make -C slam model test line board formal gen-check lint   # sim (apt verilator, pip numpy pytest pillow)
make -C slam eval                                       # whole tours -> model/results.md, results.png
make -C slam eval-wh                                    # the warehouse -> model/results_warehouse.md (~25 min)
python3 slam/host/sl_host.py demo --model               # no board: the model
python3 slam/host/sl_host.py demo --board 192.168.7.10  # the tour at 10 scans a second; board == model?
python3 slam/host/sl_host.py map board_map.png --board 192.168.7.10
python3 slam/host/sl_host.py stats --board 192.168.7.10
```

Vivado: `cd slam && vivado -mode batch -source scripts/build.tcl` (writes `build/nexys_a7_sl.bit`
and `build/timing_summary.txt`).
