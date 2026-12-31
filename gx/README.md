# Hardware galaxy simulator

A gravitational N-body simulation in RTL, with no CPU, on the Nexys A7. The PC sends the starting
stars over Ethernet (the repository's own UDP/IP stack, `netstack/`). 32 force pipelines add up
every star's pull on every other star, all pairs, with no tree or grid approximation. A leapfrog
integrator moves the stars, and the VGA port shows them live. A USB keyboard (through the board's
PS/2 emulation) turns, zooms and pans the view. The beginner's guide is
[docs/learn/87-galaxy-simulator.md](../docs/learn/87-galaxy-simulator.md).

## What it reaches

| stars | clocks a step | steps a second (100 MHz) |
|------:|--------------:|-------------------------:|
| 1,024 | 32,863 | 3,043 |
| 2,048 | 131,167 | 762 |
| 4,096 | 524,383 | 191 |
| 8,192 (max) | 2,097,247 | 47.7 |

The 32 pipelines take one star pair each a clock, so 3.2 billion pairs a second. A step at N stars
takes about N²/32 clocks (`gx_model.step_time`, which the core and board tests check against the
RTL's own clock count). 8,192 is the limit set by the block RAM: three copies of each star's state
(two position banks so a step reads the old positions while it writes the new ones, plus mass and
velocity). At 60 frames a second, a 4,096-star galaxy moves about 3 steps a frame and an 8,192-star
galaxy less than one, so "thousands of stars, live" holds up to about 4,000 stars. Past that it
plays like a slow-motion film.

Accuracy: a single force agrees with double precision to 0.02 % (median) and 0.05 % (worst, relative
to the largest force). A 256-star cluster's energy stays within 1 % over 300 steps, and its stars stay
within 1 % of the cluster's size of a double-precision run.

Vivado 2023.2 (xc7a100t, 32 pipelines): 100 MHz met with WNS +0.485 ns (ab017b5); 30,949 LUT, 35,883 FF,
102 of 135 block RAM tiles, 233 of 240 DSPs. The board itself hasn't been run yet.

## Numbers and units

* Positions: 32-bit signed, 18.14 fixed point. The pipelines use the top 18 bits, so the world is
  ±131,072 units across and a force sees positions to 1 unit.
* Velocities: 32-bit signed. Masses: 16-bit. Colour: 2 bits (0..3, the palette's four hues).
* The force on star i: a_i = G Σ m_j d_ij / (|d_ij|² + ε²)^1.5, with ε² = `eps2` (≥ 2^16 keeps the
  pipeline exact; smaller makes close pairs pull more weakly, never more strongly).
* A step: v += acc >> (ks + k), x += v >> (ds + k), each rounded and saturating, so dt = 2^-k.
  G = 2^(18 - ks - ds) in these units (`gx_scene.g_const`).

## Protocol (UDP port 28940)

Numbers are big-endian. A star record is 28 bytes: x y z vx vy vz (int32), m (uint16), c (uint8), 0.

| request | bytes | reply |
|---|---|---|
| `L` 0 i(16) cnt 0 + cnt records | load stars i .. i+cnt-1 (cnt 1..52) | none |
| `D` 0 i(16) cnt | read stars back (cnt 1..52) | `G` `X` `D` cnt i(16) + cnt records |
| `N` 0 n(16) | star count, 0..8192 (the step count starts again) | counters |
| `C` 0 eps2(32) ks ds k spf | settings (spf: steps a video frame at most, 0 = no limit) | counters |
| `V` 0 yaw pitch zoom trails pu(32) pv(32) | the view | counters |
| `G` / `P` | run / pause (a pause is answered between steps) | counters |
| `S` 0 n(16) | run n steps, then stop | counters, once the steps are done |
| `Q` | | counters |

The counters reply is `G` `X` `S` and 16 32-bit words: steps, n, flags (bit 0 running, 1 idle,
2 stepping, 16..25 the held keys), the last step's clocks, steps in the last second, frames,
stars loaded, datagrams, bad datagrams, replies, eps2, the settings, the view, pan u, pan v, and the
stack's dropped and bad frames (16 bits each). A datagram with an unknown first byte or the wrong length is counted as bad and not
answered.

The board serves one request at a time. A datagram that arrives while one is served is dropped and
counted. Stars are loaded and read back only between steps, so pause the simulation first
(`gx_host.py send` does).

## The board

* Address 192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0. It answers ping.
* 7-segment: steps a second | stars. With SW15 up, the last step's clocks in hex.
* LEDs: 0/1 a frame received/sent, 2 running, 3 a step under way, 4 a key held, 15..8 the address's
  last octet.
* Keys: arrows turn the view, W A S D pan, Q/E (or PgUp/PgDn, = and -) zoom, Space run/pause,
  Home the starting view, T trails (off, long, medium, short), `[` and `]` halve and double the
  time step (it starts at its longest, so `]` only undoes a `[`), `,` and `.` fewer and more steps a video frame.

## Files

| | |
|---|---|
| `model/gx_model.py` | the bit-exact specification: forces, integrator, projection, picture, protocol |
| `model/gx_scene.py` | scenes (Plummer cluster, disc galaxy, collision, test-particle collision), unit conversion, a double-precision reference |
| `model/gx_tables.py` | writes `rtl/gx_tables.svh` (force table, sine, zoom, palette) |
| `rtl/gx_pipe.sv`, `gx_pair.sv` | the 20-stage force pipeline; two pipelines sharing a table ROM |
| `rtl/gx_engine.sv` | the sequencer, star memories, the pass broadcast, the leapfrog update |
| `rtl/gx_view.sv`, `gx_render.sv`, `gx_fb.sv`, `gx_vga.sv` | view matrix, projection, 320x240 framebuffer with trails, VGA |
| `rtl/gx_keys.sv`, `gx_core.sv`, `gx_udp.sv`, `gx_seg.sv` | keyboard, controller, network side, display |
| `board/nexys_a7_gx_top.sv` | the board top: MMCM 100/50 MHz, netstack, PS/2 |
| `host/gx_host.py` | the PC side: send a scene, query, step, check against the model, bench, model movie |
| `dv/` | Verilator tests: `test_model.py`, `test_core.py`, `test_board.py` |
| `../formal/gx_udp/` | formal check of the network side |

## Running

```
make -C gx model test board formal lint    # sim (needs apt verilator, pip numpy pytest pillow)
make -C gx demo                             # build/collision.gif from the model
python3 gx/host/gx_host.py send collision --n 4096       # on the PC, board on the same network
python3 gx/host/gx_host.py check --n 1024 --steps 50     # board vs model, star for star
python3 gx/host/gx_host.py bench
```
