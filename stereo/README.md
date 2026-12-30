# stereo: a stereo depth camera in hardware

The PC sends rectified left/right grey pictures (320 x 240) over Ethernet; the Nexys A7 works
out how far away every pixel is and shows the depth map live on a VGA monitor, coloured from
far (blue) to near (red). The matcher is census + semi-global matching (SGM), computed in RTL
as the rows arrive, with no CPU and no input frame buffer. Learning guide:
[docs/learn/81-stereo-depth-camera.md](../docs/learn/81-stereo-depth-camera.md).

| | |
|---|---|
| `model/sd_model.py` | the specification: a bit-exact model of the engine (census, costs, 4 SGM paths, winner, quarter-pixel fit, left-right check, median) and of the VGA picture |
| `model/evaluate.py` | accuracy against ground truth (Middlebury 2001/2003, KITTI 2015) next to OpenCV StereoBM / StereoSGBM / SGBM 8-path, all tuned on separate pictures; writes `model/results.md` (`--tune`: the settings grids) |
| `data/fetch.sh` | downloads the datasets into `data/` (never committed: Middlebury asks for a citation, KITTI is CC BY-NC-SA 3.0) |
| `rtl/` | `sd_in` (16-row input ring), `sd_engine` (census, 64 costs, 4 path lanes x 64, sums, winner, right disparity, sub-pixel, left-right check), `sd_post` (3x3 median), `sd_bufctl` (three buffers, newest finished frame wins), `sd_fbuf`, `sd_disp` (VGA, Turbo colours), `sd_core` |
| `board/`, `constraints/`, `scripts/build.tcl` | Nexys A7 top (Ethernet via `stab/rtl/vs_udp.sv` + netstack) and the Vivado build |
| `host/sd_send.py` | sends picture pairs, side-by-side video or two webcams (with rectification maps), reads the board's counters |
| `dv/` | model, core and whole-board tests against the model |
| `../formal/sd_bufctl/` | k-induction proof of the buffer controller |

Run: `make -C stereo model | eval | tune | test | board | formal | cov | lint | est`
(see the Makefile header). Tests need Verilator 5 and `pip install numpy pytest pillow
opencv-python`; `eval` needs `data/fetch.sh` first.

## Accuracy (test pictures only; no setting was chosen on them)

| | Middlebury bad-1 non-occluded | KITTI 2015 D1-all |
|---|---|---|
| this engine, raw (invalid pixels count as wrong) | **9.72 %** | **15.34 %** |
| OpenCV StereoSGBM, tuned | 16.30 % | 27.50 % |
| OpenCV SGBM MODE_HH (8 paths), tuned | 15.82 % | 27.57 % |
| OpenCV StereoBM, tuned | 28.62 % | 41.94 % |
| this engine, holes filled | 6.06 % | 13.48 % |
| OpenCV SGBM MODE_HH, holes filled | 6.54 % | 18.01 % |

Full tables, per picture and per preset: [model/results.md](model/results.md). The 9x7 census
is what beats OpenCV's SGBM (which matches on intensity gradients); OpenCV with 8 paths and
filled holes comes close on Middlebury. KITTI pairs are shrunk 4x to fit 64 disparities.

## How it works

- 9x7 census (62 bits) on both pictures, Hamming cost for all 64 disparities in parallel.
- 4 SGM paths that run in raster order (left, top-left, top, top-right), 8-bit path costs,
  10-bit sums; P1/P2 from a preset (SW12:11: 4/32 default, 8/48, 16/120, 2/24).
- Winner with the lowest disparity on ties, quarter-pixel parabola fit using comparisons
  only, right-image disparity from the same sums, left-right check (+-1), 3x3 median.
- Two clocks a pixel: ~190k clocks (3.8 ms) a frame at 50 MHz, so the Ethernet link
  (~70 pairs/s at 100 Mb/s) is the limit, not the engine.
- The engine follows the input 11 rows behind it through a 16-row ring; a frame it can't
  keep up with is given up and counted, never shown half-done.

## Board

UDP port 28500, one datagram per row ('S' 'D', frame, row, 320 left bytes, 320 right bytes);
port 28501 answers 'Q' with 18 counters (`sd_send.py --stats`). Address 192.168.7.10 (or
192.168.7.SW[7:0]). SW15:14 view (depth, left grey, side by side, depth over grey), SW13 colour
scale x2, SW12:11 preset, SW10 median off, SW9 left-right check off, SW8 7-segment shows
rows lost | frames given up instead of frames processed | shown a second; BTNC held shows the last frame's clock count. Clock 50 MHz.

Vivado 2023.2 (eff32c8): 50 MHz met, WNS +0.101 ns (sd_engine path lanes lh -> lane minimum mh,
21 levels, 68% routing: the place to pipeline for margin), WHS +0.033 ns; 30,121 LUT, 13,312 FF,
127.5 of 135 BRAM (no room for bigger pictures), 0 DSP. Board not run yet (DEPTH-08).
