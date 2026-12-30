# Hardware video stabilizer

The PC sends shaky video to the Nexys A7 over Ethernet (or an OV7670 camera sends it straight
in). The board works out how the camera moved between frames, smooths the camera's path, and
shows each frame warped to cancel the shake on a VGA monitor. No CPU: every step is RTL, at
50 MHz. Beginner's guide: [docs/learn/75-video-stabilizer.md](../docs/learn/75-video-stabilizer.md).

```
 Ethernet (vs_udp) ─┐                    ┌──────────── vs_core ───────────────────────────────┐
                    ├─ line pairs ─► vs_in ─► 3 frame buffers (vs_fbuf, roles in vs_bufctl)    │
 camera (vs_cam) ───┘                    │        │                     ▲          │          │
                                         │        ▼                     │          ▼          │
                                         │  vs_me: DOWN ─ MATCH ─ DETECT ─ GRAB ─ FIT ─ SMOOTH │
                                         │  (half size) (last frame's  (Harris)  (RANSAC,     │
                                         │               corners here)           least sq.)   │
                                         │        correction ─────────────► vs_disp: warp ─► VGA
                                         └────────────────────────────────────────────────────┘
```

## What it does, per frame (320 x 240, YCbCr 4:2:0)

1. **DOWN**: a half-size (160 x 120) luma picture, 2 x 2 means.
2. **MATCH**: each of the last frame's up to 48 corners is searched for in this frame: an 8 x 8
   block +-12 half-size pixels (+-24 full), then 16 x 16 at full size +-2, then a parabola
   through the best SADs gives 1/16 pixel.
3. **DETECT**: Harris corners on the half-size picture (Sobel, 5 x 5 box sums), the best one in
   each cell of an 8 x 6 grid, so they are spread over the picture.
4. **GRAB**: their templates (8 x 8 half-size, 16 x 16 full) for the next frame.
5. **FIT**: RANSAC (64 two-point hypotheses of a similarity: shift, rotation, zoom) keeps the
   matches that agree on one camera motion, so things moving in the scene don't count; then
   least squares over those inliers.
6. **SMOOTH**: an alpha-beta filter tracks the camera's intended path (pans are followed); the
   correction is the difference, limited to 24 x 18 pixels and +-0.05 rad / 5% zoom.
7. **WARP**, on the fly while the VGA beam scans: each output pixel samples the frame through
   the correction (bilinear, luma and chroma), with a 1.14x crop zoom so the edges that move in
   and out stay off screen; JFIF colour, 2 x 2 ordered dither to 12-bit VGA.

The estimator takes about 210k clocks (4.3 ms) a frame, so the board keeps up with 60 frames/s
and more. Three frame buffers (in block RAM) are passed between the input, the estimator and the
screen; the newest frame always wins (an older waiting frame is dropped, never shown out of order).

## Results (stab/model/evaluate.py, `make eval`)

Synthetic clips with a known camera path (stab/model/clips.py: photos from scikit-image, a
camera with hand shake of 1-8 Hz on top of an intended path; "movers" has objects moving across
the scene, "dark" is low contrast). **Jitter** is the high-frequency part (a Gaussian high-pass,
sigma 6 frames) of the path the viewer sees, in pixels and degrees: what is left of the shake.
The reference is a floating-point OpenCV pipeline (goodFeaturesToTrack + Lucas-Kanade +
estimateAffinePartial2D RANSAC) with the same smoothing; "true motion" uses the real camera path.

| clip | raw jitter px / deg | **hardware** | OpenCV float | true motion |
|---|---|---|---|---|
| still  | 4.05 / 0.411 | **0.80 / 0.087** | 0.76 / 0.077 | 0.76 / 0.076 |
| pan    | 4.21 / 0.426 | **1.23 / 0.076** | 1.22 / 0.081 | 1.21 / 0.076 |
| movers | 4.06 / 0.411 | **0.86 / 0.114** | 1.20 / 0.215 | 0.79 / 0.076 |
| rough  | 7.09 / 0.822 | **1.36 / 0.158** | 1.35 / 0.152 | 1.36 / 0.151 |
| dark   | 3.05 / 0.250 | **0.62 / 0.050** | 0.63 / 0.045 | 0.63 / 0.043 |
| lowcon | 4.06 / 0.417 | **0.78 / 0.077** | 0.76 / 0.075 | 0.77 / 0.072 |

The hardware removes 75-80% of the shake, as much as the float pipeline. Its motion estimates
are less precise (0.15-0.25 px at the frame corners vs 0.03-0.06 for Lucas-Kanade), but the
smoothing filter, not the estimate, sets what is left. On "movers" it beats OpenCV (0.46 vs
1.69 px): RANSAC with a 2 px threshold on spread-out corners rejects the moving objects better.

"lowcon" (a smooth, low-contrast picture) was added in review: with the first corner threshold
(Harris R > 2^14) the hardware found no corners there at all and corrected nothing. R > 2^9 fixed
it and did not hurt any other clip; 16 more clips made in review (other pictures, repetitive
texture, fast pan, bigger shake, zoom, turn, 6 movers, heavy noise, other seeds) all land within
a few percent of the true-motion column, and a flat grey wall with heavy noise gives no motion.
A pan faster than the filter's margin (6 px a frame) leaves ~2.8 px with any motion source:
the filter's limit, not the estimate's.

## Build and test

```
make -C stab model     # the model's pieces + stabilization vs OpenCV (~15 s)
make -C stab eval      # the table above
make -C stab test      # core RTL == model bit for bit, VGA pins, input faults, camera (~3 min)
make -C stab board     # whole board top, PC on the RMII pins, camera on its pins (~1 min)
make -C stab formal    # k-induction proof of the buffer controller (formal/vs_bufctl)
make -C stab lint | est | cov
cd stab && vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
```

Testplan: STAB-01..09 in dv/testplan.yaml.

Vivado 2023.2 (c46946b): 50 MHz met, WNS +3.021 ns, WHS +0.025 ns, 12,981 LUT, 16,222 FF, 107.5 BRAM tiles (frame buffers 90 RAMB36), 67 DSP; worst path in vs_disp (colour conversion into the line buffer). Board not run yet.

## Board

| control | |
|---|---|
| SW[7:0] | IP 192.168.7.<SW> (0 = .10) |
| SW[9:8] | smoothing: 00 alpha 1/16, 01 1/8 (lighter), 10 1/32 (stronger), 11 1/4 |
| SW10 | stabilization off (still cropped) |
| SW11 | no crop zoom (shows the black edges moving) |
| SW[13:12] | 7-segment: frames processed/shown, correction x/y, pairs lost/frames dropped, clocks a frame |
| SW[15:14] | layout: stabilized 2x, original 2x, or both side by side at 1x |
| BTNU | source: Ethernet / OV7670 on Pmods JC (D0..D7) and JD (PCLK HREF VSYNC XCLK SIOC SIOD RESET PWDN) |
| LEDs | 0/1 Ethernet rx/tx, 2 frame processed, 3 no motion found, 4 pair lost or frame dropped, 5 busy, 6 stabilizing, 7 camera, 15..8 IP octet |

PC side: `python3 stab/host/vs_send.py video.mp4` (ffmpeg scales to 320x240), or
`--clip rough` for a test clip; `--stats` prints the board's counters, `--log motion.csv` the
per-frame motion and correction it reports.

## Protocol

Video, UDP port 28300, one datagram per line pair (966 bytes):

| bytes | |
|---|---|
| 0-1 | 'V' 'S' |
| 2 | flags: bit 0 = a new stream starts (first pair of a frame) |
| 3 | pair p, 0..119 |
| 4-5 | frame number, big-endian (a new number starts a new frame; one 1..64 older is late and dropped; one further back means the sender restarted and starts a frame) |
| 6-965 | luma row 2p (320), luma row 2p+1 (320), chroma row p as 160 (Cb, Cr) pairs |

Lost datagrams leave the buffer's old rows; a frame closes after pair 119 or when the next
frame starts. Control, UDP 28301: 'Q' is answered with 'V' 'S' 'R' and 18 big-endian 32-bit
counters (stab/host/vs_send.py STATS).

## Files

- model/vs_model.py: the specification, bit exact (constants and every rounding rule)
- model/clips.py, model/evaluate.py: test clips with known motion, the OpenCV reference, metrics
- rtl/: vs_pkg, vs_ram, vs_fbuf (frame buffers), vs_bufctl (roles), vs_in (input writer),
  vs_harris (corner pipeline), vs_me (the estimator's sequencer, matching), vs_fit (RANSAC, least
  squares, smoothing; serial divider, shared multiplier), vs_disp (VGA, warp), vs_core;
  vs_udp (Ethernet input), vs_cam (camera input)
- board/nexys_a7_vs_top.sv, constraints/nexys_a7_vs.xdc, scripts/build.tcl, scripts/est.sh
- host/vs_send.py; dv/ tests and testbenches; formal proof in ../formal/vs_bufctl
