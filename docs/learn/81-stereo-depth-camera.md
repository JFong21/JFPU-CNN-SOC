# 81. A stereo depth camera in hardware

`stereo/` turns the Nexys A7 into the brain of a depth camera. Two cameras side by side look
at the same scene; the PC sends their pictures over Ethernet, and the board works out how far
away every pixel is and shows it live on a VGA monitor, near things red and far things blue.
This is how many robot, drone and car depth sensors work. There is no CPU: the whole matcher
is RTL, and it keeps up with pictures as fast as the Ethernet link can deliver them.

What you'll meet:

- how two pictures give depth: **disparity** and triangulation, and why the cameras must be
  **rectified** first
- the **matching problem**: which pixel on the right is this pixel on the left? Why simple
  block matching fails on blank walls, repeats and edges
- the **census transform**: matching on "brighter or darker than the centre" instead of the
  brightness itself, so lighting differences between the cameras don't matter
- **semi-global matching** (SGM): letting neighbouring pixels agree, along several paths at
  once, with two penalties
- cleaning up: the winner, a quarter-pixel fit with no division, a left-right check that
  finds occlusions, and a median filter
- the hardware: 64 disparities in parallel, all four paths in one pass in raster order, a
  16-row ring instead of a frame buffer, and three output buffers
- measuring a depth camera honestly: public benchmarks with ground truth, tuning on
  separate pictures, and OpenCV as the yardstick

![a synthetic test scene: the left picture (random texture) and the depth the board computes;
black = no answer (hidden from the right camera)](img/81-layers.png)

## 81.1 Depth from two pictures

Hold a finger in front of your face and close one eye, then the other: the finger jumps
sideways against the background. The closer the finger, the bigger the jump. A stereo camera
measures that jump for every pixel.

Put two identical cameras side by side, a distance **B** (the baseline) apart, both looking
straight ahead. A point in the scene at distance **Z** lands at column x_L in the left
picture and x_R in the right one. The difference d = x_L - x_R is the **disparity**, and
similar triangles give

    Z = f * B / d

where f is the focal length in pixels. Big disparity = near, small = far, zero = infinitely
far. With f = 300 pixels and B = 6 cm, d = 64 pixels is 28 cm away and d = 4 is 4.5 m. The
board looks for disparities 0..63, so it sees from about 28 cm to "far".

That formula needs the two cameras to be perfectly aligned: the same point must land on the
**same row** in both pictures, so the search is only along the row. Real cameras are a little
rotated and their lenses bend lines, so the PC first **rectifies** the pictures: it warps them
(with maps from a one-time calibration, OpenCV's `stereoRectify`) so that rows line up. After
that, matching is a one-dimensional search, which is what makes it possible in hardware.

## 81.2 The matching problem

For each left pixel, try every disparity d = 0..63, compare the left pixel's neighbourhood
with the right picture's at x - d, and keep the best. That is **block matching**, OpenCV's
`StereoBM`. It goes wrong in three ways:

- **no texture**: on a white wall every disparity looks the same
- **repeats**: on a fence or a tiled floor several disparities look the same
- **edges and occlusions**: near an object's edge the window covers both the object and the
  background, which have different disparities; and some background pixels are hidden from
  one camera altogether (the black bands in the picture above), so they have no right answer

The cost of every (pixel, disparity) pair forms a 3-D **cost volume**: 320 x 240 x 64 = 4.9
million costs a frame. Everything after this is about picking a good answer from that volume.

## 81.3 The census transform

Comparing brightness (sum of absolute differences) breaks when one camera is a little brighter
than the other, which they always are. The **census transform** replaces each pixel with a
bit string: for each neighbour in a 9 x 7 window, 1 if the neighbour is darker than the
centre, else 0. The window has 63 pixels, so that is 62 bits (the centre isn't compared with
itself). At the picture's edges the window is clamped (the edge pixel repeats). Brightening a whole picture doesn't change
a single bit.

The cost of matching two pixels is then the **Hamming distance** of their census strings: how
many of the 62 bits differ (0..62). In RTL that is an XOR and a population count, no
multipliers. Where x - d falls off the left edge of the right picture there is nothing to
compare, and the cost is the maximum, 62.

`sd_model.census` and `sd_model.costs` are the specification; `sd_engine` computes all 64
costs of a pixel at once.

## 81.4 Semi-global matching

Taking the cheapest disparity per pixel ("winner takes all") on raw census costs is noisy. The
fix is to prefer answers where neighbours agree. Heiko Hirschmüller's SGM (2005) does that
along straight lines ("paths") through the picture. Walking along a path, each pixel p and
disparity d get an accumulated cost

    L(p, d) = C(p, d) + min( L(q, d),            the previous pixel q at the same disparity
                             L(q, d-1) + P1,     a step of one (a slanted surface)
                             L(q, d+1) + P1,
                             min_k L(q, k) + P2 ) a jump (an object edge)
              - min_k L(q, k)

P1 is a small penalty for a gentle change, P2 a big one for a jump. The last term keeps the
numbers from growing: subtracting the previous pixel's minimum changes no comparisons. With it,
L never exceeds C_max + P2, so 8 bits are enough (62 + 120 < 256 for the biggest preset).

Each path gives every pixel a view of the picture in one direction. The full algorithm uses 8
or 16 directions, including ones that go up and to the left, which need the whole frame
stored first. The board uses the four that only look at pixels **already seen** in raster
order: from the left, the top-left, the top and the top-right. That way it can run as the rows
arrive. The sum S(p, d) of the four L values (10 bits) is the final cost.

The board has four (P1, P2) presets on SW12:11. They were chosen on tuning pictures
(Middlebury sawtooth, poster, bull, barn2 and KITTI pairs 0..39), never on the test pictures.

## 81.5 Cleaning up the answer

- **Winner**: the d with the lowest S; on a tie, the lowest d. In RTL, a tree of
  comparisons over 64 values (`S5`, in 8 groups of 8).
- **Quarter pixel**: the true minimum usually lies between two whole disparities. Fit a
  parabola through S(d-1), S(d), S(d+1): the offset is (S(d-1) - S(d+1)) / (2 (S(d-1) - 2S(d)
  + S(d+1))). A divider is big; but we only want quarters, so compare instead: with num and den
  the top and bottom, the offset is 0, 1/4 or 1/2 according to whether 8|num| >= den and
  8|num| >= 3 den. Output: disp4 = 4d + quarter, 0..252.
- **Left-right check**: match the other way too (each right pixel's best left match). From the
  same sums: the right pixel x - d at disparity d is the diagonal of the cost volume, so the
  engine keeps a running minimum along the diagonals (`rm`/`ri`) at no extra cost. If the
  two answers disagree by more than one, the pixel is probably occluded or wrong: it is marked
  invalid (black). SW9 turns this off.
- **Median**: a 3 x 3 median (19 compare-exchanges in 3 pipeline stages, `sd_post`) removes
  single bad pixels. Invalid pixels take part as their own value, below every disparity.

Each of these is a function in `sd_model.py`, and the tests compare the RTL to it bit for
bit.

## 81.6 The hardware

**Streaming.** Nothing waits for a whole frame. Rows arrive over UDP (one datagram = one row
of both pictures) into `sd_in`, a ring of 16 rows in block RAM, 8 banks so the 9 x 7 census
window can read 7 rows at once. The engine starts row y as soon as row y + 3 has arrived (the bottom of the census window)
and must finish it before the input reaches row y + 11, or the ring would overwrite rows it
still needs. If the PC sends
faster than the engine can go, the sender stops for a quarter of a second, or the next frame
starts before this one's last row came, the engine **gives up** that frame, counts it, and
waits for the next: a half-finished depth map is never shown. A single lost row is different:
the engine can't wait for a row that will never come, so it uses what the ring holds in that
row's place (a row 16 further up, or the last frame's). The depth around a lost row is wrong
in that one frame, and the `rows_lost` counter shows it happened. On a direct cable to the PC
rows are almost never lost.

**Two clocks a pixel, 64 disparities wide.** For each pixel the engine computes the census of
the left pixel and the 64 costs against the right picture's last 64 census strings (a shift
register), then 4 x 64 path lanes, all at once. The path from the left only needs the previous
pixel's L values (registers). The three paths from above need the row above's values: they
live in three row RAMs of 520 bits (64 x 8 bits plus a minimum) per column, read at x - 1, x,
x + 1 and written back for the next row. That is the RAM traffic that sets the pace at two
clocks a pixel: a row takes ~790 clocks, a frame ~190,000 clocks, 3.8 ms at 50 MHz. The
Ethernet link delivers at most about 70 pairs a second, so the engine is idle most of the
time.

**Pipeline.** Fetch, census, costs, path lanes, minimum and sums, winner and right
disparity, quarter pixel through a short delay line (so the left-right check can see the right
disparities to its right), check: seven stages, then the median pass on whole rows.

**Three buffers, newest wins.** The result goes into one of three 320 x 240 disparity buffers
(`sd_bufctl`): one being written, one being shown, one holding the newest finished frame. At
the top of each VGA frame the screen switches to the newest finished buffer. A frame that is
given up frees its buffer without ever being shown. This controller is proven with k-induction
(`formal/sd_bufctl`): it never writes the buffer on screen, never shows an unfinished one, and
never throws away the newest finished frame. A fourth buffer holds the left grey picture for
the grey and overlay views.

**Colours.** `sd_disp` maps disparity to Google's Turbo colour map (a lookup table generated
from `sd_model.turbo_lut`), doubled to 640 x 480. SW13 doubles the colour scale for far
scenes.

## 81.7 Checking it

Three layers, each checked against the next:

1. **The model against the truth.** `make -C stereo eval` runs `sd_model` and OpenCV on the
   Middlebury 2001/2003 pictures (tsukuba, venus, teddy, cones) and KITTI 2015 (real street
   scenes with laser-scanner ground truth), counting a pixel wrong if it is more than 1 pixel
   off (Middlebury) or more than 3 px and 5% off (KITTI's D1). OpenCV's `StereoBM`,
   `StereoSGBM` and its 8-path `MODE_HH` were tuned on the same tuning pictures, with the same
   64 disparities.
2. **The RTL against the model.** `make -C stereo test` feeds synthetic scenes (layered boxes,
   flat walls, stripes with no texture, far scenes), all presets, Middlebury crops, lost rows
   and too-fast input into `sd_core`, and compares every disparity buffer and every VGA pixel
   to the model. `make -C stereo board` does the same for the whole board top, with Ethernet
   frames on the PHY pins.
3. **The controller against its rules**: the formal proof above, plus 5 deliberately broken
   copies (mutants) that it must catch.

Results on the test pictures (no setting was chosen on them), raw: pixels a matcher leaves
blank count as wrong:

| | Middlebury bad-1, non-occluded | KITTI 2015 D1-all |
|---|---|---|
| this engine, whole picture | 9.72 % | 15.34 % |
| OpenCV StereoSGBM, whole picture | 16.30 % | 27.50 % |
| OpenCV SGBM 8 paths, whole picture | 15.82 % | 27.57 % |
| OpenCV StereoBM, whole picture | 28.62 % | 41.94 % |
| this engine, without the left 64 columns | 9.67 % | 12.94 % |
| OpenCV StereoSGBM, without the left 64 columns | 6.34 % | 12.27 % |
| OpenCV SGBM 8 paths, without the left 64 columns | 5.79 % | 12.35 % |

The first four rows make the engine look twice as good as OpenCV. It isn't, and this is the
kind of trap an honest benchmark has to look for: OpenCV gives **no answer at all** in the
leftmost 64 columns (it only matches where all 64 disparities fit), and those blanks count as
wrong. This engine answers there with the disparities that do fit. Scored only where both
answer, OpenCV's SGBM is better on Middlebury (5.8-6.3 % vs 9.7 %) and level on KITTI (12.3 %
vs 12.9 %; with holes filled 11.2-11.6 % vs 11.1 %). OpenCV's SGBM runs 5 or 8 paths over a
whole stored frame, with Birchfield-Tomasi pixel costs and a speckle filter; the board runs 4
raster-order paths with 8-bit costs and no frame buffer, at 2 clocks a pixel. Being level with
it on real street scenes is a good result. The median stage is worth about a point.
`model/results.md` has every table, per picture and per preset.

(The dataset pictures can't be put in the repo, so there is no picture of them here;
`stereo/data/fetch.sh` downloads them, and `make eval` draws the same comparison.)

## 81.8 Try it

- Run `make -C stereo model test` and look at `stereo/model/results.md`.
- Change the presets in `sd_pkg.sv` and `sd_model.PRESETS`, run `make tune`, and see the
  trade between smooth surfaces (big P2) and sharp edges (small P2).
- On the board: two USB webcams on a ruler, calibrate them once with OpenCV's chessboard
  calibration, and `python3 stereo/host/sd_send.py --cams 0 1 --calib calib.npz`.

Ideas for more: 8 paths with a second pass over a stored frame, a wider disparity range at
half resolution, or feeding the depth map into the person detector to measure how far away
people are.

References: H. Hirschmüller, "Stereo Processing by Semiglobal Matching and Mutual
Information", IEEE PAMI 2008; R. Zabih and J. Woodfill, "Non-parametric Local Transforms for
Computing Visual Correspondence", ECCV 1994 (census); D. Scharstein and R. Szeliski,
Middlebury stereo datasets; M. Menze and A. Geiger, "Object Scene Flow for Autonomous
Vehicles", CVPR 2015 (KITTI 2015).
