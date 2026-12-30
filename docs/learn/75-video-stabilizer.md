# 75. A video stabilizer in hardware: steady video with no CPU

`stab/` turns the Nexys A7 into a video stabilizer. Shaky video comes in, from a PC over
Ethernet or from an OV7670 camera. The board works out how the camera moved between two
frames, decides which part of that movement was shake and which part was meant, and shows each
frame shifted, turned and zoomed so the shake cancels. Everything runs in RTL at 50 MHz: about
4.3 ms of work a frame, then the warp happens on the fly while the VGA beam draws.

Phones do this in software or on a dedicated block of their camera chip. The ideas are the
same, and they are a good tour of practical computer vision: corners, block matching,
robust fitting, filtering and image warping, each squeezed into fixed-point hardware.

What you'll meet:

- how a picture's motion is measured from a few dozen well-chosen points
- corner detection (Harris) as a streaming pipeline with line buffers
- block matching by sum of absolute differences, coarse to fine, with sub-pixel accuracy
- RANSAC: fitting a model when a third of the data is wrong
- least squares in closed form, and a serial divider to finish it
- an alpha-beta filter that tells a pan from a shake
- warping a picture backwards (for every output pixel, where does it come from?) with
  bilinear interpolation
- frame buffers passed between three users, and a k-induction proof that they never collide
- how to measure "how stable" against a float reference and the true answer

![Camera path and viewed path](img/stab_path.svg)

## 75.1 What camera motion looks like in a picture

Between two frames a hand-held camera mostly turns a little (left/right, up/down, roll) and
sometimes moves closer. For a distant scene the picture changes by a **similarity transform**:

```
  x' = a x - b y + tx          a = s cos(theta), b = s sin(theta)
  y' = b x + a y + ty          s = zoom, theta = roll, (tx, ty) = shift
```

Four numbers. (Real lenses add perspective and rolling-shutter wobble; a similarity is the
usual first model, and the one this design uses.) If we know where a few points of the last
frame went in this one, we can solve for a, b, tx, ty.

The plan per frame:

```
 frame k ─► DOWN (half size) ─► MATCH last frame's corners here ─► FIT motion ─► SMOOTH
                    │                                                      │
                    └─► DETECT new corners ─► GRAB their templates         └─► correction
                                               (for frame k+1)                     │
                                                                 VGA: WARP frame k ◄┘
```

Coordinates are fixed point: positions in 1/16 pixel (Q4), a and b in 1/65536 (Q16).
`stab/model/vs_model.py` writes every step with its exact rounding; the RTL matches it bit
for bit, so the Python model is the specification.

## 75.2 Corners: points you can find again

A point in a flat wall can't be found again: every neighbour looks the same. A point on a
straight edge can slide along the edge. A **corner** can only be in one place. Harris's test
measures that with the image gradients Ix, Iy (Sobel filters) summed over a window:

```
  A = sum Ix*Ix    B = sum Iy*Iy    C = sum Ix*Iy          (5 x 5 window)
  R = A*B - C*C - k (A + B)^2       k = 1/16
```

R is large only if the gradients are strong in two directions. `vs_harris.sv` computes R for
every pixel of the half-size picture (160 x 120) as it streams by: a 3-row window for Sobel,
then a 5-row box sum, kept in **line buffers** (block RAM holding the last few rows), so each
pixel is read once. The picture is cut into an 8 x 6 grid of 20 x 20 cells, and the best R in
each cell (above a threshold, R > 512) wins. The threshold is low on purpose: at 2^14 a
smooth, low-contrast scene (the "lowcon" clip) gave no corners at all, so nothing was corrected;
weak corners that match badly are thrown out later by the SAD limit and RANSAC. The grid spreads the points over the whole picture, which
matters for measuring roll and zoom: points all in one corner can't tell a turn from a shift.

Why half size? Corners there are steadier, there is 4x less to scan, and the coarse match
(next) runs there too.

## 75.3 Matching: where did the corner go?

For each of the last frame's corners (up to 48) we saved two **templates**: 8 x 8 pixels of
the half-size picture and 16 x 16 of the full one. In the new frame:

1. **coarse**: try every offset within +-12 half-size pixels (+-24 full pixels): 625 places,
   each the **SAD** (sum of absolute differences) of 64 pixels. Keep the smallest.
2. **fine**: around that place at full size, +-2 pixels, 16 x 16 SADs: 25 places.
3. **sub-pixel**: fit a parabola through the SADs left, at and right of the best one. Its
   minimum is at `(s- - s+) / (2 (s- - 2 s0 + s+))` of a pixel, rounded to 1/16.

`vs_me.sv` does 8 absolute differences a clock: each clock it reads one 8-pixel row of the
search window (two RAM words side by side, shifted into line by a funnel) and the matching row
of the template, and a pipeline adds them into the SAD. Reads are issued from one stage and come
back 3 clocks later with a tag saying what they were for, so the issue side never waits. The
coarse level is most of the work (up to 48 x 625 x 8 rows = 240k clocks; about 35 corners match
in a typical frame), which is why it is done on the small picture.

Coarse to fine is the classic trick: a big search on a small picture finds the rough answer
cheaply, and a small search on the big picture makes it precise.

## 75.4 RANSAC: a fit that ignores the liars

Some matches are wrong: a repeated pattern, a car driving through the scene, a person walking.
Plain least squares lets each wrong match pull the answer. **RANSAC** (random sample consensus)
asks the data to vote instead:

```
 repeat 64 times:
     pick 2 matches at random (2 points fix a similarity exactly)
     solve a, b, tx, ty from them
     count the matches this motion explains to within 2 pixels   ← "inliers"
 keep the motion with the most inliers
```

Then least squares over just those inliers gives the final answer, using all their information.
If fewer than 6 matches agree, the frame says "no motion found" and the filter coasts.

Hardware details (`vs_fit.sv`):

- The random numbers come from a 32-bit **xorshift** generator, the same sequence as the model.
  It always draws 128 numbers a frame, whatever happens, so timing doesn't depend on data.
- The two-point solve needs 1/d² (d = distance between the points): one division per hypothesis,
  done as `2^40 / d²` by a **serial divider** (one quotient bit a clock). Pairs closer than 24
  pixels are skipped: they make rotation and zoom badly conditioned.
- Counting inliers is a pipeline: one match a clock, two multiplies each (a 36 x 36 multiplier
  is shared and takes three clocks; the schedule is a table in the RTL comments).
- The least-squares similarity has a closed form: sums of x, y, x², xx', ... over the inliers,
  then two divisions for a and b and two for the shift.

On the "movers" clip (objects moving across the scene) this is where the hardware beats the
OpenCV float pipeline: 0.46 px motion error against 1.69.

## 75.5 Smoothing: shake vs intent

Add up the frame-to-frame motions and you get the camera's path. The path has what the
operator meant (a slow pan) and shake (fast wobble). An **alpha-beta filter** tracks the
meant path: a position and a velocity, nudged toward each new measurement by fractions alpha
and beta. A slow pan is followed (the velocity learns it); a fast wobble is not.

The design keeps only the difference between the smoothed and the real path (D) and the
velocity (V), per channel (tx, ty, roll, zoom), so nothing grows without bound:

```
  e  = motion - D - V                   (what the filter didn't predict)
  D' = clamp((e >> a) - e, margin)      alpha = 2^-a  (a = 4 by default: 1/16)
  V' = V + (e >> (2a + 1))              beta  = 2^-(2a+1)
  correction = -D'
```

The margin (24 x 18 pixels, 0.05 rad, 5% zoom) is how far the picture may be moved: the
output shows a crop of 7/8 of the frame (a 1.14x zoom) so the edges stay off screen. SW[9:8]
pick alpha 1/16, 1/8, 1/32 or 1/4; a smaller alpha is steadier but lags a pan more, and hits
the margin sooner (at 1/32 the "pan" clip does).

Shifts instead of multiplies: alpha and beta are powers of two, so the filter is adders.

## 75.6 Warping: pull, don't push

To show the frame moved by the correction, you could take each input pixel and put it where it
should go. That leaves holes and collisions. Instead, for every **output** pixel, compute where
it comes from in the input (the inverse map) and read it there:

```
  sx = A00 u - A10 v + tx + 160        u, v: output pixel relative to the centre
  sy = A10 u + A00 v + ty + 120        A00 = zoom (1 + z), A10 = zoom r
```

sx, sy have 16 fraction bits. The integer part picks four neighbours, the top 4 fraction bits
weigh them (**bilinear interpolation**); chroma the same at half resolution. Outside the frame
is black. Then YCbCr to RGB (JFIF, 8-bit weights) and a 2 x 2 ordered dither down to the
board's 4 bits a colour.

`vs_disp.sv` does this while the VGA beam scans: one output line (320 pixels) is computed into
a line buffer while the line before it is drawn twice (the screen is 640 x 480, 2x). The map
is linear, so sx, sy for the next pixel are the last ones plus A00 or A10: two adders, no
multipliers per pixel. A pixel takes 2 clocks: the first reads the 64-bit luma word (8 pixels)
holding x and the chroma sample at x, both rows at once on the RAM's two ports; the second the
same for x+1.

## 75.7 Three buffers, three users

The input writes a frame, the estimator reads it, the display shows it, all at once and at
their own pace: Ethernet frames arrive whenever the PC sends them, the estimator takes ~4 ms,
the screen swaps on its 60 Hz vsync. Each of the three buffers (`vs_fbuf.sv`, 320 x 240 luma +
chroma, about 30 RAMB36 each) has one role at a time:

```
 FREE ─open─► WR ─close─► FULL ─take─► PROC ─done─► DONE ─vsync─► SHOWN ─next vsync─► FREE
```

`vs_bufctl.sv` moves them, with one rule for being late: **the newest frame wins**. A FULL
frame the estimator never took is dropped when a newer one closes; a DONE frame that never got
on screen is dropped when a newer one is done. With three buffers, the input can only find no
free buffer when one is SHOWN, one DONE and one being processed; then the incoming frame is
dropped whole (counted on the 7-segment display).

The core tests found two bugs here. A frame cut short (its last pair lost) was closed one clock
*after* the next frame opened, so for one clock two buffers were WR. And the estimator's "idle"
signal falls one clock after "start", so the controller could take a second FULL buffer in that
clock. Both fixed, and then proved: `formal/vs_bufctl` wraps the controller in small abstract
models of the writer, estimator and display, gives each frame a ghost number, and proves by
k-induction that no two buffers share a role, the estimator is never started twice, frames reach
the estimator and the screen in arrival order, and the screen only moves forward. Six planted
bugs (the real one among them) all break the proof (`python3 formal/mutate.py`).

What made it inductive: besides the properties, the proof needs the ages in order for every
pair of buffers (SHOWN older than DONE older than PROC older than FULL older than WR), and the
ghost copies of last clock's values as real registers, not `$past` (whose first value is free
in the induction step).

## 75.8 Two inputs, one stream

The core takes a simple byte stream: **line pairs** of 960 bytes (two luma rows and the
chroma row between them), with flags for "new frame" and "new stream". Anything that can make
that can feed it:

- `vs_udp.sv`: one UDP datagram per line pair, a frame number for late/lost detection, on
  the repo's RTL network stack (netstack). Lost datagrams just leave old rows in the buffer.
- `vs_cam.sv`: an OV7670's RGB565 pixels (via `jpeg/rtl/jpeg_cam.sv` and the same `ov7670_init`
  as the JPEG streamer) converted to YCbCr in 8-bit integer weights, chroma from 2 x 2 sums,
  each pair collected in half of a 2 KB buffer and sent at a byte a clock while the next fills.

BTNU switches between them, only between pairs (the input writer expects a started pair to
finish). The tests check the camera adapter byte for byte against `vs_model.cam_pixels`, and run
camera frames through the whole board.

## 75.9 How stable is stable?

You can't judge a stabilizer by looking at one frame. `stab/model/clips.py` makes clips from
photos with a known camera path: an intended path (still, a pan, a slow drift) plus hand shake
(a few sines from 1 to 8 Hz and noise), some with objects moving through the scene. Because the
true path is known, the path the **viewer** sees after correction can be computed exactly, and
its high-frequency part (what a Gaussian low-pass with sigma 6 frames doesn't keep) is the
leftover shake: the **jitter**, in pixels and degrees.

Three pipelines are measured on the same clips (`make -C stab eval`):

| clip | raw | hardware model | OpenCV float | true motion |
|---|---|---|---|---|
| rough | 7.09 px / 0.82° | 1.36 / 0.158 | 1.35 / 0.152 | 1.36 / 0.151 |
| movers | 4.06 / 0.41 | 0.86 / 0.114 | 1.20 / 0.215 | 0.79 / 0.076 |
| lowcon | 4.06 / 0.42 | 0.78 / 0.077 | 0.76 / 0.075 | 0.77 / 0.072 |

The "true motion" column feeds the real camera motion to the same filter: it is the best this
filter can do. The hardware is within a few percent of it on every clip without moving objects.
So the fixed-point estimate is not the limit; the filter is. (A smarter filter that looks ahead
a few frames would do better, at the cost of latency and buffers.)

The other checks are the usual ones for this repo: the RTL equals the model bit for bit on whole
clips, at the VGA pins in every layout, with lost, shuffled and cut input, on flat, noisy and
jumping pictures (`make -C stab test`); the whole board with a simulated PC on its Ethernet pins
and a simulated camera on its Pmod pins (`make -C stab board`).

## 75.10 Try it

```
make -C stab model test board formal
python3 stab/host/vs_send.py --clip rough             # to a board at 192.168.7.10
python3 stab/host/vs_send.py my_shaky_video.mp4 --stats
```

SW[15:14] = 1x shows the original and the stabilized picture side by side; SW10 turns
stabilization off to compare; SW11 shows the black edges the crop zoom normally hides.

Ideas to take further: look-ahead smoothing (buffer a few frames), rolling-shutter correction
(a different motion per row band), a homography instead of a similarity for near scenes, or
tracking corners across many frames instead of re-detecting them every frame.
