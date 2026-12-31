# 85. A CT scanner's reconstruction in hardware

`ct/` turns the Nexys A7 into the computer of an X-ray CT scanner. The PC plays the scanner: it
fires simulated X-rays through a phantom (a head, a chest, a hip with steel implants, resolution
bars) along 256 parallel lines, counts the photons that get through at each of 256 detectors, adds
the photon noise and the detectors' small gain errors, and sends each **view** (the 256 counts at
one gantry angle) over Ethernet as the gantry turns. The board does what the scanner's
reconstruction computer does, in RTL with no CPU: logs, the **ramp filter** on FFTs, and
**filtered backprojection** into a 256 x 256 image, with the picture building up on VGA view by
view.

What you'll meet:

- why an X-ray measurement is a **line integral** of the attenuation, and why it takes a log
  (Beer-Lambert), and an **air scan** to know what "no object" looks like
- the **sinogram**, and why smearing views back across the image (backprojection) gives a blurry
  picture
- the **central slice theorem**, and why the fix is a ramp filter |f| on each view: filtered
  backprojection (FBP)
- the band-limited ramp kernel, zero padding, and windows (Ram-Lak, Shepp-Logan, cosine, Hann)
  that trade sharpness against noise
- one complex FFT that filters **two real views at once**, and the inverse FFT done by a forward
  one
- a backprojector that does **16 pixels a clock** from one copy of the view per lane, and linear
  interpolation in fixed point
- a log2 from a leading-one detector and a table; a display window (width, level in HU) with
  ordered dither
- photon noise and dose, the number of views, rings from uncalibrated detectors and streaks from
  metal, all measured
- checks: a bit-exact model, an independent float FBP and scikit-image, formal proofs of the
  gain divider and the pair buffer

![the screen at the end of a head scan, 360 views over 180 degrees: left the sinogram (one row a
view, detector across; the rows are every second view), right the image in the soft-tissue window
(400 / 40 HU): the skull, the brain with the darker ventricles, and three small dense spots near
the back. The grain is the photon noise of 60,000 photons a detector. Rendered by the model, which
the RTL matches pixel for pixel](img/85-screen.png)

## 85.1 What an X-ray measures

An X-ray photon going through tissue is absorbed or scattered with a probability per millimetre
that depends on the material: its **attenuation coefficient** mu (water about 0.019 per mm at the
energies used here, bone about twice that, air nearly 0). Along a line through the body, a beam of
I0 photons comes out with

    I = I0 x exp(- integral of mu along the line)          (Beer-Lambert)

so the log of the ratio is the **line integral** of mu along the line:

    p = ln(I0 / I) = integral of mu ds

That is the whole trick of CT. One count tells you only a sum along one line, but sums along
enough lines at enough angles pin down mu everywhere. CT shows mu as **Hounsfield units**:
HU = 1000 (mu - mu_water) / mu_water, so water is 0, air -1000, soft tissue 20 to 80, bone
several hundred to 2000.

I0 is not one number: each detector has its own gain, and the tube's output varies across the
fan. So a scanner takes an **air scan** (no object) and keeps each detector's own I0. Here the
PC sends one as a view with the air flag; the board keeps L(air) per detector and subtracts:
`p = L(air) - L(count)`.

The board's log is log2, in Q4.12 (12 fraction bits): the position of the leading one gives the
integer part e, and a 4096-entry table gives the fraction from the 12 bits below it,
`L = 4096 e + LT[m]`. That is accurate to about 1/8000 in the log, far below the photon noise.
(`ct_in.sv`, `ct_model.log2c`.)

## 85.2 The sinogram and backprojection

In a **parallel-beam** scanner, a view at angle theta is 256 parallel lines, one per detector,
all perpendicular to the direction theta. A point at (X, Y) is seen by the detector at position

    s = X cos theta + Y sin theta

so over 180 degrees of views a single point traces a sine wave across the detector row. Stack the
views as rows and you get the **sinogram** (the left of the screen): every point of the object is
a sinusoid, and the head is the sum of all of them.

The obvious way back is **backprojection**: for each view, smear each detector's value back along
its line, across the whole image, and add up over the views. A point comes back as a peak, but
with a halo that falls off as 1/r: every view adds a line through the point, so the lines pile
up most at the point and less around it. The result is the true image blurred by 1/r, which looks
like a fog with the bright parts in the middle.

## 85.3 The ramp filter

The **central slice theorem** says why, and what fixes it: the 1D Fourier transform of a view at
angle theta is the slice through the image's 2D Fourier transform along that angle. Views at many
angles are slices through the centre of the 2D spectrum like spokes of a wheel. Near the centre
the spokes are close together, far out they spread: low frequencies are sampled densely, high
ones sparsely. Plain backprojection adds the spokes as if each covered the same area, so low
frequencies are over-weighted by 1/|f|, which is the 1/r blur.

The fix is to weight each view's spectrum by |f| first, a **ramp**: filter, then backproject.
That is **filtered backprojection**, and with enough views it is exact:

    mu(x, y) = (pi / K) x sum over the K views of q_k(x cos theta_k + y sin theta_k)
    q_k = p_k filtered by |f|

A sampled ramp is not quite |f|: the detector spacing limits the frequencies to half a cycle per
detector, and a ramp cut off sharply there has a kernel with a DC term that comes out wrong when
taken straight from |f| on a DFT grid. The **band-limited ramp** (Kak and Slaney) is built in
space instead:

    h[0] = 1/4,   h[n] = -1 / (pi n)^2 for odd n,   h[n] = 0 for even n != 0

and its DFT, `H = FFT(h)`, is what the board multiplies by (`gen.py` writes it as a table).

Two more things: the view is **zero-padded** from 256 to 512 points before the FFT, so the
circular convolution an FFT does doesn't wrap one edge of the view onto the other; and a
**window** on H rolls the ramp off at high frequencies. Ram-Lak (no window) is the sharpest and
noisiest, then Shepp-Logan (sinc), cosine and Hann (the smoothest). Noise is white in the views
and the ramp boosts it in proportion to frequency, so the window is a noise-against-detail choice
the radiologist makes per study. `'C'` picks one of the four (`cfg.filt`).

## 85.4 Two views in one FFT

The views are real. A complex FFT of a real signal wastes half its work: the spectrum is
Hermitian (X[-f] is the conjugate of X[f]). The classic trick puts **view a in the real part and
view b in the imaginary part** of one 512-point complex FFT. H is real and even, so multiplying
by H keeps the two halves apart: H x FFT(a + jb) = H FFT(a) + j H FFT(b), and the inverse FFT
gives back filtered a in the real part and filtered b in the imaginary part, exactly. No
separation step is needed, because H doesn't mix them.

The inverse FFT uses the forward FFT: IFFT(Y) = swap(FFT(swap(Y))) / N, where swap exchanges the
real and imaginary parts. So `ct_filt.sv` is two copies of the radar's streaming FFT
(`radar/rtl/rd_fft.sv`, R2SDF, 25-bit data, guide 84), the H multiply between them, and a
reorder memory, since the FFT's output comes in bit-reversed order.

Where the halvings go matters. The forward FFT halves in its first three stages (a 17-bit p can
grow by 512 over 9 stages); the inverse halves in five, so `q = 8 (p * h)`: three extra fraction
bits in the 18-bit filtered view. An earlier version halved more and was 10.6 HU away from float;
keeping those three bits brought it to 1.6 HU (and rounding the interpolation, next, to 0.77).

## 85.5 Backprojecting 16 pixels a clock

For each pixel and each view, backprojection finds where the pixel's ray hits the detector row,
`t = X cos theta + Y sin theta + 127.5`, reads q at the two detectors either side, and adds the
linear interpolation to the pixel's sum. 65,536 pixels a view, two views a pair: done one pixel
a clock that is 131,072 clocks a pair, far slower than the views arrive.

`ct_bp.sv` does **16 pixels a clock**: a row of 256 pixels is 16 groups of 16, and lane j handles
pixels j, j + 16, j + 32, ... Each lane needs its own read of q at its own t, so each lane has
its own copy of the filtered pair (16 small RAMs, written together as the filter produces q).
Each word holds q[i] and q[i+1] together, so one read gives both neighbours of the interpolation.
A pair of views (a and b, interleaved) takes 2 x 65,536 / 16 = 8,192 lane-clocks over the 16
lanes, 4,096 clocks a pair, and the accumulator RAM is 4,096 words of 16 x 27 bits.

t moves in a straight line across the image: `t = t00 + x cs - y sn` (Q.20, cs and sn the view's
cos and sin from the datagram), so each lane steps it by an add, never a multiply. Its fraction's
top 8 bits are the interpolation weight: `q[i] + ((q[i+1] - q[i]) f + 128) >> 8`. The +128 (round
to nearest instead of down) was worth 0.8 HU: without it every pixel is biased slightly toward
the lower detector, the same way, in every view.

The sum is 27 bits and saturates rather than wraps, so a scan of thousands of views of steel
comes out white, not black (`test_core_extremes` drives it there).

## 85.6 The picture as it builds

After each pair, a display pass turns the sums into 4-bit grey: the image so far divided by the
views so far k, in the window. With a window of width W and level L (in HU), the board computes

    g = min((G << 8) / k, 2^23 - 1)        once a pair (ct_div: 24 clocks, a bit a clock)
    pix = clamp(((sat25(acc) x g + 2^19) >> 20) + O)

where G and O come from the window (`ct_host.py` works them out, or SW9:8 picks a preset), then a
4x4 **ordered dither** (Bayer) turns 8 bits into 16 greys without contour bands. The divider is a
restoring division, one quotient bit a clock, so it is cheap and its answer is ready long before
the pass needs it.

Because each pair's backprojection adds a complete set of lines, the image is meaningful at every
step, just with fewer angles:

![half-way through the scan, 180 views over the first 90 degrees: the image is a stretched lens
of fine streaks along the directions seen so far; the second half of the scan fills in the other
directions](img/85-half.png)

## 85.7 Pairs, scans and the buffers

Views come one a datagram; the filter wants two. `ct_in.sv` pairs them in order: the first view
goes in the real half of a bank, the next in the imaginary half, and the full bank goes to
`ct_filt`. There are two banks, so one fills while the filter reads the other. Rules for the odd
cases (`ct_model.Board.feed`):

- an air view writes L(air) and is not backprojected
- a view flagged first, arriving with half a pair open, closes that half as a lone view (b
  empty) and starts a new scan; so does a view whose scan number isn't the last view's (its
  scan's first view was lost on the way, and without this rule the new scan would be added onto
  the old image)
- a view flagged last closes its pair, lone or not, and the scan's done reply goes back to its
  sender with the clocks it took
- the first pair of a scan writes the accumulator, later ones add
- a pair is filtered with the window in force when it closed (it carries it with it), not the
  one in force when the filter gets to it; a `'C'` in the middle of a scan changes only later pairs

When both banks are full, a new view's header waits and `ct_udp` holds the stack: datagrams queue
in the stack rather than being dropped (the "clocks held" counter). The stack has only two
receive slots, though: at the wire's full pace one is still handing the last view over when the
next arrives, so any other datagram to the board in between (a query, a ping) leaves no room and
the stack drops the view after it ("stack drops").

## 85.8 Checks

1. **The model.** `ct/model/ct_model.py` is the specification, bit for bit: the log table, the
   FFT path (the radar's FFT model), the filter tables, interpolation, the display, the screen,
   the datagrams and the pairing rules. `ct_scene.py` is written apart from it: phantoms as
   ellipses with exact line integrals, and the scanner's photons. `test_model.py` (9 tests) checks
   the model against float FBP and scikit-image's `iradon` and its own pieces against numpy.
2. **The RTL.** `test_core.py` (5 tests) runs `ct_core` under Verilator against the model: whole
   scans compared sum for sum, every pairing rule, settings and presets with the VGA pins
   captured and compared pixel for pixel, saturation at 800 views of steel, random views, back to
   back scans. `test_board.py` (2 tests) runs the whole board top with a simulated PC on its
   Ethernet pins: scans, read-back, settings, malformed datagrams, rows.
3. **Formal.** `formal/ct_div/` proves by k-induction that the gain divider gives
   `min((num << 8) / den, 2^23 - 1)` for every input, against a textbook long division run
   alongside (a check by multiplication, num << 8 = q den + r, chokes the solvers for hours a
   step: the comparison against a lockstep reference proves in a second). `formal/ct_in/` proves
   the pair buffer's safety for any order of headers, any data pace and any freeing: no sample
   is written into a bank the filter owns, go only with room, a half bank is never full, a full
   bank's record is steady and a bank stops being full only when freed. The harness shrinks a
   view to 4 bytes (a parameter) so covers reach both banks full in 24 steps. Five deliberate
   bugs are each caught (`formal/mutate.py`).

## 85.9 Results

From `ct/model/results.md` (`make -C ct eval`, the plots in `ct/model/results.png`):

- **Accuracy.** Noiseless, 360 views: board vs float FBP 0.77 HU rms (head), 0.71 (chest), 0.78
  (bars), 2.06 (hip, steel). Board vs scikit-image 1.4 to 4.1 HU (22 with steel). Both are far
  below FBP's own error against the phantom (26 to 38 HU from edges and partial volume).
- **Dose.** 44 HU noise in the brain at 60,000 photons, 89 at 15,000, 166 at 4,000, 354 at
  1,000: noise x sqrt(dose) stays at ~44, the 1 / sqrt law. A quarter of the dose doubles it.
- **Filters.** The bars phantom's 1.5 / 2 / 3 mm rods keep 32 / 50 / 91% of their contrast with
  Ram-Lak and 5 / 19 / 57% with Hann, while the noise drops from 63 to 24 HU.
- **Views.** 30 views: 150 HU of streaks; 60: 62; 120: 41; 240 or more: ~37.6, the floor set by
  the phantom's edges. The rule of thumb is pi/2 x detectors ~ 400 views over 180 degrees.
- **Calibration.** Detector gains 3% apart with no air scan: rings, 75 HU rms. With the air
  scan: 0.9 HU.
- **Metal.** Steel implants: 321 HU rms of streaks in soft tissue. Behind the steel almost no
  photons arrive, the log saturates, and the ramp filter spreads the error along those lines.
  Real scanners fill those lines in from their neighbours before filtering (metal artefact
  reduction).
- **Speed.** 4,096 clocks a pair (82 us at 50 MHz) against ~95 us for two views on the wire: the
  board keeps up with 100 Mbit/s, a 360-view scan in ~17 ms, as long as nothing else is sent to
  the board during the scan (85.7).

## 85.10 Try it

    make -C ct model test board formal       # the checks (~3 min)
    make -C ct eval                          # image quality (~25 s)
    make -C ct demo                          # a head scan through the model -> ct/build/head.png

Vivado 2023.2 meets 50 MHz with 3.2 ns to spare (5.9 ns inside the design): 15,399 LUTs,
101.5 block RAMs (75%: the 16 lane copies, the accumulator, the sinogram and the display), 136
DSPs (the FFTs, the filter multiply and the 16 interpolators).

On the board: build with `ct/scripts/build.tcl`, plug in Ethernet and VGA, give the PC
192.168.7.1, then `python3 ct/host/ct_host.py demo --board 192.168.7.10`. SW9:8 switch the
window (the PC's, soft tissue, lung, bone) on the finished image without rescanning, since the
display pass reruns from the sums.

Things to try:

- `--dose 1000` and `--filter hann`: watch the grain, and the bars' smallest rods vanish.
- `--views 30`, then 60, 120: the streaks, and where they point.
- `--no-air`: the rings, centred on the axis, one per misbehaving detector.
- `--phantom hip`: the metal streaks. Could the board find the starved lines (counts near 0) and
  interpolate them from their neighbours before the log?
- A **fan beam**: real scanners use a point source and a curved detector. Rebinning fan views to
  parallel ones is a resampling in the input; weighted FBP does it in the backprojection. Which
  fits this pipeline better?
