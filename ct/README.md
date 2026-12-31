# ct: a CT scanner's image reconstruction in hardware

The PC simulates a parallel-beam X-ray CT scanner: a phantom (a head, a chest, a hip with steel
implants, resolution bars), X-rays through it along 256 parallel lines a view, Beer-Lambert
attenuation, Poisson photon noise and detectors whose gains differ by a few per cent. It sends
each view, the 256 photon counts at one gantry angle, over Ethernet as it is "measured". The Nexys
A7 does the reconstruction in RTL, with no CPU: the log of each count against the detector's air
count (the line integral), the ramp filter on two views at a time with one 512-point FFT, filtered
backprojection into a 256 x 256 image, 16 pixels a clock, and it shows the sinogram and the image
on VGA as the picture builds up, view by view. The image goes back to the PC on request. Learning
guide: [docs/learn/85-ct-scanner.md](../docs/learn/85-ct-scanner.md).

| | |
|---|---|
| `model/ct_model.py` | the specification: a bit-exact model of everything the board computes (log table, filter tables, the FFT path, backprojection, the display, the screen, the datagrams, the pairing rules) |
| `model/ct_scene.py` | written apart from the model: the phantoms (ellipses in HU), their exact line integrals, the scanner (photons, noise, gains, air scan) |
| `model/evaluate.py` | accuracy against a float FBP and scikit-image's `iradon`, dose and noise, the four filter windows, number of views, air calibration, metal; writes `model/results.md`, `results.png` |
| `model/gen.py` | writes `rtl/ct_tables.svh`: the log table, the filter tables (4 windows), the dither, the screen's static text, the presets |
| `rtl/` | `ct_in` (counts to line integrals, sinogram, the pair buffer), `ct_filt` (two of radar's `rd_fft` and the filter multiply), `ct_bp` (16-lane backprojection, accumulator, display pass) with `ct_div` (the display gain), `ct_text`, `ct_vga`, `ct_core` (settings, presets, counters), `ct_udp` (views in, replies, counters, image rows out), `ct_ram` |
| `board/`, `constraints/`, `scripts/` | Nexys A7 top (netstack for Ethernet), the Vivado build, the open-source estimate |
| `host/ct_host.py` | scans, the demo, image read-back to PNG, counters (`--model` runs the model instead of the board) |
| `dv/` | model, core and whole-board tests against the model |
| `../formal/ct_div/`, `../formal/ct_in/` | the gain divider against long division; the pair buffer's safety rules (k-induction) |

Run: `make -C ct model | gen | test | board | formal | eval | demo | lint | est` (see the
Makefile header). Tests need Verilator 5 and `pip install numpy scipy scikit-image matplotlib
pytest`; formal needs `formal/setup.sh`.

## The scanner and the reconstruction

| | |
|---|---|
| geometry | parallel beam, 256 detectors 1 mm apart, image 256 x 256 pixels of 1 mm |
| views | any number up to 4095 a scan, at any angles (each datagram carries cos and sin, Q.20); 360 over 180 degrees is the default |
| photons | 60,000 a detector in air by default (`--dose`); a count is 16 bits |
| line integral | p = L(air) - L(count), L = log2 in Q4.12 from a leading-one detector and a 4096-entry table |
| filter | the band-limited ramp (Kak and Slaney) with a Ram-Lak, Shepp-Logan, cosine or Hann window; views zero-padded to 512; view a in the real part, view b in the imaginary part of one forward FFT, H multiplied (real, even), one inverse FFT gives both filtered views back |
| backprojection | 16 pixels a clock, linear interpolation (8-bit fraction), 27-bit saturating sums; 4,096 clocks a pair of views |
| display | the image in a window (width, level in HU) with 4x4 ordered dither to 16 greys; presets soft tissue 400/40, lung 1500/-600, bone 2000/300 on SW9:8 |

The left half of the screen is the sinogram (row = view), the right half the image; the text
shows the scan, views, the filter, the window and the scan time.

## Protocol

Views, UDP 28900, 528 bytes: `'C' 'T' flags 0 view(16) scan(16) cos(32) sin(32)` then 256 counts
(16-bit, big-endian). Flags: 1 the scan's first view, 2 its last, 4 an air view (the detectors'
own air counts, no object; it sets L(air) and is not backprojected). Views pair up in order; a
first view closes a half-open pair as a lone view; the last view closes its pair. A view whose scan
number differs from the last view's starts a scan too (its scan's first view was lost). A pair is
filtered with the window in force when it closed, even if a `'C'` comes while it waits. After the last
pair the board answers the sender with `'C' 'T' 'D' 0 scan(16) views(16) clocks(32)` (the clocks
from the first view to the finished image).

Control, UDP 28901: `'Q'` gives `'C' 'T' 'S'` and 16 counters (32-bit: datagrams, bad, lost
views, views, pairs, scans, air views, clocks held, replies, skipped, last scan's clocks, scans a
second, settings, switches, stack drops, rows sent); `'C'` + 12 bytes sets
`filter, G(16), O(16), sinogram shift, sinogram row shift, W(16), L(16), 0` (`host/ct_host.py`
works G and O out from the window); `'I' r n` reads image rows r..r+n-1 back, a reply a row:
`'C' 'T' 'I' 0 row(16)` and 256 int32 sums (mu = sum x pi ln2 / (4096 x 8 x views)).

## Results

`make eval` (`model/results.md`; the board's image is the model's, bit for bit):

- **Accuracy.** Noiseless, 360 views: the board is within 0.7-0.8 HU rms of a float filtered
  backprojection on the head, chest and bars (2 HU with the steel implants), and within 1.4-4 HU
  of scikit-image's `iradon`. The fixed point costs under 1 HU; filtered backprojection itself
  (edges, partial volume) costs far more against the true phantom.
- **Dose.** Noise goes as 1 / sqrt(photons): 44 HU sd in brain at 60,000 photons with Ram-Lak,
  354 HU at 1,000; the Hann window cuts it to 16 and 125 HU.
- **Filters.** Ram-Lak keeps 1.5 mm rods (32% contrast) at 63 HU noise; Hann loses them (5%)
  at 24 HU noise. Shepp-Logan and cosine sit in between.
- **Views.** 30 views leave 150 HU of streaks, 120 views 41 HU; from 240 on the error stays at
  ~37.6 HU (the phantom's edges, not the sampling).
- **Calibration.** Without the air scan the detectors' 3% gain spread shows as rings (75 HU
  rms); with it, 0.9 HU.
- **Metal.** Steel implants starve their lines of photons: streaks, 321 HU rms in soft tissue.
  No metal artefact reduction is done.
- **Speed.** A pair of views takes 4,096 clocks to backproject (82 us at 50 MHz), less than the
  two views take on the 100 Mbit/s wire (~95 us), so the board keeps up with the link: a
  360-view scan in ~17 ms, about 55 scans a second at best. At that pace the stack's two receive
  slots are the limit: any other datagram to the board in the middle of a scan (a `'Q'`, `'C'`,
  `'I'`, a ping) costs the view after it (the stack is still handing the last view over), and
  reading the image back during a scan holds the backprojector and loses more. A lost view just
  leaves the scan with one view fewer (a lost first view: the next one starts the scan by its scan
  number; a lost last view: no done reply). `ct_host.py` sends a scan over `--secs 1` and queries
  only between scans, so none of this happens there.

## Board

Address 192.168.7.10 (or 192.168.7.<SW7..0>). SW9:8 window preset (0 the PC's), SW10 picks what
the 7-segment shows, BTNC shows the last scan's clocks; LEDs for Ethernet, scan done, air scan,
working. Steps for the PC: `python3 ct/host/ct_host.py demo --board 192.168.7.10`.

## Vivado

2023.2, commit abed52d: 50 MHz met, WNS +3.197 ns (the RMII input pins; inside the design the worst
path has +5.854 ns, a high-fanout clock enable in `ct_bp`), WHS +0.007 ns; 15,399 LUTs (24%),
13,811 flip-flops, 101.5 block RAMs (75%), 136 DSPs (57%). Not yet run on a board.
