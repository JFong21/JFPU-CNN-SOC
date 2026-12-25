# 40. Camera video as JPEG over Ethernet

A 320x240 colour frame is 153,600 bytes in the camera's RGB565. Thirty of them a second is
37 Mbit/s: it fits a 100 Mbit/s cable, but VGA (147 Mbit/s) doesn't, and neither does a second
camera. JPEG shrinks a typical frame 20-40 times by throwing away what eyes don't notice. This
guide builds a **baseline JPEG encoder in hardware** for the Nexys A7 and streams its frames as
**RTP/JPEG** through the pure-RTL UDP/IP stack of [netstack](../../netstack/docs/learn),
so an ordinary video player on a PC shows the camera. There is no CPU: every step is RTL.

| the camera (simulated OV7670, Q 75: 6,994 bytes) | the test picture (Q 60: 4,613 bytes) |
|---|---|
| ![camera frame](../../jpeg/docs/img/camera_q75.jpg) | ![test picture frame](../../jpeg/docs/img/pattern_q60.jpg) |

Both pictures are frames the simulated board sent as datagrams, put back together the way a
player does. Files: `jpeg/` ([README](../../jpeg/README.md)). The spec of truth is
`jpeg/model/jpeg_model.py`; the RTL matches it byte for byte. **Every result here is from
simulation**: no Vivado run, no real camera, no real cable yet.

## 40.1 The steps, and why each one

| step | what it does | why it shrinks the picture |
|---|---|---|
| RGB -> YCbCr | brightness Y and two colour differences Cb, Cr | eyes see detail in brightness much more than in colour |
| 4:2:0 | one Cb and one Cr for each 2x2 pixels | half the samples gone, hardly visible |
| 8x8 DCT | each 8x8 block as 64 "how much of this pattern" numbers | a smooth block becomes a few big numbers and many near zero |
| quantize | divide each number by a step, round | fine detail rounds to 0; the quality setting picks the steps |
| zigzag + Huffman | list the 64 numbers low to high frequency, code runs of zeros | zeros cost almost nothing; common values get short codes |
| pack | bits into bytes, 0xFF followed by 0x00 | a byte stream a decoder can read |

Only quantization loses information. Everything else can be undone exactly. Q (1..99) scales the
standard quantization tables of the JPEG spec (the IJG formula: `5000/Q` below 50, `200 - 2Q`
above). The same formula is in RFC 2435 and ffmpeg, which matters in 40.7.

On the mixed test picture (320x240, `M.test_image(..., "mix")`):

| Q | 10 | 25 | 50 | 75 | 90 | 99 |
|---|---|---|---|---|---|---|
| bytes | 2,101 | 3,293 | 4,778 | 6,984 | 10,681 | 23,064 |
| luma PSNR (dB) | 27.2 | 29.6 | 34.0 | 39.1 | 45.0 | 50.3 |

PSNR compares the decoded picture with the original: 30 dB looks soft, 40 dB is hard to tell apart.

## 40.2 Colour, and why the encoder works in strips

`jpeg_strip` turns each RGB565 pixel into Y, Cb, Cr with 8-bit integer weights
(`Y = (77R + 150G + 29B + 128) >> 8`), and averages Cb and Cr over 2x2 pixels: it adds each
horizontal pair as the pixel arrives, then the pair sums of two lines, and rounds.

The camera sends pixels in raster order, a line at a time, but JPEG wants 8x8 blocks, and with
4:2:0 a 16x16 **macroblock** (four Y blocks, one Cb, one Cr). So the encoder must hold 16 lines
before it can start: a **strip**. It has two strip slots in block RAM. While the camera fills one,
the reader takes blocks out of the other (Y0 Y1 Y2 Y3 Cb Cr for each macroblock) and feeds the
DCT. A 640-wide strip is 10,240 Y bytes plus 5,120 Cb/Cr bytes, so two strips are 30 KB of
block RAM; a whole frame (460 KB) would take most of the chip's.

## 40.3 The DCT in integers

The DCT writes a block as a sum of 64 cosine patterns, from flat (the **DC** coefficient: the
block's average) to a fine checkerboard. Here is a block from the test picture with a diagonal
edge (samples minus 128) and its first 24 quantized coefficients at Q 50, in zigzag order:

```
 79  32 -14 -14 -14 -14 -12 -10          20 13 -9 -1 2 -1 0 4 -2 0 0 0
 79  79  56 -14 -14 -14 -12 -10    ->    1 -1 0 0 0 1 0 0 0 0 0 0 ...
 79  79  79  55 -16 -16 -14 -12          (11 of the 64 are not zero)
 ...
```

The 2-D DCT is two 1-D DCTs: one on each row, then one on each column of the result.
`jpeg_dct` uses 13-bit integer cosines (`round(8192 * c(k)/2 * cos(...))`) and 8 multipliers:
each clock one sample enters and is multiplied by the 8 cosines of its position, adding into 8
accumulators, so after 8 samples a whole row's 8 outputs are ready. Rows go into a transpose RAM;
the column pass reads them back down the columns the same way. About 65 clocks a block, two
blocks in flight (ping-pong buffers). The row result is rounded at 11 bits and the column result
keeps 3 fraction bits for the quantizer, which brought high-Q pictures to within 0.1 dB of
libjpeg's floating-point-accurate DCT.

Throughput: 6 blocks per 256 pixels is ~1.5 clocks a pixel. A 640x480 frame takes ~9 ms of the
50 MHz clock, so 30 frames a second uses about a third of it.

## 40.4 Dividing without a divider

Quantizing is `round(F / step)` for each of 64 steps that change with Q. Dividing every
coefficient would need a divider per clock. Instead `jpeg_quant` multiplies by a stored
reciprocal, `round(2^16 / step)`, in a DSP and shifts: `(|F| x recip + 2^18) >> 19` (the 3
fraction bits from the DCT make it 19, not 16). The model does the same integer steps, so the
two agree exactly. (Against true division the result can be one off for rare values; the
decoder can't tell.)

The 128 reciprocals (luma and chroma tables) must be rebuilt when Q changes. A serial divider
(`jpeg_div`, one bit a clock) does that in ~5,600 clocks. The first version built the table at
the start of each frame and stalled for those clocks; with the camera running that was enough to
lose the frame. Now there are two banks: the next Q's table is built in the background while the
current frame uses the other, and a frame starts with whichever bank holds its Q.

## 40.5 Huffman codes and bytes

After quantization most coefficients are 0. `jpeg_huff` walks them in zigzag order (low
frequencies first, so the zeros bunch at the end) one per clock:

- **DC**: the difference from the previous block's DC of the same component, coded as a size
  category (Huffman) plus that many raw bits.
- **AC**: each non-zero value as (run of zeros before it, size), one Huffman code, plus the raw
  bits. 16 zeros in a row are a ZRL code; zeros to the end of the block are one EOB code.

The codes come from the standard tables in Annex K of the JPEG spec, held in two small ROMs
(`model/gen_tables.py` writes `rtl/jpeg_tables_pkg.sv`). Using the standard tables costs a few
percent of size against tables tuned per picture, but the receiver knows them without being told.

`jpeg_pack` appends each code to a 64-bit accumulator and sends out a byte whenever it holds 9
bits or more. A 0xFF byte must be followed by 0x00, or the decoder would read it as a marker. At
the end of a frame the last byte is padded with 1s. A test (`test_last_byte_stuffed`) uses a
picture found by searching the model for one whose padded last byte is 0xFF.

## 40.6 When the encoder can't keep up

The camera doesn't wait. If the encoder is slow (a noisy picture at high Q, or a network that
can't take the bytes), lines keep coming. The rule is: **never send a broken JPEG**.

- A new frame starts only if a slot is free and at most one strip is waiting. Otherwise the
  whole frame is **skipped** (counted, shown on the 7-segment display).
- A frame that is already being sent and can't continue (no free slot for the next strip, a
  short line, a new frame arriving early) is finished **stale**: the reader encodes the rest of
  the strips from whatever the slots hold. The frame is still a valid JPEG of the right size,
  with an old strip at the bottom; it is counted too.

Back-pressure runs the whole way: the packetizer's FIFO full stops `jpeg_pack`, which stops the
Huffman coder, which stops the quantizer (it only reads a coefficient when its output FIFO has
room for everything in flight), which stops the DCT, which stops the strip reader. Then the
strips stay busy, and the writer starts skipping. `test_network_slower_than_encoder` makes this
happen with a noisy camera picture at Q 95 (90 KB a frame) and a 2 KiB FIFO: every frame that
comes out is still byte exact.

## 40.7 RTP/JPEG: sending only the scan

RFC 2435 says how to send JPEG frames in RTP datagrams. Each datagram has the RTP header (a
sequence number, a 90 kHz time stamp, a marker on a frame's last datagram), an 8-byte JPEG header
(the byte offset of this piece, the type 1 = 4:2:0, Q, width/8, height/8), and up to 1,400 bytes
of the scan. No JPEG headers and no tables are sent: with Q from 1 to 99 the receiver builds the
quantization tables from the same IJG formula, and type 1 means the standard Huffman tables. So
the encoder never makes a header at all, and ffmpeg, VLC and `jpeg_view.py` rebuild one.

`rtp_jpeg` keeps the scan in a 16 KiB FIFO and starts a datagram once its whole payload is
there (netstack's app interface wants the bytes without gaps once a datagram starts). It doesn't
know a frame's length until the last byte, so it always keeps a byte back; that way the last
datagram is never empty. When nobody is watching it still makes the datagrams and throws them
away at a byte a clock, so the encoder never stalls for an absent viewer.

Who gets the video: a PC sends `'J' 'S' port q src` to UDP port 5004 (`jpeg_ctl`), and the board
streams to that address for 10 s; `jpeg_view.py` repeats it every 2 s, so a closed viewer stops
the stream. With SW15 up the board broadcasts to 255.255.255.255:5004 and any player plays it
with `jpeg/host/jpeg.sdp`.

## 40.8 Checking it

1. **A model first.** `jpeg_model.py` is the encoder in numpy with the RTL's integer steps. Its
   output is wrapped in JFIF headers and decoded by libjpeg (Pillow) and ffmpeg, and compared with
   libjpeg's own encoder at the same Q (luma PSNR within ~0.1 dB up to Q 90).
2. **Block tests** (`make -C jpeg test`, 24 tests): pixels from a command file, random stalls on
   both outputs, every scan compared byte for byte with the model. Plus the ugly cases: ragged
   and short lines, frames cut short, settings changed mid-frame, all outputs stopped.
3. **The whole board** (`make -C jpeg board`, 5 tests): the Nexys A7 top in Verilator with a PC
   on the RMII pins. The PC (scapy) sends an ARP and a subscription; every datagram's headers are
   checked; each frame is matched to the pixels the encoder took. Then the datagrams are sent to
   **ffmpeg's real RTP/JPEG receiver** over a UDP socket, and the pictures it decodes are compared
   too. The camera test sets up a simulated OV7670 over SCCB (29 register writes) and streams it.
4. **Coverage** (`make -C jpeg cov`): 100% of lines, branches and toggles, with each exception
   written down with its reason in `jpeg/dv/coverage_waivers.txt`.

What the coverage found was mostly weak tests. One test was meant to cut a strip short while the
next slot was busy, but the slot was free in time, and the test passed either way. Breaking the
RTL on purpose (making that branch never taken) showed it: the test still passed. Now it uses a
wider picture and heavier stalls, and checks the strip before the fault picture-exact, so the
broken RTL fails it. Two clamps that Verilator's coverage reported as never reached were checked
the same way: remove the clamp and a test fails, so they are exercised and the counter is wrong.

A review found one more. A frame finished from stale strips was only checked by decoding it
with Pillow, and libjpeg quietly fills in a scan that ends early. Making the stale descriptor one
strip short (`count = f_h16 - strip - 1`) passed every test. `test_random_frames_strict` now walks
each scan with the Huffman tables itself: exactly `w16 x h16` macroblocks, every 0xFF stuffed,
nothing left but the last byte's padding. It runs random sizes, qualities, cut frames, lost
pixel runs and stalls, and fails on that broken RTL.

## 40.9 Size and speed (estimates)

From Yosys (`make -C jpeg est`, guide 31): the whole board top is ~5.5k LUTs, ~4.1k flip-flops,
25 DSPs and 11 RAMB36 + 11 RAMB18; the encoder alone ~2.6k LUTs, 25 DSPs (16 of them the DCT's
multipliers), 5 RAMB36 + 11 RAMB18. The worst estimated path
is ~13 ns against the 20 ns clock (into a strip RAM's write enable). Vivado may disagree by a few
nanoseconds either way: there is plenty of room, but it is not confirmed.

## 40.10 Try this

- Run `python3 jpeg/model/jpeg_model.py` and look at `M.quant_blocks(img, q)["quant"]` for a
  flat and a noisy picture: count the zeros, then the bytes.
- Change `PAYLOAD` in `rtp_jpeg` to 500 and watch the datagram count in `make -C jpeg board`.
- Encode the same picture with the model and with Pillow at `quality=75, optimize=True`
  (Huffman tables tuned to the picture): how much do tuned tables save over the standard ones?
- On the board: put SW15 up and play the stream with `ffplay -protocol_whitelist file,udp,rtp
  jpeg/host/jpeg.sdp`, then press a few switches and watch the 7-segment counters.
