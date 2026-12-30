# 73. A video player in hardware: MPEG-1 decoding with no CPU

`mpeg/` turns the Nexys A7 into a video player. The PC sends an MPEG-1 video file over
Ethernet. The board decodes it and shows it on a VGA monitor. No processor is involved: every
step from finding a start code to the colour of a VGA pixel is RTL.

MPEG-1 (1993) is the format of Video CDs. It is old, but almost every video codec since (MPEG-2,
H.264, HEVC, AV1) uses its ideas: blocks, a transform, quantization, variable-length codes,
motion vectors and pictures predicted from other pictures. A decoder for it is a good way to
learn how all of them work.

What you'll meet:

- how video is compressed: I, P and B pictures, macroblocks, motion vectors, the DCT
- variable-length (Huffman) codes, and how hardware reads a stream one code at a time
- the inverse DCT in integer arithmetic, and why two correct decoders can give different pixels
- motion compensation with half-pixel vectors, done as a stream of 81 reads
- decode order vs display order, and four frame buffers that never deadlock
- what a decoder should do with damaged data, written down as rules and tested
- testing against established tools (ffmpeg, libmpeg2, IEEE 1180) instead of only your own model

## 73.1 How MPEG-1 compresses video

A picture is cut into **macroblocks** of 16x16 pixels. Colour is stored as Y (brightness) at
full resolution and Cb, Cr (colour differences) at half resolution each way, because eyes see
colour detail less than brightness. So a macroblock is four 8x8 Y blocks plus one 8x8 Cb and one
8x8 Cr block: six blocks.

There are three kinds of picture:

```
 display order:   I0  B1  B2  P3  B4  B5  P6 ...
                  |         ^ |        ^
                  +---------+ +--------+     P: predicted from the last I or P
                  B1, B2 use I0 and P3       B: from the I/P before AND the one after
 decode order:    I0  P3  B1  B2  P6  B4  B5 ...
```

- **I** (intra): coded on its own, like a JPEG.
- **P** (predicted): each macroblock says "take the 16x16 pixels at this offset (the motion
  vector) in the previous I/P picture, and add this small correction".
- **B** (bidirectional): the same, from the previous I/P picture, the next one, or the average
  of both.

A B picture needs the *next* I/P picture, so the encoder sends that one first. The decoder
decodes in stream order and must show in display order. That reordering is the job of the
buffer controller (73.6).

The correction (the residual), and every block of an I picture, goes through:

1. an 8x8 **DCT**: 64 pixels become 64 frequency coefficients, most of them near zero
2. **quantization**: each coefficient is divided by a step from a 64-entry matrix times a
   quantizer scale (1..31), and rounded. This is where information is lost.
3. a **zigzag** scan from low to high frequency, then (run of zeros, level) pairs, each written
   as one **variable-length code** from a fixed table: common pairs get short codes.

The decoder does it all backwards: codes to (run, level), dequantize, inverse DCT, add the
prediction, clip to 0..255.

## 73.2 The stream: start codes and headers

The stream is a nesting of headers, each starting with a byte-aligned **start code** `00 00 01 xx`:

```
 00 00 01 B3  sequence header   size, frame rate, optional quantizer matrices
 00 00 01 B8  group of pictures
 00 00 01 00  picture           type (I/P/B), vector ranges (f_code)
 00 00 01 01..AF  slice         a run of macroblocks starting on row xx-1; a quantizer scale
     macroblock: address increment (skips), type, quantizer?, vectors?, which blocks coded?, blocks
 00 00 01 B7  sequence end
```

Inside a slice nothing is byte-aligned and nothing has a length field. You only know where a
code ends by decoding it. So the decoder is a parser that reads one code at a time
(`rtl/mp_vld.sv`) in front of a bit reader (`rtl/mp_bits.sv`).

## 73.3 Reading variable-length codes in hardware

`mp_bits` keeps a 32-bit window of the next stream bits (`win`, with `nb` of them valid) and
refills it a byte at a time from the input FIFO. Each clock the parser looks at the top of the
window, decodes one code with a table, and says how many bits it used (`take`). The window
shifts by that much.

The tables are `casez` functions generated from the standard's tables (`model/gen.py` writes
`rtl/mp_vlc.svh`):

```systemverilog
function automatic logic [18:0] vlc_dct(input logic [15:0] b);   // {valid, length, kind, run, level}
    casez (b)
        16'b11??????????????: return {1'b1, 5'd2, 2'd0, 5'd0, 6'd1};   // run 0, level 1
        16'b011?????????????: return {1'b1, 5'd3, 2'd0, 5'd1, 6'd1};   // run 1, level 1
        ...
```

One rule makes damaged data safe: the parser takes a code only when **all** of its bits are in
the window. If they aren't, it waits for more bytes. But if the next FIFO entry is a **gap mark**
(data was lost there), waiting would be forever, so it is an error instead (73.7).

A coefficient a clock goes into a three-stage **dequantizer** pipeline (multiply by quantizer x
matrix entry, `>> 4`, make odd ("mismatch control"), clamp to 12 bits) and is written into one of
two coefficient buffers. The parser fills one buffer while the reconstruction unit works on the
other.

## 73.4 The inverse DCT, and why "correct" isn't one answer

The exact inverse DCT uses cosines. Real decoders use integer approximations, and the standard
lets every decoder use its own, as long as it passes IEEE 1180's accuracy test: compared with
the exact one in double precision, at most 1 off on any pixel, and small average errors.

Two good decoders can therefore give different pixels. Worse, a P picture is built from the last
picture, so a difference of 1 in one picture carries into the next ones: **drift**. That is why
an encoder must send an I picture every so often.

This decoder copies one integer IDCT exactly: ffmpeg's "simple" IDCT (8-bit), the default in its
C code. Then there is one right answer for every legal stream: ffmpeg's own output with
`-idct simple -cpuflags 0`. The tests demand zero difference from it. Other decoders are measured
too (73.9).

The IDCT is separable: 8 one-dimensional passes on the rows, then 8 on the columns.
`rtl/mp_idct.sv` is one pass, pipelined, one row or column a clock:

```
 rows:    s = W4*x0 + 2^10 + W2*x2 + ...   keep bits [26:11] (ffmpeg: (int)s >> 11 stored as int16)
 columns: s = W4*(x0 + 32) + ...           keep bits [31:20] (ffmpeg: (int)s >> 20)
 W1..W7 = 22725 21407 19266 16383 12873 8867 4520   (cos(k*pi/16) * sqrt(2) * 2^14)
```

The sums are kept at full width (36 bits). Taking the same bit slices as ffmpeg's wrapping
32-bit C arithmetic gives the same answer even for odd inputs.

## 73.5 Motion compensation as a stream

A vector is in half pixels. A half-pixel position is the average of two or four neighbours,
rounded up: `(a + b + 1) >> 1` or `(a + b + c + d + 2) >> 2`. A B block that uses both
references averages the two predictions again.

`rtl/mp_recon.sv` does the 8x8 block in one sweep. It reads the 9x9 pixels around the block from
each reference (81 reads, one a clock; the two references are in different frame buffers, so
both are read at once), row by row. The pixel to the left, the one above and the one above-left
are the same stream delayed by 1, 9 and 10 clocks. So every half-pel case comes out at the same
clock, and the 64 results go straight into the picture being decoded:

```
 stream of the 9x9 tile:  ... p[r-1][c-1]  p[r-1][c] ... p[r][c-1]  p[r][c]
                               delay 10     delay 9       delay 1    now
```

Coordinates are clamped to the coded picture. A legal stream never points outside it, but a
damaged one might, so the clamp is a cheap safety net.

About 115 clocks a block, 700 a macroblock. A 320x240 picture (300 macroblocks) takes 3.5 to 4.2
ms at 50 MHz.

## 73.6 Four frame buffers, display order and timing

Each frame buffer holds a 320x240 picture (115,200 bytes). There are four, in 116 of the FPGA's
135 block RAMs. That is the whole reason for the 320x240 limit. At any time a buffer is one of:

- the older reference (a B picture's forward one)
- the newer reference
- on the screen
- waiting in the display queue
- being decoded

`rtl/mp_bufctl.sv` gives each new picture a free buffer. Two references, plus the screen, plus
the one being decoded makes four, so a free buffer always appears once the display moves on. The
decoder waits at most until the next display tick and can never deadlock.

Reordering: a B picture joins the display queue when it starts (it is shown right after it is
decoded). An I or P picture joins when the *next* I or P picture starts, because B pictures that
come before it in display order may still follow in the stream.

The screen changes at a "tick": `rate` ticks a second out of the 60 Hz vsyncs. An accumulator
adds the frame rate each vsync and ticks when it passes 60, so 24 pictures a second shows each
picture for 3, 2, 3, 2... vsyncs and 25 for 2, 3, 2, 3, 2... The change happens in the vertical
blanking, so you never see half of one picture and half of the next. A picture that isn't ready
in time is shown late, never half-decoded.

The display (`rtl/mp_disp.sv`) reads the next picture line into a line buffer during the line
before, converts YCbCr to RGB with BT.601's equations in 8-bit integer coefficients, and dithers
the 8-bit colours down to the board's 4 bits with a 2x2 pattern (offsets 0, 8, 12, 4). Without
the dither, smooth gradients would show bands 16 levels apart.

## 73.7 Damaged data: rules, not luck

Over a network, datagrams get lost. A decoder that misreads one code is lost for the rest of the
slice, because nothing in a slice says where the next code starts. A standard says what a legal
stream is. It doesn't say what to do with a broken one. So the rules are written in the model's
header (`model/mp_model.py`), and the RTL must follow them exactly:

- the network side puts a **gap mark** in the FIFO wherever bytes are missing (a sequence number
  jump, a datagram dropped because the FIFO was full, a late one).
- reading past a gap in a header or slice is an error. So is an impossible code, a coefficient
  past 63, a macroblock outside the picture, a skip in an I picture...
- an error abandons the slice. The decoder looks for the next start code (the search steps over
  gap marks).
- when a picture ends, the macroblocks it never got are **concealed**: copied from the last
  reference picture (or mid-grey if there is none). That is roughly what the picture looked
  like a moment ago, which looks much better than garbage.
- a P picture with no reference, or a B picture without two, is skipped.

The end of a stream needed care. The board appends a sequence end code (`00 00 01 B7`) when the
PC says the stream is over, after half a second with nothing in its FIFO (a paused player keeps
its FIFO full, so pausing doesn't end the stream), or when a new stream starts. The
tests found that a bare end code isn't enough. A stream cut in the middle of a sequence header
that loads a quantizer matrix makes the parser read the next 64 bytes as matrix entries, and the
end code goes with them. The last picture then never reaches the screen. So the end of a stream
is a gap mark *and then* the end code: the mark stops whatever was being read. That rule needed
its own exception, which the tests also found. A complete stream that simply stops after its
last slice (ffmpeg writes no end code) would then count an error at the mark. Zero bits before a
mark, right after a macroblock, are stuffing: the slice ends cleanly.

## 73.8 The network side

`rtl/mp_udp.sv` sits on netstack's UDP interface. Stream datagrams (`'M' 'V'`, flags, sequence
number, bytes) go into a 16 KiB FIFO, whole or not at all. The PC keeps the FIFO from
overflowing: it asks for the board's counters (`'Q'`) and sends only while what it has sent but
the board hasn't seen yet, plus what the FIFO holds, fits. The board plays at the frame rate
written in the stream, so the file goes exactly as fast as it is watched.

The status reply waits until the stack holds no received frame for the board and the last reply
has left the wire. netstack can't receive while it is sending, and a reply at the wrong moment
would make it drop stream data (the same lesson as the Wi-Fi receiver, guide 72).

## 73.9 Testing against tools you didn't write

A bit-exact model is a good specification, but it is your own reading of the standard. If you
misread a table, the model and the RTL agree on the wrong answer. So the model itself is tested
against other people's code:

| check | what it catches |
|---|---|
| ffmpeg 6.1.1, bit for bit, 7 encoder settings + a second encoder (mjpegtools) | any misread table, rule or rounding, in the streams real encoders write |
| random-syntax streams (`model/mp_gen.py`), decoded by ffmpeg | the parts encoders rarely use: escape codes, skip runs over 33, stuffing, f_code up to 7, full-pel vectors, odd slices, every macroblock type |
| libmpeg2 and ffmpeg's float IDCT: at most 3 off, PSNR 55 dB or more | that the "one right answer" choice didn't hide a real error (measured: 2 off at most, 64-70 dB) |
| IEEE 1180-1990 (its own random generator and limits) | that the IDCT is a legal MPEG IDCT at all |

The random generator caught real things while it was being written. These were mistakes in the
generator, which ffmpeg then flagged as broken streams. A B picture skipping macroblocks reuses
the last vector, which can point outside the picture from the new position. And a B picture
needs two references decoded before it. Writing a generator makes you read the standard's rules
a second time, from the encoder's side.

Then the RTL is tested against the model (every picture, every counter, the display order) and
against ffmpeg's frames directly: on all those streams, 60 damaged ones, slow displays, stalled
input, and at the VGA pins against a display model written from the BT.601 equations. The whole
board, netstack included, is tested with a simulated PC sending through the RMII pins.

## 73.10 Try it

```
make -C mpeg model      # the model vs ffmpeg, libmpeg2, IEEE 1180
make -C mpeg test       # the decoder RTL vs ffmpeg's frames and the model
make -C mpeg board      # the whole board with a PC on its Ethernet pins
python3 mpeg/model/mp_gen.py 7 /tmp/r.m1v && ffplay /tmp/r.m1v    # what random syntax looks like
```

On the board: build with `mpeg/scripts/build.tcl`, then `python3 mpeg/host/mp_send.py --convert
your_video.mp4`. SW8 plays a picture every vsync (fast), SW9 pauses, the 7-segment display shows
pictures decoded and shown (SW12:11 picks errors/concealed, lost/dropped, bytes).

Vivado 2023.2 at 38249f7: 50 MHz met, WNS +0.635 ns, WHS +0.016 ns, 0 failing endpoints, 12,575 LUTs (56 as memory), 19,401 flip-flops, 122.5 of 135 block RAMs, 34 DSP48. The tightest path is
the bit window feeding the code decode and the motion-vector prediction in one clock. Not yet run
on a real board.

Things to try next:

- **Bigger pictures.** 352x240 (the Video CD size) needs 4 x 126,720 bytes: no longer fits in
  block RAM. The board's DDR2 could hold the frame buffers, but motion compensation reads 81
  scattered pixels a block, so it would need a cache.
- **Audio.** An MPEG-1 system stream carries MPEG audio layer II next to the video, and the
  board has an audio jack.
- **MPEG-2.** Interlaced pictures, field and dual-prime prediction, and a different
  quantization rule. Most of this decoder carries over.
