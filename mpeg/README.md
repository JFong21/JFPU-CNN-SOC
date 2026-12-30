# mpeg: an MPEG-1 video player in hardware

The PC sends an MPEG-1 video file over Ethernet. The Nexys A7 decodes it with no CPU and plays it
on its VGA port. The whole decoder is RTL: start-code search, header and macroblock parsing, the
variable-length codes, dequantization, the inverse DCT, motion compensation (I, P and B pictures,
half-pel, forward/backward/bidirectional), four frame buffers in block RAM, the reordering from
decode order to display order, and a 640x480 VGA display that runs at the stream's frame rate.
Learning guide: [docs/learn/73-mpeg-player.md](../docs/learn/73-mpeg-player.md).

| | |
|---|---|
| `model/mp_model.py` | the decoder's specification: a bit-exact model of the RTL, including what it does with damaged data; `mp_tables.py` the standard's code tables, `gen.py` writes `rtl/mp_vlc.svh` |
| `model/mp_gen.py` | random-syntax stream generator: legal streams that use what encoders rarely do |
| `model/mp_disp_model.py` | the display arithmetic (BT.601 YUV to RGB, 2x2 dither), written from the equations |
| `rtl/` | `mp_bits` (bit window, start-code search), `mp_vld` (parser + dequantizer), `mp_idct` + `mp_recon` (IDCT, prediction, reconstruction), `mp_fbuf` (4 frame buffers), `mp_bufctl` (which buffer holds what, display order and timing), `mp_disp` (VGA), `mp_core` (all of them), `mp_udp` (the network side) |
| `board/`, `constraints/`, `scripts/build.tcl` | Nexys A7 top `nexys_a7_mpeg_top` (50 MHz) and the Vivado build |
| `dv/` | the model vs ffmpeg, mjpegtools, libmpeg2, IEEE 1180 (`test_model.py`); the core RTL vs ffmpeg's frames and the model (`test_core.py`); the whole board with a PC on its Ethernet pins (`test_board.py`) |
| `host/mp_send.py` | the PC side: sends a file (or converts any video with ffmpeg first) with flow control, prints the board's counters |

Run: `make -C mpeg model | units | test | board | cov | lint | est` (see the Makefile header).
The tests need ffmpeg, and for some checks mjpegtools (`mpeg2enc`) and libmpeg2 (`mpeg2dec`):
`apt-get install ffmpeg mjpegtools mpeg2dec`, plus Verilator 5.020 and `pip install pytest numpy`.

**Play a video.** Build the bitstream (`scripts/build.tcl`), load it, connect the board to the PC
with a cable (PC address 192.168.7.1/24), a VGA monitor to the board, then:

    python3 mpeg/host/mp_send.py --convert any_video.mp4

`--convert` makes a 320x240 (or smaller, same shape) MPEG-1 stream at 1 Mbit/s with ffmpeg. Use
only video you made or that is freely licensed. The test streams here are all generated
(ffmpeg's `testsrc2`, `mandelbrot`, `life`, `smptehdbars` sources and `model/mp_gen.py`).

## How it is tested, and what counts as right

- **Against ffmpeg, bit for bit.** MPEG-1 lets every decoder use its own inverse DCT as long as
  it is close to the exact one (IEEE 1180), so two good decoders can differ by a little. This one
  uses ffmpeg's "simple" integer IDCT exactly, so its pictures must equal
  `ffmpeg -threads 1 -cpuflags 0 -idct simple` decoding (ffmpeg 6.1.1) in every pixel. Zero
  difference is accepted, and nothing else. That holds for 7 ffmpeg encoder settings (B pictures,
  custom matrices, odd sizes, slices across rows, rate-distortion and trellis, low bit rates with
  long vectors), for a stream from a second encoder (mjpegtools `mpeg2enc`), and for random-syntax
  streams (escapes, skip runs past 33, stuffing, every macroblock type, f_code 1 to 7, full-pel
  vectors, extra information fields). Each picture is compared as a whole (all three planes) in
  display order. The RTL is compared both with ffmpeg's frames directly and with the model.
- **Against decoders with another IDCT** (libmpeg2's own, ffmpeg's floating-point `faani`): the
  drift through P and B pictures is measured, not hidden. The limits: no pixel more than 3 off, and
  PSNR at least 55 dB on encoder streams (measured: at most 2 off, 64 to 70 dB).
- **The IDCT itself** passes IEEE 1180-1990's test (10,000 random blocks x 3 ranges x 2 signs:
  peak error 1, mean square errors and mean errors under the limits).
- **Damaged, cut and late data**: bit flips, junk, cuts and holes (gap marks where datagrams went
  missing). The rules for what the decoder does then are written in the model's header, and the RTL
  must match the model on every picture, counter and the display order, and never hang. A test
  bench check also stops the run if the decoder ever writes into the picture on the screen, a
  picture waiting to be shown, or a reference.
- **The VGA pins**: every pixel of every display frame equals `mp_disp_model.py` for the picture
  on the screen. The 24, 25 and 30 picture/s cadences are checked against the 60 Hz vsyncs.
- **The board**: the whole top, netstack included, with a simulated PC on the RMII pins sending
  as `mp_send.py` does.

## Protocol

UDP, numbers big-endian. The board is 192.168.7.10, or 192.168.7.SW[7:0] when SW[7:0] isn't 0.

| | |
|---|---|
| stream to port 28200 | `'M' 'V'`, flags (16 bits, bit 0 = a new stream starts), sequence number (32), then the next bytes of the MPEG-1 video stream (any number, cut anywhere; mp_send.py sends 1024) |
| `'Q'` to port 28201 | answered from 28201 with `'M' 'S'` and 16 counters (32 bits): bytes seen, bytes taken, bytes read by the decoder, datagrams, datagrams lost (sequence jumps), dropped (FIFO full), late (older than expected: dropped), bad (no `'M' 'V'`), stream ends, pictures decoded, display changes, errors, pictures skipped, macroblocks concealed, picture size (width << 16 \| height), FIFO entries used |
| `'E'` to port 28201 | the stream is over: the last picture is finished and shown, the references forgotten |

A datagram goes into the 16 KiB FIFO whole or is dropped whole. A lost, dropped or late
datagram leaves a gap mark in the FIFO, so the decoder abandons what it was parsing there and
looks for the next start code. The macroblocks it missed are concealed (copied from the last
reference) when the picture ends. A new stream, an `'E'`, or half a second with the FIFO empty (no data, and none waiting) puts an
end-of-stream entry in the FIFO (a gap mark and a sequence end code). The PC keeps the FIFO from
overflowing. It sends only while what it has sent but the board hasn't seen, plus what the FIFO
holds, fits. The board plays at the stream's frame rate, so the file goes at the speed the board
takes it.

## Size and speed

One 50 MHz clock (the Ethernet one); VGA 640x480 at 60 Hz with a pixel every other clock, each
picture pixel shown 2x2, the picture centred. Up to 320x240 (SIF is 352x240; it doesn't fit the
frame buffers). Decoding takes 3.5 to 4.2 ms a 320x240 picture (175k to 207k clocks, the most for
pictures with every block coded), so about 240 pictures a second. The display needs 30. The
Ethernet stream needs about 1 Mbit/s of the 100.

The four frame buffers (4 x 115,200 bytes) take 116 of the XC7A100T's 135 block RAMs. That is
the reason for the 320x240 limit.

Open-source estimate (`make -C mpeg est`: Yosys + read_slang, nextpnr-xilinx; not Vivado):
122 RAMB36 (116 frame buffers + 4 FIFO + 2 netstack), 29 DSP48, about 17.5k LUTs, 19.4k flip-flops
(most are the display's two line buffers and the reconstruction tiles), worst path about 14.2 ns
estimated against 20 ns, nextpnr 40.9 MHz (nextpnr reads 30 to 45% slower than Vivado on these
designs). The worst path is the bit window: the parser decodes a code from the window and the
window shifts by its length in the same clock.

Vivado 2023.2 at 38249f7: 50 MHz met, WNS +0.635 ns, WHS +0.016 ns, 0 failing endpoints, 12,575 LUTs (56 as memory), 19,401 flip-flops, 122.5 of 135 block RAMs, 34 DSP48. Vivado's worst path is the same
loop: bit window -> code decode -> motion vector prediction in one clock (22 logic levels). The
board itself has not been run yet.

Gotcha found by the estimate: with the frame-buffer banks written inline, Yosys/read_slang built
each 4 KB bank from 2 block RAMs (238 in all, more than the chip has). The banks are now a
separate module (`mp_bram`) with one write/read port and one read port, and take 1 each.
