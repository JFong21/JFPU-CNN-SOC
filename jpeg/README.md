# jpeg: camera video as JPEG over Ethernet, in RTL

An OV7670 camera (or a moving test picture) compressed to baseline JPEG in hardware and streamed
as RTP/JPEG (RFC 2435) over the Nexys A7's 100 Mbit/s Ethernet port, through the pure-RTL
UDP/IP stack in [`netstack/`](../netstack). No CPU and no firmware. Any RTP/JPEG player shows
it: `ffplay`/VLC with [`host/jpeg.sdp`](host/jpeg.sdp), or [`host/jpeg_view.py`](host/jpeg_view.py),
which needs only Python and a web browser. The beginner's guide is
[docs/learn/40-jpeg-video.md](../docs/learn/40-jpeg-video.md).

| the camera (simulated OV7670, Q 75) | the test picture (Q 60) |
|---|---|
| ![camera frame](docs/img/camera_q75.jpg) | ![test picture frame](docs/img/pattern_q60.jpg) |

Both are frames the simulated board sent as RTP datagrams, put back together exactly as a
player does (`make picture`).

**Status: simulation only.** Every scan is byte exact with [`model/jpeg_model.py`](model/jpeg_model.py),
which libjpeg (Pillow) and ffmpeg decode; in the whole-board simulation ffmpeg's own RTP/JPEG
receiver plays the stream. Vivado, the real camera and a real PC on the cable are still to do
(testplan JPG-08).

## What it does

| | |
|---|---|
| input | OV7670 at 320x240 (~15 frames a second; set up over SCCB by `ov7670_init`), or a test picture at 640x480 or 320x240, 30 frames a second |
| encoder | baseline JPEG, YCbCr 4:2:0, IJG quality 1-99 (the same tables RFC 2435 and ffmpeg make from Q), standard Huffman tables; ~1.5 clocks a pixel at 50 MHz |
| output | RTP/JPEG type 1, 1400 scan bytes a datagram, 90 kHz time stamps, to whoever subscribed or broadcast |
| control | UDP port 5004: `'J' 'S' port_hi port_lo q src` subscribes (port 0 = the sender's port; q 1..99; src 1 test 640x480, 2 test 320x240, 3 camera; other values keep the old setting), `'J' 'X'` stops; a subscription lasts 10 s unless renewed |
| switches | SW7..0 the last octet of 192.168.7.x (0: .10); SW15 broadcast to 255.255.255.255:5004 with no subscription; SW14 camera, SW13 320x240 test picture (when no subscription chose a source); SW12:11 the 7-segment view |
| LEDs | 0/1 frame received/sent, 2 streaming, 3 camera set up, 4 camera frames, 5 a frame skipped, 7:6 source, 15:8 the IP's last octet |
| 7-segment | SW12:11 = 00 frames sent / datagrams, 01 frames encoded / skipped, 10 frames with stale strips / frames thrown away (nobody watching), 11 control commands / camera frames |

Pixels come in raster order. When the encoder can't keep up (a noisy picture at high Q on a
busy network), it never sends a broken frame: a frame it can't start is **skipped** whole, and a
frame cut short (a short line, a new frame mid-frame, or no free strip slot) is finished from the
strip memory's old contents (**stale**, still a valid JPEG) and counted.

## Files

| file | what |
|---|---|
| `rtl/jpeg_strip.sv` | RGB565 -> YCbCr, 2x2 chroma averaging, two 16-line strip slots, a descriptor queue; reads 8x8 blocks Y0 Y1 Y2 Y3 Cb Cr per 16x16 macroblock; skips and stale fills |
| `rtl/jpeg_dct.sv` | integer 8x8 DCT (13-bit constants): one multiplier per output column, rows then columns through a transpose RAM, ping-pong, ~65 clocks a block |
| `rtl/jpeg_quant.sv` | zigzag read, quantize by a reciprocal multiply; the 128-entry reciprocal table for the next Q is built ahead by `rtl/jpeg_div.sv` in a second bank |
| `rtl/jpeg_huff.sv` | DC differences and AC run/size pairs to Huffman codes (ROMs from `rtl/jpeg_tables_pkg.sv`), one coefficient a clock |
| `rtl/jpeg_pack.sv` | codes to bytes, 0xFF stuffing, 1-bit padding at the end of a frame |
| `rtl/jpeg_enc.sv` | the encoder: strip -> dct -> quant -> huff -> pack |
| `rtl/rtp_jpeg.sv` | RTP/JPEG packetizer onto netstack's UDP stream (16 KiB scan FIFO) |
| `rtl/jpeg_ctl.sv` | control port (subscribe, stop, timeout) |
| `rtl/jpeg_cam.sv`, `rtl/ov7670_init.sv` | OV7670 DVP input (sampled on the 50 MHz clock), SCCB register set-up |
| `rtl/jpeg_pattern.sv` | the moving test picture |
| `rtl/jpeg_fifo.sv` | first-word-fall-through FIFO used throughout |
| `board/nexys_a7_jpeg_top.sv` | Nexys A7 top: netstack's clocking and PHY reset, the stack (TCP off), everything above |
| `constraints/nexys_a7_jpeg.xdc`, `scripts/build.tcl` | pins and RMII timing (netstack's) + the camera on Pmods JC/JD; Vivado batch build |
| `model/jpeg_model.py` | the bit-exact model, JFIF wrapping, RTP packetizing and depacketizing; `model/gen_tables.py` writes `rtl/jpeg_tables_pkg.sv` |
| `host/jpeg_view.py`, `host/jpeg.sdp` | the PC side |
| `dv/test_jpeg.py` | encoder block tests (Verilator, `dv/tb/jpeg_enc_tb.sv`) |
| `dv/test_board.py` | the whole board (`dv/tb/jpeg_board_tb.sv`): a PC on the RMII pins (scapy), the camera, ffmpeg's RTP receiver |

## Running

```sh
make -C jpeg model     # the model's self-test: libjpeg and ffmpeg decode it (~1 s)
make -C jpeg test      # 20 encoder block tests, byte exact (~40 s)
make -C jpeg board     # 5 whole-board tests (~2 min)
make -C jpeg cov       # both with coverage, ~8 min: 100% line/branch/toggle with dv/coverage_waivers.txt
make -C jpeg lint
make -C jpeg est       # Yosys size and path estimate (needs the guide 31 tools)
```

Needs Verilator 5, Python with numpy, Pillow, scapy and pytest, and ffmpeg.

On the board (not tried yet): build with `cd jpeg && vivado -mode batch -source scripts/build.tcl`,
connect the board to a PC with an address on 192.168.7.x, then
`python3 jpeg/host/jpeg_view.py --board 192.168.7.10 --src camera` and open
http://localhost:8080/, or put SW15 up and run
`ffplay -protocol_whitelist file,udp,rtp jpeg/host/jpeg.sdp`.

## Size and speed (estimates, no Vivado yet)

Yosys `synth_xilinx` on the whole board top (`make est`): ~5.5k LUTs plus 49 LUT-RAMs, ~4.1k
flip-flops, 25 DSP48s, 11 RAMB36 + 11 RAMB18. The encoder alone is ~2.6k LUTs, 25 DSPs,
5 RAMB36 + 11 RAMB18. Worst estimated path ~13 ns of the 20 ns clock (strip buffer write
enable). Unconfirmed until Vivado runs.
