# 14. The smart camera: camera in, monitor out

This guide covers the three pieces that turn the detector into a standalone camera: the OV7670
input (`rtl/cam_dvp.sv`), the VGA output with boxes (`rtl/vga_overlay.sv`), and the firmware that
decodes boxes on the board (`fw/boxes.h`, `fw/smartcam.h`). It assumes guides 6 (bus) and 9
(the detector's grid).

## The idea: one frame RAM, three users

The detector already had a 57,600-byte frame RAM (160x120, planar R, G, B, each byte `pixel >> 1`)
that Ethernet packets write. A block RAM has two ports. Port A belongs to the CPU. Port B was
Ethernet's, and now it is shared:

```
  camera (cam_dvp) ──┐ writes, when CTRL.OWN
  Ethernet (eth_rx) ─┼─► port B ◄── reads, in every other cycle ── VGA (vga_overlay)
                     │
  CPU ──────────────────► port A (copies a frame into the accelerator, reads boxes back)
```

Writers always win. That's safe because writers are slow: Ethernet delivers a byte every 4
cycles of the 50 MHz clock, and the camera 3 bytes every 8 or more. The display needs 120 words
per 4 screen lines (6,400 cycles), so it is never starved. The test `test_steal` takes 90% of the
cycles away from it and the picture is still exact.

## VGA in 60 seconds

A VGA monitor wants pixels at a fixed rate with two sync pulses. For 640x480 at 60 Hz:

| | visible | front porch | sync | back porch | total |
|---|---|---|---|---|---|
| horizontal (pixels) | 640 | 16 | 96 | 48 | 800 |
| vertical (lines) | 480 | 10 | 2 | 33 | 525 |

Pixel clock = 800 x 525 x 60 = 25.2 MHz. We use 25.0 MHz (the 50 MHz Ethernet clock with a clock
enable every other cycle), which gives 59.5 Hz; every monitor accepts that. Both syncs are active
low. The Nexys A7 turns 4 bits per colour into voltages with resistors, so colours are RGB444.

160x120 scaled 4x is exactly 640x480: screen pixel (x, y) shows frame pixel (x/4, y/4). Each frame
row is shown on 4 screen lines, so while one row is on screen there are 4 lines of time to fetch
the next one into the other half of a two-row buffer. That is the whole "frame buffer": 2 rows x
160 pixels x 12 bits, in LUTs. No extra block RAM, which matters because the BIG build uses 123 of
the 135.

## Drawing boxes without a frame buffer

The boxes are not drawn into memory. Each of 8 rectangle registers is compared with the current
screen position every pixel: inside the box and within 2 pixels of an edge means "draw the box's
colour here". Lower-numbered rectangles win. This costs about 40 comparators and no memory, and
moving a box is just writing 2 registers.

Changing 7 boxes takes 14 bus writes, and if the screen redrew halfway through you'd see half the
old boxes and half the new ones for a frame. So the registers are double-buffered: firmware
writes the "shadow" set, then COMMIT, and the hardware copies all of them at the start of the
vertical blank, when nothing is being drawn.

## The camera: oversampling instead of a new clock

The OV7670 sends one byte per PCLK rising edge while HREF is high, two bytes per RGB565 pixel,
and pulses VSYNC between frames. The obvious design clocks a capture block from PCLK, which adds a
third clock domain and needs PCLK on a clock-capable pin. `cam_dvp` instead samples all the
camera's pins with the 50 MHz clock (through two flip-flops each, against metastability) and
looks for PCLK going 0 then 1. That works if each PCLK half period gets at least one sample,
so PCLK must stay at or under 12.5 MHz; the firmware sets 6.25 MHz for margin. The `FAST` status
bit catches a PCLK that's too fast.

The sensor runs at QVGA (320x240). Keeping every other pixel of every other line gives 160x120.
Each kept pixel becomes three byte writes, one per plane, after converting 5/6/5 bits to 7:
`r7 = {r5, r5[4:3]}` repeats the top bits so full scale stays full scale.

Inference must not read a frame while the camera overwrites it. ARM captures exactly one whole
frame (from one VSYNC to the next) and stops. The firmware copies the frame into the accelerator's
buffer, re-arms at once, and runs the network while the next frame is captured. A frame that ends short
(a line missing, say, after the sensor's settings change) doesn't count, and a single shot that
lands on one simply tries again on the next frame until it gets a whole one.

Two consequences of that pipelining are worth knowing. The monitor shows the frame RAM, which the
camera is already overwriting with the next frame while the boxes still belong to the previous
one, so in camera mode the boxes lag the picture by a frame and a fast movement can show a torn
image for one frame. And if firmware hands the RAM back to Ethernet (clears OWN) halfway through
an Ethernet frame, the packets that arrived before the switch are lost to the camera's writes but
the frame can still complete; the firmware only switches between frames, so it never sees that.

## Boxes on the board, in integers

The network outputs an 8x10 grid of 5 int8 values per cell (guide 9). The PC decoded it in float
(`sigmoid`, `exp`). The board has no floating point and no multiplier, so `ml/det_fw_tables.py`
precomputes, for each of the 256 int8 values, the answer in pixels: the score, the centre offset
in its cell, the box width and height. Decoding a cell is then 5 table lookups. NMS compares
`inter * 100 >= 45 * union` in integers. `ml/det_netdef.py decode_int` is the same algorithm in
Python, and `fw/test_boxes.py` compiles `fw/boxes.h` for the PC and checks the two give identical
boxes on 20,000 grids.

## Try it

```sh
make -C dv vga        # writes whole frames to dv/build/vga/dump.hex and compares them
make -C dv cam        # a fake OV7670 in SystemVerilog, frames checked byte for byte
python3 fw/test_boxes.py -n 2000
```

Lab idea: change the border thickness to 3 pixels in `vga_overlay.sv` (the `edge_` line) and run
`make -C dv vga`. The test fails and tells you the first pixel that differs. Then make the Python
model in `test_vga_overlay.py` agree.
