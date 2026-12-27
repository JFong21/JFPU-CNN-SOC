# Digit demo: PC tools, protocol, board controls

## Drawing a digit

```sh
pip install -r host/requirements.txt
python host/draw_digit.py          # finds the board's USB serial port, or pass --port COM5
```

Draw with the mouse. Each time the pen lifts, the app sends the drawing to the board,
and the prediction appears on the rightmost 7-seg digit, the one-hot LEDs and in the
window, next to the 28x28 image the CNN actually saw. Add strokes to refine it, and
press C to start over. Keep SW0 down, since SW0 up shows cycles instead.

The drawing is treated the way MNIST was made: strokes redrawn at a fixed relative
width, fit to a 20x20 box, then centered by center of mass in 28x28.
`python host/test_draw_digit.py` checks that against the integer model.

## Sending images from a PC (iteration 2)

The board's USB port is also a serial port. `fw/infer.c` accepts images on it at
any time, at 1 Mbaud 8N1, alongside the button UI:

```sh
pip install -r host/requirements.txt
python host/cnn_host.py --port COM5 ping                 # the board's USB serial port (the higher one if it shows two)
python host/cnn_host.py --port COM5 mnist -n 10000       # all 10k test images, each checked
                                                         # bit-exact against ml/intmodel.py
python host/cnn_host.py --port COM5 image digit.png      # your own image: grayscale, inverted if
                                                         # it's dark-on-light, resized to 28x28
```

Protocol (all little-endian), defined in `fw/infer.c`:

| PC sends | board replies |
|---|---|
| `P` | `p` `CNN1` |
| `I` + 784 raw pixels (uint8) + sum of the pixels mod 256 | `R` + prediction (1 B) + 10 int32 scores + total cycles + 3 layer cycles (58 B), or `E` + code (1 bad checksum, 2 timeout, 3 overrun, 4 unknown command) |

The board quantizes pixels (`>> 1`) as it stores them, the same way the ROM images
were made, so a PC image and a ROM image go through identical hardware.

`make uart-sim` runs the same script against the Verilator model: the testbench puts
the SoC's UART on a pseudo-terminal (`+pty`), and the script sends the last 100 test
images (ones that aren't in the ROM) plus some deliberately bad frames. All 100
match the integer model exactly. A frame is about 7.9 ms on the wire at 1 Mbaud,
so expect around 110 images/s on the board, about 90 s for all 10k.

## Board UI (`fw/infer.c`)

- 7-seg: digits 7-6 image index, 5 prediction, 4 true label, 2-0 running correct count
- LEDs 9-0 one-hot prediction, 13 prediction == label, 15 scores match the integer
  model exactly (14 if they don't)
- BTNC next image. BTNU runs all 100 and shows `A`, correct count, mismatch count
- BTND diagnostics: per-layer checksums of image 0 vs the golden dump (`d1A9 600d`)
- SW0 shows the last inference's cycle count. SW15 is the simulation batch mode
- after an image arrives over the UART: digit 7 `C`, digits 5-2 images received,
  digit 0 the prediction, LED12 on, LEDs 9-0 one-hot prediction. Any button goes back
