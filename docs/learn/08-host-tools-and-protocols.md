# 8. Host tools and protocols

The **host** is your PC. Three Python scripts in `host/` talk to the board, and all
three use protocols defined in the firmware. This guide explains what each script
does, the byte-level protocols, and the throughput math behind the frame rates.

```
host/
  cnn_host.py        send MNIST or your own images to the digit build, check the scores
  draw_digit.py      draw with the mouse, the board classifies it (tkinter GUI)
  test_draw_digit.py checks draw_digit's preprocessing against the integer model
  detect_cam.py      webcam / video file / dataset → the detector build, boxes drawn back
  requirements.txt   pyserial, numpy, pillow  (+ opencv-python for detect_cam)
```

---

## 8.1 Finding the board

The Nexys A7's USB port has an FTDI chip with two functions: JTAG (for programming) and a
UART. On the PC, the UART appears as a COM port (Windows) or `/dev/ttyUSBn` (Linux).
`find_port()` looks for FTDI's USB vendor id `0x0403` and picks the highest-numbered port,
which is the UART when two appear. On some PCs only one shows up. Either way, `--port COM6`
overrides it.

## 8.2 A protocol in one table

Every protocol here follows the same pattern: **a 1-byte command, a fixed-size payload,
a 1-byte checksum, and a reply that starts with a 1-byte tag.** It's simple to parse on a
CPU with no OS, and it's robust: a short read on either side times out instead of hanging.

### Digit build (`fw/infer.c`, `host/cnn_host.py`), 1 Mbaud 8N1

| PC sends | board replies |
|---|---|
| `P` | `p` `CNN1` |
| `I` + 784 pixels (uint8, raw 0..255) + sum8 | `R` + pred (1 B) + 10 × int32 scores + total cycles + 3 × layer cycles = 58 B |
| | or `E` + code: 1 bad checksum, 2 timeout (100 ms without a byte), 3 RX overrun, 4 unknown command |
| `Z` | `z`, and ends a *simulation* run |

**sum8** is the sum of the payload bytes mod 256. It's a weak checksum but enough to catch
a dropped byte. All multi-byte numbers are little-endian, the RISC-V byte order.

The board quantizes the pixels itself (`d[i] = c >> 1`) as it stores them, exactly the way
the ROM images were made, so a PC image and a ROM image go through identical hardware.

### Detector build (`fw/detect.c`, `host/detect_cam.py`), 4 Mbaud 8N1

| PC sends | board replies |
|---|---|
| `P` | `p` `DET1` |
| `F` + 57,600 bytes + sum8 | `R` + 400 grid bytes (int8, [5][8][10]) + cycles (u32) |
| `M` + reg | `m` + PHY register (u16) |

Here the PC sends **already-quantized** pixels: `pixel >> 1`, planar R then G then B, 160x120.

### Detector over Ethernet (UDP)

The board is **192.168.7.2**, MAC `02:4a:46:50:55:01`. It answers ARP, so your PC can find
its MAC. Set your PC's Ethernet adapter to 192.168.7.1 / 255.255.255.0.

```
PC → board, UDP to port 5005, one packet per 1400-byte chunk:
   "VF"  frame id (u16 LE)  byte offset (u32 LE)  up to 1400 pixel bytes
   57,600 / 1400 = 42 packets per frame (41 full + one of 200)

board → PC, UDP back to the sender's IP and port:
   'R'  400 grid bytes  cycles (u32 LE)
```

The hardware (`video_eth.sv`) recognises video packets and writes their pixels straight
into the frame RAM at the given offset. A frame "completes" when every byte of one id
arrived in packets with a good FCS. If a packet is lost, that frame never completes, the
PC's `recvfrom` times out after 0.3 s, and `detect_cam.py` skips the frame. UDP has no
retransmission, and for live video, skipping is the right choice anyway.

### Why the layering looks like this

```
 ┌──────────────────────────────────────┐
 │ "VF" id offset pixels                │  this project's protocol
 ├──────────────────────────────────────┤
 │ UDP: ports, length, checksum         │  8 bytes
 ├──────────────────────────────────────┤
 │ IPv4: addresses, length, TTL, csum   │  20 bytes
 ├──────────────────────────────────────┤
 │ Ethernet: dest MAC, src MAC, type    │  14 bytes  + FCS (CRC-32) at the end
 └──────────────────────────────────────┘
 the hardware skips the first 50 bytes (14+20+8+8) to reach the pixels (HDR = 50 in eth_rx)
```

## 8.3 Throughput math: where the fps comes from

A UART byte is 10 bits on the wire (start + 8 data + stop):

| link | raw rate | one payload | time |
|---|---|---|---|
| 1 Mbaud UART, digit | 100 kB/s | 786 B | 7.9 ms → about 110 images/s (plus the board's 0.74 ms) |
| 4 Mbaud UART, detector | 400 kB/s | 57,602 B | 144 ms → **6 fps measured** |
| 100 Mbit Ethernet | 12.5 MB/s | 57,600 B + headers | ~5 ms → the accelerator's 10.7 ms becomes the limit, about **50 fps possible** |

That's why Ethernet was the next step: at 4 Mbaud, the wire, not the accelerator, sets the
frame rate.

## 8.4 `cnn_host.py`

```sh
python host/cnn_host.py --port COM6 ping
python host/cnn_host.py --port COM6 mnist -n 10000     # all 10k test images
python host/cnn_host.py --port COM6 image digit.png    # your own image
```

In `mnist` mode, every reply's 10 scores are compared with `ml/intmodel.py`'s. A pass means
the board matches the integer model **exactly** on all 10,000 images, not just "gets the
same answer".

## 8.5 `draw_digit.py`

A tkinter canvas. Each time the pen lifts, the drawing is turned into a 28x28 image **the
way MNIST was made**, and that's the important part:

1. redraw the strokes at a fixed relative pen width (so a small drawing isn't a fat one after scaling)
2. crop to the bounding box and scale it to fit **20x20**, keeping the aspect ratio
3. paste it into 28x28 so its **centre of mass** is at the centre (13.5, 13.5)

A network only works well on inputs that look like its training data. MNIST digits are all
size-normalised and centre-of-mass-centred, so the app must do the same. Otherwise a
correctly-drawn "1" in a corner gets misread. `test_draw_digit.py` checks this
preprocessing end to end against the integer model.

## 8.6 `detect_cam.py`

```sh
python host/detect_cam.py                          # webcam over USB-UART
python host/detect_cam.py --eth 192.168.7.2        # webcam over Ethernet
python host/detect_cam.py --video clip.mp4         # a video file (or --images DIR)
python host/detect_cam.py --video clip.mp4 --record --compare   # keep a run to review
python host/detect_cam.py review build/runs/<time> # step through a recorded run
python host/detect_cam.py check -n 100             # COCO frames, bit-exact check + AP50
python host/detect_cam.py phy                      # PHY id and link status over MDIO
```

Per frame:

1. **`to_frame()`**: centre-crop the camera image to 4:3, resize to 160x120 with area
   averaging (`cv2.INTER_AREA`, the same resize the training data used), BGR → RGB,
   transpose to planar, `>> 1`.
2. **`link.infer()`**: send it and receive the 8x10x5 int8 grid.
3. **`nd.decode(grid, s_out, conf)`**: dequantize with the head's scale from
   `mem/det/meta.json`, apply sigmoids, turn cells into boxes, and run NMS
   (see [9. The person detector](09-person-detector.md)).
4. Draw rectangles and the scores, and show the fps and on-board milliseconds.

### Recording and reviewing a run

`--record` keeps a run folder (`build/runs/<time>`, or `--record DIR`):

| file | contents |
|---|---|
| `boxes.mp4` | the video as the network saw it (centre 4:3 crop), the board's boxes in green with scores |
| `log.jsonl` | one JSON line per frame: boxes `[score, x0, y0, x1, y1]` (fractions of the frame), round trip ms, board ms |
| `summary.json` | frames, skipped frames, mean round trip and board time, link, confidence threshold |
| `frames.bin` | with `--keep-frames`: the exact 57,600-byte frames sent, to replay through `ml/det_export.py run_int` |

`--compare` also runs the integer model on the PC for every frame. Its boxes are drawn thin red
under the board's green ones, and each log line gets `ref_boxes` and `mismatch_bytes` (how many of
the 400 grid bytes differ). Expect 0. It slows the PC side to about 5 fps.

`review <run>` steps through a recorded run: space plays or pauses, A/D or the arrows step,
P jumps to the next frame with people, M to the next frame that differed from the integer model,
and Q quits.

Why the board doesn't echo the frame back: the frame it ran on is already pinned down. The UART
path rejects a frame with a bad checksum, and Ethernet drops packets with a bad FCS. So the frames
you sent (`--keep-frames`) plus the grid that came back are a complete record. Echoing 57.6 KB per
frame would double the USB link time for no new information.

`check` mode is the strongest end-to-end test in the project. It sends real COCO
validation frames to the **real board** and compares every grid byte with `intmodel.py`.
100 of 100 matched bit for bit.

## Check yourself

1. Why does the detector protocol send `pixel >> 1` from the PC, while the digit protocol sends raw pixels?
2. At 4 Mbaud, what's the best possible frame rate for 57,602-byte frames, ignoring compute?
3. What happens on the board if one UDP packet of a frame is lost?

<details><summary>Answers</summary>

1. Either works. The digit firmware shifts as it stores (so it matches the ROM path), and the
   detector firmware stores the bytes untouched to keep its receive loop as short as possible.
2. 400,000 / 57,602 ≈ 6.9 fps. 6 measured, after compute and turnaround.
3. That frame id never reaches 57,600 bytes, so FRAME_READY never fires for it. The next id
   starts a new count, and the PC times out and moves on.

</details>

Next: [9. The person detector](09-person-detector.md).
