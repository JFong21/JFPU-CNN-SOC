# Smart camera, sound tracking and people counting

## Smart camera (the BIG build, standalone)

The detector board also works with no PC: an OV7670 camera on two Pmods feeds it, a VGA monitor
shows the picture with a box around each person, and a zone alarm drives an LED and a Pmod pin.
Same bitstream as the [person detector](person-detector.md) (`nexys_a7_det_top`); the camera and the monitor are optional.

| | |
|---|---|
| SW1 up | camera mode: frames from the OV7670 instead of Ethernet/UART (no replies are sent) |
| BTNL / BTNR | step the alarm zone: none, left third, middle third, right third, whole frame |
| LED10 | the camera answered on SCCB (product id 0x76) and is capturing |
| LED11, Pmod JB pin 1 | alarm: a person's box centre is inside the zone (buzzer or relay here) |
| VGA port | 640x480 at 60 Hz: the frame RAM scaled 4x, boxes in green, the zone yellow (red in alarm) |

The monitor shows the frame RAM in every mode, so Ethernet frames from `host/detect_cam.py` show up
on it too, with the board's own boxes. Wiring (Pmod pin numbers, all 3.3 V): JC 1-4, 7-10 = D0..D7;
JD 1 PCLK, 2 HREF, 3 VSYNC, 4 XCLK, 7 SIOC, 8 SIOD, 9 RESET, 10 PWDN; power from the Pmod's 3.3 V
and GND. Pins are in `constraints/nexys_a7_cam.xdc`.

### How it works

| block | |
|---|---|
| `rtl/cam_dvp.sv` (0x150F_0000) | OV7670 DVP, RGB565. Its pins are sampled on eth_clk (50 MHz), not clocked by PCLK, so PCLK must stay at or under 12.5 MHz (the firmware sets 6.25 MHz, QVGA ~15 fps). Keeps every other pixel and line of QVGA (or takes QQVGA as is), converts to the frame RAM's planar `>> 1` bytes, and raises the same FRAME_READY as an Ethernet frame. ARM captures exactly one whole frame, so the firmware re-arms right after copying a frame out and the next one is captured while the accelerator runs. SCCB is bit-banged through a register, like the PHY's MDIO |
| `rtl/vga_overlay.sv` (0x150E_0000) | 640x480 at 59.5 Hz from eth_clk / 2. No frame buffer of its own: it reads the frame RAM a line ahead (120 words per line, in cycles nobody is writing) into a two-line buffer. 8 rectangles (border or filled), double-buffered and swapped at the vertical blank by COMMIT |
| `rtl/video_sys.sv` | video_eth + the two above in the video slot. The frame RAM's second port is shared: the camera (when it owns the RAM, `CTRL.OWN`) or Ethernet writes, the display reads in the other cycles |
| `fw/boxes.h` | the grid decoded to boxes on the board: table-driven integer sigmoid/size (`fw/det_boxes.h`, made by `ml/det_fw_tables.py`), NMS at IoU 45%, up to 8 boxes. Bit-exact with `ml/det_netdef.py decode_int` (`python3 fw/test_boxes.py`: 20k grids); within 1.5 px of the float decode for 99.4% of boxes on realistic grids |
| `fw/smartcam.h` | OV7670 setup (QVGA RGB565, Linux driver values; colour tuning left at the sensor's auto defaults), the overlay, the zone alarm |

Verification: `make -C dv vga` (whole frames compared with a Python model at every pixel clock,
both syncs, borders, fills, overlap order, commit timing, the frame RAM's writers taking 90% of
the cycles, underrun), `make -C dv cam` (a DVP sensor model on its own PCLK: QQVGA, decimated QVGA,
byte swap, single shot, short and oversize frames, PCLK rates and phases, counters saturating,
SCCB), `make -C dv video_sys` (camera, VGA and Ethernet on one frame RAM: ownership, FRAME_READY,
the monitor exact while the camera or Ethernet writes). Line and branch coverage of both new
blocks is 100%. 14 more injected bugs in `dv/scripts/mutate.py`.

Not tried on hardware yet: the camera (none on hand) and the monitor. If the picture's colours
are off, try `CAM_CTRL` bit 3 (SWAP); `CAM_SIZE` reads what the sensor actually sends (expect 640
bytes x 240 lines).

## Sound-tracking camera (the BIG build)

Eight PDM microphones on Pmod JA (the array from `beamformer/`, fixed to the base) and a hobby
servo on Pmod JB pin 2 that pans the camera. A loud sound swings the camera to it; in camera
mode the detector's person found there is then kept in the middle of the picture, and drawn in
magenta. Same bitstream and firmware as the smart camera.

| | |
|---|---|
| SW3 up | tracking on (servo driven); down: back to straight ahead, then no pulses |
| SW12..8 | loudness threshold: a sound counts at mean beam power >= 2^SW (try 20, lower until a clap shows) |
| 7-seg (SW3 up, SW2 down) | digit 7 state (0 listen, 1 slew, 2 look, 3 track), 6 `S` when loud, 5 sound direction (0 = -90 .. 9 = +90 deg), 3-0 servo pulse in us |

```sh
make -C dv snd                 # the sound tracker block, bit-exact against beamformer/model
python3 fw/test_tracker.py     # the tracker in a simulated room (servo, camera, people, motor noise)
make -C dv track_soc           # fw/detect.c on the SoC: a sound at +40 deg moves the servo pin to 1945 us
make -C formal servo           # the servo can't be jerked, overshoot, hit its stops or runt-pulse
```

Parts beyond the smart camera's and the mic array's: an MG90S servo, a 5 V 2 A supply for it
(shared ground with the board), a pan bracket (guide 18, section 6). Not built on hardware yet.

**All the way round (guide 19).** The default detector bitstream builds the 360-degree version:
the eight mics on a 12 cm circle (72 beams, -180..+175 degrees, so it hears front from back)
and a stepper motor (TMC2209 STEP/DIR/EN on Pmod JB pins 3/4/7, a hall home switch on pin 8)
turning the camera on a 3:1 belt, +-270 degrees of cable wrap. Switching on homes it; a person
walked round and round is followed, with a whole-turn unwind at the cable's limit. `build.tcl
-mics line` builds the row-and-servo version above; the firmware works with either (the 7-seg's
digits 3-0 show the pan angle, 0..359, in the ring build).

```sh
make -C dv snd_ring            # the ring: 72 beams bit-exact against the model, sounds from behind
make -C dv stepper             # the stepper drive: ramps, reversals, limits, homing
make -C dv track_soc_ring      # fw/detect.c on the SoC: homes, then turns to a sound at +140 deg
make -C formal stepper         # never loses count, DIR setup, pulse widths, limits, speed ramp
```

## People counter (the BIG build, standalone)

The smart camera also counts people crossing a line, and reports only counts and events over
Ethernet, never pictures. It's the first feature of the product plan: a privacy-first occupancy
sensor. Same bitstream and firmware as above (`fw/counter.h`, `fw/people.h`).

| | |
|---|---|
| BTNU | step the counting line: none, vertical through the middle, horizontal through the middle |
| BTND | zero the in/out totals |
| SW2 up | 7-seg: people in (digits 7-4) and out (digits 3-0), decimal |
| VGA | the counting line in cyan (vertical or horizontal lines only; any line still counts) |

```sh
python host/counter_listen.py listen                       # every report, readable
python host/counter_listen.py listen --log counts.jsonl --mqtt localhost --ha   # + MQTT, Home Assistant
python host/counter_listen.py line 80 0 80 119             # the counting line, A -> B in frame pixels
python host/counter_listen.py status | reset | period 1000 | here
```

Give the PC's adapter 192.168.7.1, as for `detect_cam.py --eth`. `--mqtt` needs `paho-mqtt`;
with `--ha` the occupancy, in, out, people-in-view and uptime sensors appear in Home Assistant
by MQTT discovery.

### How it counts

Every frame's boxes (`fw/boxes.h`, from any source: camera, Ethernet or UART) go to a small
tracker: each box centre is matched to the nearest live track, closest pair first, within 24
pixels; a track unmatched for more than 4 frames is dropped, and a leftover box starts a new
track. A track whose centre goes from one side of the line to the other is one crossing. A dead
band of 6 pixels either side of the line stops a person standing on it from counting over and
over, and moving the line never counts anyone. A line drawn top to bottom counts left-to-right
walkers as "in"; drawn left to right, bottom-to-top walkers. Swap the end points to flip it.
Occupancy is in minus out, never below 0.

### What it reports

One JSON object per UDP datagram, from the board's port 5006 to the report host (192.168.7.1:5006
until a `CH` command moves it, back to that at reset). The board learns the report host's MAC from
any ARP or IPv4 packet it sends; until then it sends an ARP request (at most one a second, only
when there's a report to send) and the report itself to the broadcast MAC with the report host's
IP, so nothing is held back.

```json
{"v":1,"dev":"jfcam-5501","t":"cross","seq":41,"frame":1207,"id":19,"dir":"in","in":12,"out":9,"occ":3}
{"v":1,"dev":"jfcam-5501","t":"status","seq":42,"up":3600,"frames":52011,"fps_x10":144,"people":2,"tracks":2,"in":12,"out":9,"occ":3,"src":"cam","line":[80,0,80,119],"zone":0,"alarm":false,"selftest":true}
```

`status` goes out every 5 s (`CP` changes it) and answers every command. A reply goes to whoever
sent the command, tagged `"re":"CL"` (the command), and doesn't advance `seq`, so a gap in a report
host's `seq` means lost reports. `fps_x10` is the frames of the last 10 s. Uptime and the period
assume a 100 MHz clock: for `-clk_mhz 50`, rebuild the firmware with `make -C fw clean all CLK_MHZ=50`.

| command (UDP to port 5006) | |
|---|---|
| `CQ` | status now |
| `CL` ax ay bx by | the counting line (4 bytes, frame pixels 160x120); A == B turns it off |
| `CR` | zero the totals |
| `CH` port (u16 LE) | the sender becomes the report host, at port (0: the sender's own) |
| `CP` ms (u32 LE) | status period, 0 = off, at most an hour |

A bad command gets `{"t":"error","code":1}` (unknown) or `2` (too short). There's no
authentication: anything on the LAN can send these. The MQTT side is a bridge on the PC
(`counter_listen.py`) because a TCP stack doesn't fit in the core's 16 KB. Only `listen` binds
the report port, so commands from the same PC don't take reports away from a running bridge.
The VGA overlay now draws up to 6 people's boxes (rect 6 is the line, 7 the zone); counting uses
all 8 that the decode keeps.

### Verification

- `python3 fw/test_counter.py`: `fw/counter.h` compiled for the PC against the reference model
  `host/people_counter.py`, track for track after every frame, on 18 scenes with a known answer
  (both directions across vertical, horizontal and diagonal lines, standing and wobbling on the
  line, missed detections, a lost track, two people crossing at once, turning back, moving the
  line, id wrap, more boxes than the limit, resets) and 3000 random scenes with noise, dropouts,
  false detections and random lines
- `python3 scripts/sys_test.py detect -k count` (after `make sim PROG=detect`): the real firmware
  in the SoC model. The golden frame's two people are rolled across the frame 10 px per frame, over
  Ethernet; the crossings the board reports must equal the model's run on the integer model's
  boxes, message for message, both ways. Also the broadcast MAC and one ARP request before the PC
  is known, the ARP reply learned (`sim/tb_soc.cpp` only delivers UDP addressed to the PC's MAC),
  every command and error reply, the report host moving (frame headers, IP checksum, ports
  checked), periodic status, BTNU/BTND, the SW2 display
- `python3 host/test_counter_listen.py`: the command encodings, a fake board, the MQTT topics and
  Home Assistant discovery, the CLI

Not measured yet: counting accuracy on real people in front of a real camera.
