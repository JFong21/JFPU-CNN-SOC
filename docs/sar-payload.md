# Search-and-rescue drone payload

The same bitstream also has a payload slot for a drone (`rtl/sar_io.sv`, bus slot 9): a FLIR
Lepton 3.5 thermal camera read straight from its SPI stream, a serial port for the flight
controller (MAVLink 2, 115200 baud), a release servo behind a hardware arm/fire interlock, and
strobe and siren outputs. `fw/sar.c` fuses the colour detector with body heat, works out each
find's latitude and longitude from the drone's position, and sends alerts the pilot's ground
station reads aloud: `SAR W3 37.4219983 -122.0840000 87%`. Pins are on the JXADC Pmod
(`constraints/nexys_a7_sar.xdc`); SW14 is the drop safety switch.

The drone has its own detector weights, fine-tuned on drone photos (VisDrone): `mem/det_aerial/`,
`fw/det_aerial_params.h`, `fw/det_aerial_boxes.h`. Same layers and memory layout as the ground
detector, so only the bitstream's memory files differ:

```sh
vivado -mode batch -source scripts/build.tcl -tclargs -prog sar -top nexys_a7_det_top -mem mem/det_aerial -effort ExtraPostPlacementOpt
python3 ml/aerial_eval.py --cache J:/cnn_soc/aerial_cache   # ground vs aerial weights from the air
```

How they were trained and how much they help (held-out VisDrone test-dev: AP50 for people 6+ px
tall 0.047 to 0.109; at the same confidence about twice the people found with fewer false
alarms): `docs/learn/21-aerial-person-detector.md`.
VisDrone is CC BY-NC-SA 3.0, so the drone's weights are for non-commercial use.

The colour camera also zooms: by default the OV7670 runs in VGA mode and the firmware steps a
320x240 window over the view in serpentine order (2x the pixels per person, 4 windows per sweep);
MAVLink command 31012 param4 picks 1, 2 or 4. Boxes are mapped back to the whole view before
geotagging. At 40 m this takes the lone people found from 15% (no zoom) to 44% (2x) or 63% (4x),
but each sweep takes longer, so the planner caps the speed (`python3 sar/plan.py ... --zoom 2`).
Measured with `python3 ml/zoom_eval.py --visdrone J:/cnn_soc/visdrone`; details in guide 21, section 21.8.

| | |
|---|---|
| LEDs | 0 position fresh, 1 drone armed, 2 thermal frames arriving, 3 colour camera, 4 release armed, 5 safety switch on, 15 self-test passed |
| 7-seg | digits 7-4 thermal frames, 3-0 alerts sent |
| SW13 | bench mode: the frame RAM's picture goes through the detector once a second |

```sh
python3 fw/test_sar.py         # geotag (bit-exact vs sar/geo.py), MAVLink (vs pymavlink), fusion
python3 -m pytest sar/tests    # Lepton model, search planner, ground station
python3 fw/test_boxes.py --set aerial   # the drone's box tables, bit-exact vs decode_int
make -C dv sar                 # the payload slot: Lepton frames and errors, UART, drop, beacon
make -C dv sar_soc             # fw/sar.c on the SoC: thermal finds, commands, the drop, zoom scan with a model OV7670
make -C formal drop vospi      # the drop interlock and the Lepton receiver, proven
```

Parts, prices, the airframe comparison and the rules for flying it are in the project report;
the ground tools are in `sar/README.md`. Not built on hardware yet.
