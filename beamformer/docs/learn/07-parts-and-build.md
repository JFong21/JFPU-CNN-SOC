# 7. Parts, wiring and bring-up

## Parts list

| qty | part | notes | approx. cost |
|---|---|---|---|
| 8 | Adafruit PDM MEMS Microphone Breakout, product [3492](https://www.adafruit.com/product/3492) (ST MP34DT01-M) | 1.8-3.3 V, 1-3.25 MHz clock, 14 x 12.8 mm, pins 3V/GND/SEL/CLK/DAT | ~$5 each |
| 1 | perfboard strip, 0.1" pitch, at least 20 x 5 cm | mics on 1" (10-hole) centres | $3 |
| 1 | 2x6 right-angle male header, 0.1" | plugs into Pmod JA | $1 |
| 1 | 12-wire ribbon or jumper wires, ~15 cm | Pmod to the array | $2 |
| 2 | 33 ohm resistors (optional) | series on each clock line, tames ringing | - |
| 1 | Ethernet cable | board to PC | - |
| - | Nexys A7-100T, a PC with a wired Ethernet port | you have these | - |

About **$45** in total. Any PDM MEMS mic with an L/R select pin works (e.g. Knowles SPH0641,
or Adafruit's JST version, product 4346) as long as it takes a 3.125 MHz clock.

## Wiring (Pmod JA)

| JA pin | FPGA pin | signal | goes to |
|---|---|---|---|
| 1 | C17 | PDM_CLK0 | CLK of mics 0, 1, 2, 3 |
| 2 | D18 | PDM_DAT[0] | DAT of mics 0 and 1 |
| 3 | E18 | PDM_DAT[1] | DAT of mics 2 and 3 |
| 7 | D17 | PDM_CLK1 | CLK of mics 4, 5, 6, 7 |
| 8 | E17 | PDM_DAT[2] | DAT of mics 4 and 5 |
| 9 | F18 | PDM_DAT[3] | DAT of mics 6 and 7 |
| 5, 11 | | GND | GND of every mic |
| 6, 12 | | 3.3 V | 3V of every mic |

**SEL (L/R)**: within each pair, one mic drives the shared data line while the clock is high
and the other while it is low; the SEL pin picks which. The design expects the **even** mic
(0, 2, 4, 6) during the **high** phase. Strap even mics' SEL one way and odd mics' the other.
Datasheets word this differently, so check it with the pair test below (step 3) rather than trusting
a guess: if a pair is swapped, its two mics trade places and the directions come out wrong.

**Geometry**: a straight line, **25.4 mm (1 inch) between mic ports** (the sound hole),
mic 0 on the left as you face the board, ports all facing the same way, toward the room.
Keep the strip away from the board's edge so it doesn't reflect sound into the mics.

## Build the bitstream

```
cd beamformer
vivado -mode batch -source scripts/build.tcl         (or: make bit)
```

Outputs `build/nexys_a7_bf.bit`, `build/timing_summary.txt`, `build/utilization.rpt`.

## First power-on checklist

1. **No mics yet.** Program the board. The 7-segment should show `P 00` and `----`
   (with SW4..0 at, say, 5): no sound, quiet. The pull-downs keep the empty lines at 0, so the
   CIC sees a steady -1 that the DC blocker removes.
2. **Ethernet.** Cable to the PC, give the PC's port 192.168.1.10/24, run
   `python3 host/bf_listen.py`. Packets should arrive at ~191/s with `lost 0`.
3. **Pair check (SW14).** Plug in mics 0 and 1. Turn SW14 on and set SW10..8 to 0: the
   packets now carry mic channel 0 alone (`bf_listen.py` shows `audio: raw mic 0`). Record
   `--wav ch0.wav` while scratching mic 0's port with a fingernail, then mic 1's. Channel 0
   must be loud for mic 0 and quiet for mic 1; set SW10..8 to 1 and the reverse must hold.
   If it's the other way round, the two SEL straps are swapped: flip both. Repeat for each
   pair (channels 2/3, 4/5, 6/7). (Test with both mics of a pair in place: with one mic alone,
   the idle half of the shared line can keep the last bit and look like a copy.)
4. **All mics.** Snap your fingers in front (0 deg), then off each end: the LED should follow,
   and the display should read near 0, -90, +90.
5. **Threshold.** In a quiet room read the `P` number, set SW4..0 two or three above it.

## Troubleshooting

| symptom | likely cause |
|---|---|
| angles mirrored (left reads +) | array mounted with mic 0 on the right: flip it, or read the sign backward |
| one direction always wins | a dead or unplugged mic, or one pair's SEL swapped |
| `P` jumps around in silence | clock ringing: add the 33 ohm series resistors, shorten wires |
| no packets | PC port has no address (link down), or firewall blocking UDP 5006 |
