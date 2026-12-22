# 27. Fusing the thermal and colour cameras

The search drone (guide 20) carries two cameras: a FLIR Lepton 3.5 (thermal, 160x120, 57
degrees across, a frame every 115 ms) and an OV7670 (colour, run through the person detector of
guide 21, 50 degrees across, a frame every 130 ms, or a window of it every 250 ms at the default
2x zoom). Each is weak on its own:

- the **colour detector** finds a person in only 15-44% of frames at 40 m (guide 21), and about
  half its boxes are rocks and heaps of clothes;
- the **thermal camera** sees people well on cool ground, but a sun-warmed rock, a dog or a car
  bonnet is just as body-warm, stays in view for dozens of frames, and so passes any "seen N
  times" rule. In the simulation below, thermal alone raises about 70 false alarms per km of
  search on a cool, sunny day.

Fusing them means each reported person can draw on both: a colour box with body heat under it
is strong evidence, and either camera can veto the other's typical mistakes. The firmware has
always labelled a colour find 'W' when its centre's thermal tile was warm, but that label
changed nothing, and in the simulation below it fired for only 1 to 10 of the 67-83 people
each scenario's old fusion found. This guide is
about the rewrite in `fw/sarcore.h`.

**Nothing here has flown.** The firmware runs on the SoC in simulation (`make -C dv sar_soc`),
and the numbers below come from `sar/fusion_eval.py`, which feeds the real firmware logic
simulated camera inputs. What is real and what is a model is spelled out under "How it was
measured".

## The hard part: lining the cameras up

The two cameras are bolted side by side and point straight down, so the simple idea is "scale
the colour pixel by the ratio of the fields of view and look at the same place in the thermal
picture". That breaks three ways:

| what | how big at 40 m, 5-10 m/s |
|---|---|
| **time**: the two never take a picture at the same moment; the thermal tiles used were up to 600 ms old | 3-6 m of flight |
| **tiles**: thermal statistics come per 20x15-pixel tile (`rtl/thermal_stats.sv`); a box's centre picks one tile, the person's heat is often in the neighbour | a tile is 5.4 x 4.1 m |
| **aim**: no two mounts are exactly parallel; 1 degree is 0.7 m on the ground | 0.7 m per degree |
| **zoom**: at 2x zoom a sweep of 4 windows takes 1 s; the old code kept "tiles covered by colour boxes" for a whole sweep | up to 10 m |

The fix is to line them up **on the map, not in the picture**. Every frame is geotagged with the
position the drone had *for that frame* (`fw/geo.h`), so the drone's motion between the two
frames cancels:

- each thermal frame's **warm spots** (tiles with 2..60 body-band pixels; the spot is the
  hottest pixel if it is body-warm, else the tile centre) are put on the map with the drone's
  position when that frame landed, and kept for 600 ms in a ring of 24;
- each colour box goes on the map with the position the drone had when the frame arrived
  (`fw/sar.c` copies it before the detector runs, because positions keep arriving during the
  ~15 ms of inference);
- a box and a spot **within 3 m** are the same person (`sar_th_vote`).

To ask "did the thermal camera look at this place and see nothing?" the firmware needs the
other direction too: `geo_unproject` (new in `fw/geo.h`) turns a ground point back into a pixel
of the last thermal frame. The ray through pixel (xn, yn) of a camera tilted p below the horizon
is (cos p - yn sin p, xn, sin p + yn cos p) in forward/right/down; for a ground point at forward
F, right R and depth h below the camera, dotting with the optical axis (cos p, 0, sin p) gives

```
xn = R / (F cos p + h sin p)        yn = (h cos p - F sin p) / (F cos p + h sin p)
```

all in integers (the firmware has no floating point). `fw/test_sar.py` checks it inverts
`geo_project` to within 2 half pixels on 3,000 random poses, tilts and headings.

**Boresight.** A misaimed thermal camera is the one error the map can't cancel. The 3 m gate
takes about 4 degrees at 40 m; at 5 degrees the simulated day-time recall falls from 49-54% to
8%. So the firmware measures it itself: every colour box with a warm spot of the last thermal
frame within 10 m adds that pair's offset in thermal pixels to a running sum (`sar_cal_get`).
Fly a few legs, ask for the result (MAVLink `31014` with param3 = 1, the answer is a STATUSTEXT
`SAR cal n 23 du -1 dv 26`), and set it (`31014` with param1 = du, param2 = dv). Pairs of a
person with a nearby rock add noise, so it wants a few real pairs: in the simulation one leg's 4
pairs measured 27 half pixels for a true 26, and the setting brought recall back to 46%.

## Evidence in points

Every sighting adds points to its find (a find is everything within 10 m, guide 20); one per
frame per find counts, the strongest of the frame:

| sighting | points |
|---|---|
| colour box with a warm spot within 3 m ('W') | 6 |
| colour box, thermal can't tell (no recent frame, too high, ground as warm as a body) | 4 |
| colour box on cool, empty ground ('C') | 2 |
| warm spot alone (a thermal frame) | 3 |

and a person find alerts at 12: two colour boxes on body heat; three colour boxes the thermal
camera can't judge (exactly the old "3 sightings"); four thermal frames at night (the old rule);
six colour boxes where the thermal camera looked at cool ground and saw nothing.

**By day, heat alone never alerts.** Thermal points only count towards an alert once a colour
box has landed on one of the find's warm spots. One colour box on a body-warm spot, plus the
thermal camera seeing it for a few frames, is enough: the colour detector only has to fire
once, not three times. "Day" is measured: `fw/sar.c` takes the mean of 1,024 green samples of
every colour frame (dark below 10 of 127, light again above 16), and no colour frame for 2 s
counts as dark. MAVLink `31012` param5 can pin it: 1 auto, 2 day, 3 night.

**But heat alone is never thrown away either.** A person under a light canopy, in camouflage,
or searched for at dusk (the picture still bright enough to count as day, the detector already
blind) is warm and invisible to the colour camera. So a heat-only find that gathers the points
an alert would need is reported once as an **`H` candidate**: a STATUSTEXT at severity notice,
which the ground station maps as its own layer but doesn't read out. If a colour box lands on
it later it becomes a `W` alert. Heat-only finds are the first pushed out of the 16-entry table
when it is full, so a field of warm rocks can't push out the colour camera's unconfirmed finds;
and by day a thermal frame with no vote (below) makes no heat-only sightings at all. The
candidate layer is noisy (in the simulation about 80 per km elsewhere than a person, the same
rocks thermal alone alarms on), so it is for checking an area, not for watching live.

**When thermal has no vote.** A tile with more than 40 body-band pixels isn't "cool ground"; a
frame with more than 8 warm spots (a hot day, the ground itself in the body band in patches)
neither matches nor clears anything; above 50 m a person is too few Lepton pixels to count their
absence. On a hot day leave the body band at its default (27-40 C): people are cooler than the
ground then and the thermal camera simply stops voting.

## How it was measured

`python3 -m sar.fusion_eval` (3.5 minutes on 4 cores) flies 30 simulated 300 m legs per
scenario, four people each, and runs the firmware's own `fw/sarcore.h` (compiled for the PC)
four ways on the same frames: colour only, thermal only, the old fusion (`fw/` at commit
65736ab, pulled from git), and the new one. A person is found if an alert lands within 5 m;
any other alert is a false alarm.

What is **real**: the firmware logic, bit for bit; the colour detector's per-frame recall by
person size, measured on real aerial photos (VisDrone test-dev through the int8 weights and the
firmware's decode, guide 21: 15% at 4.3 px, 28% at 6 px, 44% at 8.6 px); the thermal tile
statistics (`sar/lepton.py`, which `make -C dv sar` checks against the RTL); the cameras'
geometry and frame rates.

What is a **model**: everything about the ground. People are rectangles (0.45 x 0.3 m standing,
1.7 x 0.5 m lying) whose clothing shows 40-70% of the body's heat above the air, with a warmer
head; animals, sun-warmed rocks and look-alike clutter are scattered at made-up densities; the
thermal frame is that 5 cm temperature map averaged over each Lepton pixel, blurred and noised.
The colour detector is not run on pictures at all: it fires on a person with the measured
probability and on clutter with an assumed one, tuned so a third to a half of its boxes are
real (zoom_eval measured about half). The alignment errors (thermal frame 0.10 s old, colour
0.15 s, a 2 or 5 degree misaim) are assumptions too.

So the table says what the logic does with these inputs. With 120 people per scenario a recall
is good to about +-9 points.

| scenario | colour | thermal | old fusion | **new fusion** | + `H` candidates |
|---|---|---|---|---|---|
| cool day, 40 m, 5 m/s | 38%, 3.0/km | 60%, 70/km | 62%, 71/km | **68%, 6.8/km** | +15 people, 83/km |
| cool day, 30 m | 35%, 2.0/km | 68%, 72/km | 69%, 73/km | **76%, 5.0/km** | +14, 72/km |
| cool day, 40 m, 2.5x the clutter | 40%, 7.6/km | 57%, 72/km | 60%, 72/km | **68%, 9.4/km** | +22, 87/km |
| cool day, 40 m, 10 m/s, 2 degree misaim | 6%, 0.4/km | 57%, 63/km | 59%, 66/km | **49%, 3.9/km** | +37, 83/km |
| same legs, no alignment error | 6%, 0.1/km | 63%, 57/km | 62%, 57/km | **54%, 2.8/km** | +40, 82/km |
| same legs, 5 degree misaim | 6%, 0.4/km | 54%, 61/km | 56%, 63/km | **8%, 1.4/km** | +74, 86/km |
| 5 degree misaim, boresight measured and set | 6%, 0.4/km | 54%, 61/km | 56%, 63/km | **46%, 5.2/km** | +31, 83/km |
| cool day, 40 m, a third of people hidden from colour (canopy) | 21%, 3.2/km | 61%, 74/km | 63%, 75/km | **54%, 5.1/km** | +29, 86/km |
| dusk: bright enough to count as day, detector finds no one | 1%, 3.6/km | 55%, 73/km | 56%, 74/km | **2%, 4.9/km** | +88, 89/km |
| night, 40 m | 0% | 98%, 7.1/km | 98%, 7.1/km | **98%, 7.1/km** | |
| hot day (ground 33 C), 40 m | 38%, 4.0/km | 0% | 38%, 4.0/km | **38%, 4.0/km** | |

(people found, false alarms per km of search leg; the last column: people only an `H`
candidate found, and candidates farther than 5 m from everyone, per km. "+15" of 120 is 13
points of recall.)

Reading it:

- **By day the fused firmware finds as many people as thermal alone (a few more), with a tenth
  of the false alarms**, and nearly twice as many as colour alone, as long as the colour camera
  can see the people (the canopy and dusk rows are where it can't). The old fusion was thermal alone in
  practice: 60-71 of its finds were heat-only, and it labelled only 1-10 people 'W'.
- **It costs more false alarms than colour alone** (5-9 vs 2-8 per km): a warm rock the detector
  also mistakes for a person, or a deer it boxes, is exactly what both cameras agree on.
- **Fast flight hurts colour most**: at 10 m/s a person is in view for 3 colour windows, and
  three detections at 28% each rarely happen. The fused rule needs one, and the thermal camera
  supplies the rest, so it keeps 49-54% where colour gets 6%. Thermal alone finds more (57%)
  but at 60 false alarms per km, which would bury the operator.
- **Alignment matters, and is fixable**: 2 degrees and the frame ages cost a few points; 5
  degrees breaks the day-time fusion (worse than either camera alone), and the self-measured
  boresight brings it back.
- **At night and on a hot day it changes nothing**, by design: one camera has nothing to say.

## What it can't do

- **Someone the thermal camera can't see by day is a colour-only find**, needing three boxes
  (or six on cool ground, where the thermal camera's silence counts against them). A person
  under a space blanket (it reflects heat) or a body that has cooled is one of those.
- **Heat-only finds by day are candidates, not alerts.** When the colour camera can't see a
  person (canopy, camouflage, dusk) the spoken alerts miss them: a third hidden costs 9-14
  points of recall against thermal alone, and at dusk the alerts find almost no one. The `H`
  layer has them (in the dusk legs it holds 91 of 120 people), but among ~85 rocks per km.
  Pinning night mode (`31012` param5 = 3) turns heat-only finds back into spoken alerts.
- **The 16-entry find table limits thermal by day.** With this many warm objects, unconfirmed
  heat-only finds push each other out before their fourth sighting: thermal alone with 64
  entries finds 68-75% instead of 55-60% (and raises more false alarms).
- **Cross-track misaim and rotation** are corrected as a pixel shift, fine for small angles.
- The brightness threshold for day and night is a guess until a real OV7670 is flown at dusk.

## Where it is

| file | what |
|---|---|
| `fw/sarcore.h` | `sar_th_vote` (match on the map, the cool-ground check, the boresight pairs), `sar_hit` (points, the day rule), `sar_th_frame` (spots, the no-vote rules) |
| `fw/geo.h` | `geo_unproject`, `geo_pose_copy` |
| `fw/sar.c` | the position snapshot per colour frame, `light_update`, commands `31012` param5 and `31014`, `H` candidates sent as notices |
| `fw/test_sar.py` | `test_fusion`: unproject, the matching across 4 m of flight, every vote, the day rule and `H` candidates, table eviction, boresight |
| `sar/gcs.py` | parses `H` (and `V`) finds; `H` merges with people and is raised to `W` |
| `sar/fusion_eval.py` | the simulation above; `sar/tests/test_fusion_eval.py` checks its geometry against `sar/geo.py` |
| `dv/tests/test_sar_soc.py` | `test_bench_detect`: on the SoC, a daylight frame keeps the thermal scene's warm person from being an alert by heat alone: one `H` notice |

```sh
python3 fw/test_sar.py                        # the firmware logic on the PC (~1 min)
python3 -m pytest sar/tests                   # incl. a 4-leg fused-vs-each-camera check
python3 -m sar.fusion_eval --trials 30        # the table (~3.5 min); --only cool_40 night_40
make -C dv sar_soc                            # the firmware on the SoC (~45 min)
```
