# 20. A search-and-rescue payload for a drone

The detector SoC finds people in a picture. Put it under a drone and it could find a lost
hiker, but only if it can answer three more questions: **where** on the ground the person is,
**whether** it is really a person (a warm rock and a backpack both look like something), and
**how to tell someone** who can act on it. This guide walks through the pieces that answer
them, in the order the data flows:

```
 FLIR Lepton 3.5 --VoSPI--> lepton_vospi --> thermal_stats --> tile table  (rtl/sar_io.sv)
 OV7670 colour  ---------> person detector (the accelerator) --> boxes
 flight controller --MAVLink--> position, heading, armed?                  (fw/mavlink.h)
                                     |
                fw/sarcore.h: fuse boxes and heat, geotag (fw/geo.h), merge sightings
                                     |
       STATUSTEXT "SAR W3 37.4219983 -122.0840000 87%" --> ground station / ATAK (sar/gcs.py)
       COMMAND_LONG from the ground --> drop a pouch (drop_guard), strobe, siren (beacon)
```

The research behind the feature list, the parts and the rules are in the project's report
(market research, feature report, parts report). This guide is about how it works. The
person detector here runs the drone's own weights, trained on pictures taken from drones:
[guide 21](21-aerial-person-detector.md).

## 1. Seeing heat: the Lepton's VoSPI stream

A thermal camera sees temperature, not light, so a person at 33 °C stands out on 10 °C grass
at night, through light leaves, and at distances where the colour camera sees a few pixels.
The FLIR Lepton 3.5 gives 160 × 120 pixels, each a temperature in **TLinear** units:
hundredths of a kelvin (`29815` is 25.00 °C).

It sends pictures over SPI in a format called **VoSPI** (video over SPI):

- a **packet** is 164 bytes: a 2-byte ID (the packet number, 0..59), a 2-byte CRC, then 80
  pixels of 2 bytes, so one packet is half a picture row;
- 60 packets make a **segment** (a quarter of the picture), and packet 20's ID carries the
  segment number 1..4 in its top bits (`TTT`);
- packets whose ID reads `xFxx` are **discard packets** (the camera has nothing ready); skip them;
- the camera makes 27 pictures a second but, for export rules, only every third one is new;
  the others come as segments numbered **0**, which the receiver ignores;
- if the host falls behind, it **resyncs**: hold chip select high for at least 185 ms, and
  the camera starts over at a segment boundary.

`rtl/lepton_vospi.sv` is that receiver: it clocks bytes in, checks each packet's CRC
(CRC-16-CCITT with the ID's top nibble and the CRC field zeroed), checks packets come in
order, and on any error drops the segment and resyncs. Formal proofs (`make -C formal vospi`)
show it never reports pixels outside a segment, never starts and drops a segment in the same
cycle (this found a real bug), and always holds CS high long enough when it resyncs.

## 2. Summarising a frame in hardware: tiles

The CPU can't look at 19,200 pixels 8.7 times a second and still run everything else, so
`rtl/thermal_stats.sv` does the looking as the pixels stream past. It cuts the picture into
an 8 × 8 grid of 20 × 15-pixel **tiles** and keeps, per tile:

- the hottest pixel's value and where it is in the tile;
- how many pixels fall in the **body band** (27–40 °C by default, `TH_BAND`);
- how many pixels are above the **fire threshold** (100 °C, `TH_FIRE`).

A segment is two tile rows, so the 16 tiles of a segment are added up while it arrives and
copied into the table when its last packet passes the CRC. When segment 4 lands, the frame is
**published**: a sequence number goes up and a 4-bit mask says which segments in the table are
from this frame. The firmware only uses a frame with mask `F`, and reads the sequence number
again after copying the table, in case the next frame landed meanwhile.

## 3. Where is it? Pixel to latitude and longitude

The flight controller sends `GLOBAL_POSITION_INT` several times a second: latitude and
longitude (1e-7 degrees), height above the take-off point (mm), and heading (0.01 degree).
With the camera's tilt and field of view that is enough to put a pixel on the ground, if the
ground is flat:

1. Turn the pixel into a direction in the camera: `x = (u - 160)/160 · tan(hfov/2)` to the
   right and `y = (v - 120)/160 · tan(hfov/2)` down (the same scale both ways, since pixels
   are square).
2. Tilt it down by the camera's pitch: forward `f = cos p - y sin p`, down `d = sin p + y cos p`.
   If `d ≤ 0` the ray never meets the ground (above the horizon). If the point is more than 10
   heights away, give up too: a tiny angle error there is a huge ground error.
3. Scale by the height: the point is `h·f/d` ahead and `h·x/d` to the right.
4. Turn by the heading into north and east metres, then into degrees: one metre north is
   `1/0.0111319` of 1e-7 degrees everywhere; one metre east is that divided by `cos(latitude)`.

`fw/geo.h` does all of this in integers: a 91-entry sine table in Q14 (1.0 = 16384) with
linear steps between whole degrees, and 64-bit products where the numbers get big (the RV32I
core has no multiplier, so each costs a library call, which is fine a few times per find).
`sar/geo.py` has the same steps in Python with C's rounding (`geo_int`), and in floating
point on a sphere (`geo_float`). `python3 fw/test_sar.py` checks 30,000 random cases: the C is
bit-exact against `geo_int`, and within 0.25 m + 0.1 % of range of the floating-point answer.
That is far smaller than what the real world adds: GPS (2–3 m), the drone tilting in wind,
and hills. Published work puts oblique-camera geolocation at 11–30 m with a terrain model, so
treat a find as "search this circle", not "dig here".

## 4. Is it really a person? Fusing two cameras

Each kind of evidence fails differently. The colour detector fires on person-shaped things
(and misses people in shade or under trees). The thermal camera finds anything warm (a deer, a
car engine, a sunny rock). Together:

| kind | evidence | confirmed after |
|---|---|---|
| `W` warm person | colour boxes and body heat at the same place on the map (within 3 m) | 12 points: a colour box on a warm spot 6, a warm spot alone 3 |
| `P` person | colour boxes alone (no thermal frame, or it can't tell) | 3 sightings (4 points each); 6 on cool ground where the thermal camera saw nothing (2 each) |
| `T` heat only | body-band pixels, no colour box there; **only at night or with no colour camera** | 4 sightings (3 points each) |
| `F` fire | any pixel over the fire threshold | 2 sightings |
| `V` voice | a shout heard by the mic ring, placed where its beam meets the ground ([guide 23](23-voice-detector.md)) | 3 sightings, 250 ms apart, within 30 m |

How the two cameras are lined up (on the map, with each frame's own position), why heat alone
never alerts by day (it is an `H` candidate, a quiet notice for the map), the thermal camera's boresight, and a simulated comparison of each camera
alone against both: [guide 27](27-thermal-colour-fusion.md).

A tile with more than 60 body-band pixels is a roof or a car, not a person seen from 20–60 m
up. A **sighting** counts once per camera frame, however many boxes land on it. Sightings
within 10 m (20 m for fire) are the same **find**; its position is a running average, so it
settles as the drone flies over. Only when a find is confirmed does an alert go out, once.
The table holds 16 finds; when full, the one seen longest ago that never alerted makes room.

## 5. Telling someone: MAVLink

The payload doesn't need its own radio. It plugs into the flight controller's second serial
port and speaks **MAVLink 2**, the protocol PX4 and ArduPilot use with ground stations, so
whatever link the drone already has carries the alerts. A MAVLink 2 frame is:

```
FD len incompat compat seq sysid compid msgid(3) payload(len) crc(2) [signature(13)]
```

The CRC is CRC-16/X.25 over everything after `FD`, plus one extra byte per message type
(`CRC_EXTRA`, e.g. 104 for GLOBAL_POSITION_INT) so two programs with different ideas of a
message's layout can't accept each other's frames. Trailing zero bytes of the payload are
left off, and the receiver puts them back. `fw/mavlink.h` parses only what we need
(HEARTBEAT, GLOBAL_POSITION_INT, COMMAND_LONG) and sends HEARTBEAT (as a camera, component
100), COMMAND_ACK and STATUSTEXT. QGroundControl and Mission Planner show STATUSTEXT and read
severity-critical ones out loud, so the pilot hears "SAR W3 ..." with no new software at all.

`sar/gcs.py` is the extra ground software for a search team: it collects the alerts from one
or more drones, merges finds that are the same place, keeps a coverage map of where the
cameras have looked, and writes GeoJSON, KML (Google Earth) and Cursor-on-Target, the XML that
ATAK phones (which many SAR and fire teams carry) put on their maps.

## 6. Dropping something safely

Once you find someone you may want to drop a radio, water or a foil blanket. A drop is the one
feature that can hurt someone, so it is built in layers:

1. A **physical safety switch** (SW14 on the bench). Without it, `rtl/drop_guard.sv` refuses
   to arm, and turning it off closes an open hook.
2. Two **magic numbers**: arming writes `0xA5A55A5A`, releasing writes `0xF1BED20B`, and both
   must be whole 32-bit writes. A stray write from a firmware bug won't match.
3. **Timers in hardware**: arming lasts 10 s; the hook opens for 1.5 s, then closes and the
   guard disarms. Each drop needs a fresh arm.
4. **Firmware checks** before arming and before releasing: the drone is armed (its
   HEARTBEAT says so), the position is under 1.5 s old, and the height is 2–30 m.

`make -C formal drop` proves the hardware part: the hook can't open without arm-then-fire
with the switch on, can't stay open past its time, and the servo pulse is always one of the
two fixed widths.

## 7. Planning the search

`sar/plan.py` makes flight plans from the cameras' footprint: at 40 m the colour camera sees a
strip 37 m wide, so strips 37 m apart leave no gaps. It does the three patterns search manuals
teach (parallel strips for an area, an expanding square around a last-known point, a sector
search for a quick first look) and estimates the chance of detection with `POD = 1 - exp(-W·L/A)`
(sweep width × track length / area). It writes QGroundControl `.plan` and Mission Planner
waypoint files.

## 8. Try it

```sh
python3 fw/test_sar.py            # geo, MAVLink and fusion logic, compiled for the PC
python3 -m pytest sar/tests        # Lepton model, planner, ground station
make -C dv sar                     # the payload slot: thermal frames, errors, UART, drop, beacon
make -C dv sar_soc                 # fw/sar.c on the SoC with a model Lepton and flight controller
make -C formal drop vospi          # the drop interlock and the VoSPI receiver, proven
python3 -m sar.plan parallel --lat 37.42 --lon -122.08 --width 400 --length 600 -o leg.plan
```

## Words

| word | meaning |
|---|---|
| **VoSPI** | the Lepton's picture-over-SPI format: packets, segments, discard packets |
| **TLinear** | Lepton pixel values in hundredths of a kelvin |
| **tile** | here: a 20 × 15 piece of the thermal picture, summarised in hardware |
| **geotag** | turn a pixel into latitude and longitude |
| **MAVLink** | the message protocol between drones, autopilots and ground stations |
| **find** | sightings of the same thing, merged; alerted once confirmed |
| **POD** | probability of detection: the chance a search would have seen someone there |
| **CoT** | Cursor-on-Target, the XML that TAK apps share map points with |
