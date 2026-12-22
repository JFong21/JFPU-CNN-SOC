# sar/: the search-and-rescue drone payload, ground side and models

The payload itself is on the detector SoC: `rtl/sar_io.sv` (thermal camera receiver and tile
statistics, the flight controller's serial port, the drop interlock, strobe and siren) and
`fw/sar.c` (fusion, geotagging, MAVLink). This folder has what runs on a PC.

| file | what |
|---|---|
| `lepton.py` | FLIR Lepton 3.5 VoSPI model: packets, CRC, segments, discard packets, synthetic thermal scenes, the tile table the RTL must produce |
| `geo.py` | pixel -> latitude/longitude: `geo_int` is `fw/geo.h` step for step, `geo_float` the same geometry in floating point |
| `mavlink_lite.py` | the few MAVLink 2 messages the payload uses: encode, parse, CRC_EXTRA |
| `plan.py` | search patterns sized from the cameras (parallel, expanding square, sector), POD, QGroundControl `.plan` and Mission Planner waypoint files |
| `fusion_eval.py` | simulated search legs that run the firmware's fusion (`fw/sarcore.h`) against each camera alone and the old fusion: people found, false alarms per km (models, not camera recordings; guide 27) |
| `gcs.py` | ground station: collects `SAR ...` alerts from one or more drones, merges them, coverage map, GeoJSON / KML / Cursor-on-Target (ATAK), sends payload commands |
| `tests/` | `python3 -m pytest sar/tests` |

```sh
# plan a 400 x 600 m search at 40 m, strips along 30 degrees
python3 -m sar.plan parallel --lat 37.42 --lon -122.08 --width 400 --length 600 --heading 30 -o leg.plan

# listen to QGroundControl's MAVLink forwarding (Application Settings > MAVLink > forwarding to
# 127.0.0.1:14551), write a map file every 5 s and put finds on the team's ATAK phones
python3 -m sar.gcs listen --udp 14551 --geojson finds.geojson --kml finds.kml --cot \
        --area 37.42 -122.08 400 600

# arm the release, drop, strobe and siren on, off (to the drone through a MAVLink router)
python3 -m sar.gcs cmd arm; python3 -m sar.gcs cmd drop; python3 -m sar.gcs cmd siren; python3 -m sar.gcs cmd quiet
```

Alert text (STATUSTEXT, severity critical, so ground stations read it out):
`SAR <kind><id> <lat> <lon> <confidence>%` or `... <temperature>C`, kinds `P` person (colour
camera), `W` warm person (both cameras), `T` heat only (only at night or with no colour camera),
`F` fire, `V` voice. By day heat alone never alerts: it comes as `H`, a candidate to check, at
severity notice (on the map, not read out; `sar/gcs.py` keeps it as its own kind). A drop
reports `SAR DROP <lat> <lon>`.
The thermal camera's boresight: `SAR cal n <pairs> du <x> dv <y>` (MAVLink 31014, guide 27).

How it all works: `docs/learn/20-search-and-rescue-drone.md`.
