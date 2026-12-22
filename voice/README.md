# voice/: hearing a person shout under a drone's rotors

The search drone's ears (rtl/sar_io.sv, slot 9, registers at 0x1900_0800). The whole story,
from what a drone sounds like to how far it can hear, is
[docs/learn/23-voice-detector.md](../docs/learn/23-voice-detector.md); the measured range and
false alarms are in [EVAL.md](EVAL.md).

| path | what |
|---|---|
| `model/vdmodel.py` | the detector in integers, bit for bit the RTL; the firmware's notch and lag-mask plans |
| `model/drone_scene.py` | simulated sound at the mic ring: four rotors, downwash, a shout from the ground (float) |
| `model/gen.py` | writes `rtl/vd_pkg.sv` (beam delays, decimator taps) |
| `model/evaluate.py` | detection, direction and false alarms on simulated scenes -> `EVAL.md` |
| `rtl/vd_core.sv` | 9 beams -> decimate -> high-pass + 16 rotor notches -> pitch and energy -> speech |
| `dv/test_vd.py`, `dv/tb/vd_tb.sv` | Verilator tests against the model (`make test`) |

The firmware side is in `fw/sar.c` (ESC RPMs from MAVLink -> notches, EVENT -> 'V' sightings),
`fw/voice.h` (the notch planner, where a beam meets the ground) and `fw/sarcore.h` (finds and
alerts). `make -C dv sar_soc` runs all of it on the SoC.
