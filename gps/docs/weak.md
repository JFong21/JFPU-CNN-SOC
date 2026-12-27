# Weak signals: what the receiver does as the satellites get fainter

`python3 gps/model/weak.py --out gps/docs/weak.json` (about 40 minutes on 2 cores). Every number
here comes from the bit-exact hardware model (`gps/model/gpshw.py`, the same integers as the
RTL) and the Python copy of the firmware (`gps/model/receiver.py`), on signals from
`gps/model/gpssim.py`: 15 visible satellites, a 0.8 ppm receiver oscillator error, 2-bit
samples at 2.048 MHz, the antenna at 45 N 7 E 300 m. Each level is one 40 s run with its own
noise, so a single row can be a little lucky or unlucky.

C/N0 is the signal power over the noise density, in dB-Hz. An open-sky receiver sees about
45-50 dB-Hz; under trees or near a window 30-40; indoors 15-30. Our default simulation uses
41-50 (higher satellites stronger).

## Cold start: every satellite at one level from the beginning

| C/N0 | found by 4 ms search | 8 ms | 16 ms | channels locked at the end | fixes in 40 s | 3D error rms (max) |
|---:|---:|---:|---:|---:|---:|---:|
| 48 | 15 of 15 | 15 | 15 | 12 | 19 | 1.27 m (2.74) |
| 45 | 15 | 15 | 15 | 12 | 19 | 1.44 m (2.42) |
| 42 | 14 | 15 | 15 | 12 | 19 | 1.51 m (2.46) |
| 39 | 6 | 11 | 15 | 12 | 19 | 3.16 m (5.47) |
| 37 | 0 | 9 | 13 | 12 | 19 | 4.50 m (8.27) |
| 35 | 0 | 2 | 7 | 12 | 19 | 6.07 m (12.0) |
| 33 | 0 | 0 | 2 | 4 | 0 | - |

- **Acquisition is the limit for a cold start.** The firmware's quick search adds up 4 ms of
  the 16 ms snapshot and needs ~41 dB-Hz. Its second pass, used while channel slots are still
  free, adds all 16 ms and finds satellites down to ~35 dB-Hz (7 of 15 there). The thresholds
  are set for the same false-alarm chance (chi-square with 2K degrees of freedom), so the
  longer search needs a peak only 2.9x the average cell instead of 6x.
- **False alarms do happen at strong levels**: an absent PRN reached ratio 6.3 at 45 dB-Hz
  (the threshold is 6) because a strong satellite's code cross-correlates with it a little.
  The firmware starts a channel, the lock test (mean cos 2φ over 25 bits) fails within a
  second, and the slot is searched again 5 s later: "12 of 13 started" in the raw table.
- **The first fix comes 21 s after the start at every level that gets one**: that is when the
  last of subframes 1-3 (6 s each) has been received after the first one that starts after bit
  sync. A receiver with stored ephemerides would fix in about a second.
- **Position error grows as the code measurements get noisier**: 1.3 m at 48 dB-Hz, 6 m at 35.
  These are receiver noise only: the simulator has no atmosphere, multipath or orbit/clock
  errors, which a real recording adds on top.
  The code loop (1 ms early/late, 0.5 Hz, carrier aided) is the noise source; fewer satellites
  (6.2 on average at 35 dB-Hz) also means a worse geometry (GDOP 2.8 instead of 1.6).

## Fade: tracking starts strong, then every satellite drops to one level

Normal strength for 4 s (all 12 channels acquire and find their bit edges), then a 2 s fade to
the level. The ephemerides are received after the fade, at the weak level. Run twice: with the
bit loop (BIT_EN = 1, what the firmware uses) and with the 1 ms loops only.

| C/N0 | bit loop: locked | parity failures | fixes | 3D rms (max) | 1 ms loops only: locked | fixes |
|---:|---:|---:|---:|---:|---:|---:|
| 32 | 12 of 12 | 0 | 19 | 4.72 m (9.9) | 0 | 0 |
| 30 | 12 | 0 | 19 | 6.38 m (12.6) | 0 | 0 |
| 28 | 12 | 0 | 19 | 7.36 m (12.9) | 0 | 0 |
| 26 | 12 | 6 | 19 | 35 m (83) | 0 | 0 |
| 24 | 9 | 32 | 0 | - | 0 | 0 |
| 22 | 0 | 11 | 0 | - | 0 | 0 |

- **The 1 ms loops lose every channel by 32 dB-Hz.** The culprit is the frequency loop: its
  error, the phase turned between two 1 ms prompts, is almost pure noise at this level (about
  10-15 Hz rms even at a 2 Hz loop bandwidth), and it kicks the phase loop off.
- **The bit loop holds all 12 channels and keeps fixing down to 28 dB-Hz**, and stays locked
  with degraded fixes at 26. Once the bit edges are known, each 20 ms navigation bit is one
  coherent sum: the carrier loop updates once per bit from those sums (5 Hz PLL, no FLL),
  which is 13 dB more signal per update than 1 ms. The cost is one more gain set and 16 bits
  of state per channel in the loop engine, and a slower loop (fine for a still receiver; a
  car's acceleration would need a wider one).
- **Below 26 dB-Hz the data bits fail before the tracking does**: at 24 dB-Hz 9 channels are
  still locked, but too many words fail their parity to collect subframes 1-3. A receiver
  that already had the ephemerides could keep fixing there.

## Not covered

- Only constant levels and one kind of fade; no multipath, no interference, no moving
  receiver, no oscillator phase noise (a 5 Hz loop is sensitive to that; a real TCXO is
  usually fine).
- One noise draw per level: a statistical study would repeat each level.
- The simulator's 2-bit quantizer threshold is ideal (1 standard deviation): a real front end
  with automatic gain control lands near it.
