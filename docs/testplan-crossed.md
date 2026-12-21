# Crossed-coverage testplan: netstack, beamformer, sound tracker, stepper, servo

The whole chip's plan, with these crosses in it, is [testplan.md](testplan.md).

The block coverage closed in PR #23 counts each feature once: every FSM arc, every register,
every frame kind, every beam. This plan adds the next layer, which counts the features
**together**: a register write while the motor is braking, a ping that arrives while the
engine is throwing a datagram away, manual steering on a saturating block. Each cross is a
named list of bins in the block's existing `fcov.py`, so the same reports score it and a hole
is a bin with a zero count.

Rules, the same as for the block bins:

- **Bins come from the RTL**, never from what a test meant to do. A sampler reads the design's
  own state at the moment of the event (the stepper's testbench even classifies in SV, so
  the phase is exact to the clock).
- **Every legal combination is a bin**, and the ones that can't happen are left out of the
  list with the reason written beside them (below), not waived after the fact.
- **Every test that drives a cross also checks the result** against a model or a scoreboard:
  hitting a bin with a wrong answer fails.

How to run (each also writes `build/fcov/*.json`; the totals are in the results table):

| block | command | time |
|---|---|---|
| stepper | `make -C dv stepper` | ~5 min |
| sound tracker + servo | `make -C dv snd snd_ring` | ~2 min |
| netstack | `make -C netstack/dv cov` | ~10 min |
| beamformer | `make -C beamformer cov` | ~8 min |
| all of the SoC side | `make -C dv cov-regress` | long (det_soc) |

## Stepper pan drive (`rtl/stepper_ctl.sv`): 85 bins, `xstp:*`

Sampled by `dv/tb/stepper_tb.sv` (the x_* block), read by `dv/tests/test_stepper.py`
`xsampler`. An event is classified with the phase of the clock before it, so a vmax change
can't reclassify its own phase. Driven by `test_cross`, checked by the testbench's protocol
monitors (DIR setup, pulse widths, speed steps, vmax), the pos/model-motor tracker (lined up
again after set_pos and homing, which move pos on purpose), coming to rest exactly on the
target clamped to the limits after every event, and set_pos taking exactly when the speed is
0 outside homing (in TURN too). The end-of-move bins count only moves that took a step, and
the profile only when vmax/acc didn't change mid-move.

| cross | bins | what it means |
|---|---:|---|
| motion phase x input event | 53 | phases IDLE, TURN (stopped, about to set off), ACCEL, CRUISE (at vlim), BRAKE, CRAWL (at vmin), HOME; events: a new target ahead (beyond the stopping distance), behind, ahead but inside the stopping distance, a limit moved, EN low, home_go, set_pos, vmax/acc changed |
| end of a move x DIR | 6 | arrived, stopped at a limit short of the target, EN went low |
| speed profile of an arrived move x DIR | 10 | ramp only, ramp to vlim, flat (acc >= vlim), and both ramps with vmax above the pulse-timing cap |
| homing outcome x direction x started while moving | 16 | switch already closed, found, home_max ran out, EN went low |

Left out: "target inside the stopping distance" in IDLE, TURN and HOME (there is no speed, so
no stopping distance); a flat profile that doesn't reach vlim (it starts at vlim); a capped
flat profile (acc is 16 bits, the cap is 100k steps/s).

## Sound tracker (`rtl/snd_track.sv`) and servo (`rtl/servo_pwm.sv`): 111 bins, `xsnd:*`

Monitors in `dv/tests/test_snd_track.py` (`xs_bus`, `xs_servo`, `XBlock`). Tests
`test_cross_regs` and `test_cross_blocks`, in both the line (`snd`) and ring (`snd_ring`)
builds; the run fails unless every bin of its build is hit. The servo monitor classifies each
period with the inputs latched in the clock the period started (`snd_track_tb.sv` w_*).

| cross | bins | checked by |
|---|---:|---|
| stepper register written x drive idle / moving / homing (incl. a homing start) | 30 | read-back; POS only takes while stopped; a homing start from any state homes |
| servo register written x servo still / slewing | 8 | read-back |
| every writable register x whole-word / partial byte selects | 30 | read-back through a byte-merge model |
| servo period: step up/down x jump (STEP 0) / slew part / final part, and hold | 7 | width model of servo_pwm every period |
| servo period: target inside / clamped low / clamped high / lo > hi x up/down/hold | 12 | same |
| servo period: output on / off x up/down/hold | 6 | same |
| block end, line and ring: PEAK first / louder / quieter, or heard moving (servo / stepper / both) x PEAK valid / empty | 18 | PEAK model fed with every block's DOA, power and moved bit; the moved bit against per-motor monitors |

## Netstack (`netstack/rtl/`): 108 bins, `x:*`

Sampled in `netstack/dv/fcov.py` `sampler`. Driven by `test_stack.py` `test_cross_traffic`
(everything at once in eight moods, with `Board`, a scoreboard that must explain every
transmitted frame and agree with the stack's counters) and `test_arrive_during_sink`.
`Board` allows a datagram to be given up only after three unanswered ARP requests for it
(never a broadcast), accepts an ARP retry that leaves after the app moved on, checks the IP id
counts up, and accounts for every received frame: answered, delivered, or in rx_drop.

| cross | bins | what it means |
|---|---:|---|
| job x transmitter busy x other work waiting | 24 | ARP reply, ARP request, echo, UDP in, UDP out, give-up; is rmii_tx still sending the last frame; is a received frame or the app's datagram waiting |
| frame arrival kind x engine state x RX slots in use | 44 | ARP request/reply, echo, UDP arriving while the engine is idle, building/sending, delivering or sinking, with 0, 1 or 2 slots held |
| frame handed to rmii_tx x waits for it | 8 | each frame kind, sent at once or back to back |
| UDP out size x broadcast / unicast | 6 | padded, middle, the 1472 maximum (and longer, cut to 1472) |
| UDP in size x RX slot | 6 | |
| echo data size | 4 | none, padded, middle, the maximum |
| ARP learn outcome x from a request / a reply | 8 | new, refresh, replace (cache full), reject |
| the app's lookup x cache fill | 8 | broadcast, hit, miss x empty, some, full |

Left out: delivering x no slot held (a datagram being delivered holds its slot until the
last byte); zero-byte UDP either way (the app's stream has at least one beat, and net_rx
drops a datagram with no payload); a cache hit with the cache empty.

## Beamformer (`beamformer/rtl/`): 55 bins, `x:*`

Sampled from the run logs in `beamformer/dv/fcov.py` `sample_cross`. Driven by
`test_bf.py` `test_cross` (16 runs, sources at -70, -30, -5, 0, +5, +30, +70 degrees), every
one bit-exact against `model/bfmodel.py`, and the source found within one beam step.

| cross | bins |
|---|---:|
| the beam the audio follows x its region (far left, left, centre, right, far right), automatic and manual | 10 |
| switch mode (auto, manual, raw mic, manual + raw) x block level (quiet, normal, loud) | 12 |
| sound (tone, noise, voice) x the region it was found in | 15 |
| every combination of the packet's quiet / manual / raw flags | 8 |
| the display's angle form (-45, -5, 0, +5, +45) x automatic / manual | 10 |

## Results (2026-12-21)

| block | crossed bins | all functional bins | code (line / branch / toggle, after waivers) |
|---|---:|---:|---|
| stepper | 85/85 | in `make -C dv cov-regress` | 100% in the block runs |
| sound tracker + servo | 111/111 (line and ring builds) | in `make -C dv cov-regress` | 100% in the block runs |
| netstack | 108/108 | 166/166 | 100% / 100% / 100% (0 holes) |
| beamformer | 55/55 | 159/159 | 100% / 100% / 100% (0 holes) |

Every new test also passed on seeds 1-3. With coverage on, the SoC-level runs (`det_soc`,
`track_soc`, `track_soc_ring`) are 40x slower (hours each), so they were run without it on
this branch: all pass with the real firmware.
