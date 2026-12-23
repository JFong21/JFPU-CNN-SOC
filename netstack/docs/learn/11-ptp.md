# 11. Clock sync over Ethernet: PTP (IEEE 1588)

The board can now keep its own clock on a PC's, to within tens of nanoseconds in simulation,
over the same Ethernet cable. This chapter explains how: the four timestamps, where the board
takes them, the adjustable clock, the servo that steers it, and how it was checked.

> **Every accuracy number in this chapter is SIMULATED.** The RTL is real and bit-exact with
> the Python model, but the master, the oscillators and the network are models. Nothing here
> has run on the board or met Vivado yet.

## 11.1 The problem

Two boxes, two crystals. A 50 MHz crystal rated ±50 ppm can be 2,500 Hz off, which is 50 µs
of drift per second. To agree on the time, one box (the **master**, a PC running `ptp4l`)
tells the other (the **slave**, the board) what time it is, and the slave works out how wrong
its own clock is and fixes it, again and again.

Telling the time over a network is easy; the hard part is that the message takes time to
arrive. PTP measures that delay with a second message going the other way.

## 11.2 Four timestamps

```
    master clock                     board clock
    t1 ──── Sync ──────────────────► t2        t2 - t1 = offset + delay
       ──── Follow_Up (holds t1) ──►
    t4 ◄─── Delay_Req ────────────── t3        t4 - t3 = delay - offset
       ──── Delay_Resp (holds t4) ─►
```

`offset` is how far the board's clock is ahead of the master's; `delay` is the one-way path
delay. Add and subtract the two lines:

    delay  = ((t2 - t1) + (t4 - t3)) / 2
    offset = ((t2 - t1) - (t4 - t3)) / 2

A worked example: the board is 1,000 ns ahead and the cable + PHYs take 600 ns.
Master sends Sync at t1 = 10.000 000 000 s. It arrives at master time 10.000 000 600, which
the board's clock calls t2 = 10.000 001 600. The board sends Delay_Req at its t3 =
10.000 500 000 (master time 10.000 499 000); it arrives at master time t4 = 10.000 499 600.
Then t2 - t1 = 1,600, t4 - t3 = -400, delay = 600, offset = 1,000. Exactly right.

The one assumption: the delay is the **same both ways**. If the board's PHY took 100 ns longer
to receive than to send, the board would think it's 50 ns off when it isn't. No protocol can
see that; it has to be measured (11.8).

**Two-step**: a PC can't know t1 until the Sync has left, so it sends t1 in a second message,
the Follow_Up. A one-step master writes t1 into the Sync as it goes out. The board takes both.

## 11.3 The bytes

PTP version 2 runs over UDP to the multicast group **224.0.1.129** (MAC `01:00:5e:00:01:81`):
timed ("event") messages to port **319**, the rest ("general") to **320**. Every message
starts with the same 34-byte header:

| bytes | field | the board checks / sends |
|---|---|---|
| 0 | transportSpecific (4 bits), **messageType** (4 bits) | 0 Sync, 1 Delay_Req, 8 Follow_Up, 9 Delay_Resp |
| 1 | versionPTP | must be 2 |
| 2-3 | messageLength | 44 (Sync, Delay_Req, Follow_Up), 54 (Delay_Resp) |
| 4 | domainNumber | must be 0 |
| 6-7 | flags | bit 9 (0x0200) = twoStepFlag |
| 8-15 | **correctionField** | ns × 2^16, added to t1 / subtracted from t4 (switches that measure their own delay fill it in) |
| 20-29 | **sourcePortIdentity** | clockIdentity (8) + port (2): who sent it |
| 30-31 | **sequenceId** | Follow_Up matches its Sync's; Delay_Resp its Delay_Req's |
| 32 | controlField | 0 / 1 / 2 / 3 (old PTPv1 habit) |
| 33 | logMessageInterval | 0x7F in a Delay_Req |
| 34-43 | **timestamp** | 48-bit seconds + 32-bit ns: originTimestamp / preciseOriginTimestamp / receiveTimestamp |
| 44-53 | requestingPortIdentity | Delay_Resp only: must be the board's |

The board's clockIdentity is its MAC with `ff:fe` in the middle (EUI-64):
`02:4a:46:ff:fe:50:00:0a`, port 1.

To hear multicast, `net_rx` now also takes UDP to one group (`mc_ip`, PTP's) at that group's
MAC; ICMP to the group and any other group are still dropped. To send, `net_engine` maps a
224.x.x.x destination straight to `01:00:5e` + the low 23 bits, with no ARP.

## 11.4 Where the board stamps: at the RMII pins

The accuracy of PTP is the accuracy of t2 and t3. The closer to the wire they are taken, the
less unknown delay hides inside them. A PC with software timestamps stamps when the OS gets
round to it: tens of microseconds of noise. Hardware stamping in the NIC is nanoseconds.

The board stamps in hardware, right at the RMII pins, on the **start-of-frame delimiter**:

* **receive** (`rmii_rx.sfd`): the clock the SFD's last dibit sits in the input flop. The
  sample taken at the next edge reads the time of the edge on which the PHY launched the
  frame's first dibit. `net_stack` keeps it with the frame (`slot_ts`) and gives it to the app
  with the datagram (`m_tts`).
* **transmit** (`rmii_tx.sfd`): one clock after the first frame dibit went out; again the
  sample reads the time of that dibit's launch. Only frames the app asked for (`s_tsreq`)
  report it (`tx_ts_v`, `tx_ts`).

Both are "the time a frame's first bit crossed RMII", so the board's own logic adds no
asymmetry (the cocotb test checks every stamp against the clock at that edge).

**The 20 ns grain.** Everything happens on the 50 MHz clock. A frame from the PC arrives at
the board's PHY at any instant; the PHY's receive FIFO hands it over on the next REF_CLK edge,
so t2 is 0 to 20 ns late, 10 ns on average. The board's own t3 has no such error (it *is* an
edge). Averaged over many Syncs this shows up as a bias of about -5 ns plus noise; the
simulation includes it. `PHY_RX_NS` could take the 10 ns back out, but a real PHY's latency
is not known yet (11.8), so it is 0.

## 11.5 The board's clock: `ptp_clock`

    time_sec (48 bits) . time_ns (0 .. 999,999,999) . time_frac (32 bits of a ns)

Every clock it adds 20 ns plus `rate`, a correction in 2^-32 ns per clock. One part per
billion of 50 MHz is 20 × 10^-9 ns per clock = 2^32 × 2 × 10^-8 = **85.9 units**, so a rate
of +4,295 is +50 ppb. Keeping the fraction means tiny corrections still add up exactly.

`step` adds a signed jump on top: whole seconds plus up to ±0.5 s of nanoseconds, folded back
into 0 ≤ ns < 10^9 with one carry or borrow. `formal/ptpclk` proves that for any rate and
any step the clock never loses or invents a nanosecond (seconds × 10^9 + ns.frac moves by
exactly the increment plus the step) and ns never reaches 10^9. Allowing ±1 s steps breaks
that proof: try it (`ptpclk_formal.sv`, change the 500_000_000).

## 11.6 The servo: `ptp_slave`

A state machine, no CPU (the netstack has none), working through each message in a dozen
clocks with one shared multiplier. It is the same PI servo linuxptp uses (`pi.c`):

| state | on each Sync (once the path delay is known) |
|---|---|
| UNLOCKED | first Sync, or more than 0.5 s off: jump by t1 - t2 (to the master's time, less the path delay, which isn't known yet) and forget every timestamp from before |
| WAIT1 | remember this offset, o1 |
| WAIT2 | FEST Syncs later (counted by sequenceId), offset o2: the clock drifted o2 - o1, so rate -= KF (o2 - o1). Step by -o2 if over FIRST_STEP_NS. → LOCKED. If a Sync (or its Follow_Up) went missing, the gap is longer than KF assumes: o2 becomes the new o1 and the wait starts again |
| LOCKED | integ -= KI × offset; rate = integ - KP × offset. Over RELOCK_NS (1 ms) off: back to WAIT1 |

The path delay is smoothed: `mpd += (sample - mpd) / 8`.

The gains come from linuxptp's formulas for the sync interval T (`ptp/ptp_model.py gains()`),
converted to the clock's units and fixed point (× 2^16):

| T | kp (ppb/ns) | ki (ppb/ns) | KP_Q16 | KI_Q16 |
|---|---|---|---|---|
| 1 s (the board build) | 0.7 | 0.3 | 3,940,650 | 1,688,850 |
| 1/32 s (the cocotb tests) | 1.98 | 0.075 | 11,145,840 | 422,212 |

Two changes from linuxptp, both parameters:
* **FIRST_STEP_NS = 100 ns** (linuxptp: 20 µs). The jump from UNLOCKED leaves the clock a
  whole path delay (hundreds of ns) behind. linuxptp would slew that away; with these gains
  that overshoots to ±1 ppm and takes seconds. Stepping it in WAIT2 costs nothing.
* **FEST** (linuxptp: 1). Each offset carries up to 20 ns of the grain, so two offsets 1/32 s
  apart give a frequency anywhere within ±1,300 ppb, and the slow integral takes seconds to
  undo it. The tests measure over 16 Syncs; the board, at 1 Sync/s, uses 1.

## 11.7 How it's checked

* **Bit-exact model.** `ptp/ptp_model.py` is the servo and the clock in Python integers. In
  every cocotb test the simulated master feeds the model the same t1..t4 the RTL saw, and
  before every Sync the RTL's state, offset, path delay, rate, step count and counters must
  equal the model's.
* **A realistic master in cocotb** (`dv/test_ptp.py`, `make -C netstack/dv ptp`): its clock
  runs 40 ppm off with a temperature swing and a random walk, stamps with an 8 ns grain
  like a PC NIC, and each frame gets 600 ns of path plus 0..40 ns of jitter each way; frames
  land on the board's edges as the PHY's FIFO would put them. Tests: lock, a -90 ppm board
  with a second borrow, one-step, lost and wrong messages, other masters and domains, master
  timeout and hand-over, the master's time jumping 3 ms and 100 s, status + echo + ping
  mixed in, multicast filtering, and a master 700 ppm away (rate clamps). The clock runs in
  `ptp_tb.sv`, not cocotb (a Python clock would cost a callback per edge); a simulated second
  still takes about a minute and a half, so the suite is ~20 minutes.
* **Formal**: `ptpclk` (above) and `appmux` (two apps share the stack: the stack sees each
  datagram whole and steady, only the PTP app can ask for a timestamp, a received datagram
  goes to exactly one app). `mutate.py` adds five bugs to these; all are caught.
* **Long runs** (`python3 netstack/ptp/ptp_sim.py`): the bit-exact servo and clock against the
  modelled master for an hour per scenario, in under a second.

## 11.8 Results (SIMULATED)

`python3 netstack/ptp/ptp_sim.py --hours 1` (true error = board time - master time, sampled
every 0.25 s, after the first 2 minutes):

| scenario | Sync every | rms | worst |
|---|---|---|---|
| direct cable, PC NIC with hardware stamps | 1 s | 30 ns | 86 ns |
| same | 1/8 s (FEST 4) | 15 ns | 35 ns |
| through a lightly loaded switch (exponential queueing, 500 ns mean) | 1 s | 475 ns | 3.1 µs |
| same | 1/8 s | 175 ns | 1.1 µs |
| PC with software stamps (`ptp4l -S`, `host/ptp_master.py`) | 1 s | 9.5 µs | 62 µs |
| direct cable, board warming 5 ppm every 2 minutes | 1 s | 616 ns | 916 ns |
| same | 1/8 s | 177 ns | 291 ns |

What it says: with hardware stamps on both ends, a direct cable and a steady temperature, the
20 ns grain is the limit and the board holds tens of ns. A switch without PTP support, or a
PC stamping in software, swamps that. A clock that drifts fast needs Syncs more often (a PI
loop lags a changing frequency). The cocotb runs agree: about 7 ns rms with no jitter or drift, 55 to 70 ns rms with
the drifting, jittery +40 ppm master (the loop is still settling after one simulated
second), and 6 to 11 ns rms against a -90 ppm master with less jitter, all at 32 Syncs/s.

**Not modelled, and why the board can do worse**: the two PHYs' real latencies and their
asymmetry (a constant error of half the asymmetry: set `PHY_RX_NS` / `PHY_TX_NS` once
measured), what the PC's NIC and driver really do, and temperature on the board's own MMCM.

## 11.9 On the board (not yet tried)

Build as before (chapter 08); the top now has PTP in it. Then:

1. **Linux PC with a hardware-stamping NIC** (the real test; check `ethtool -T eth0`):
   `sudo ptp4l -i eth0 -f netstack/host/ptp4l-master.conf -m`.
2. **Windows, or no hardware stamps**: `python3 netstack/host/ptp_master.py --ip 192.168.7.1
   --status 192.168.7.10`. Software stamps: expect tens of µs, not ns.
3. Watch: LED4 = following a master, LED2 = locked, LED3 blinks the board's PPS. SW13 up shows
   PTP on the display in decimal: SW15..14 = 00 offset (ns), 01 path delay (ns), 10 frequency
   correction (ppb), 11 Syncs | Delay_Resps (hex). `python3 netstack/host/ptp_status.py`
   prints the same once a second.
4. The truth needs a scope: PPS_OUT is on Pmod JA pin 1 (high for the first 100 ms of every
   second). Against the PC NIC's PPS output (if it has one), the edge-to-edge time is the real
   error, PHY asymmetry included.

Timing (one 34x32 multiply, 64-bit subtracts, all at 50 MHz) and resources are unconfirmed
until Vivado runs.

Network notes for the real test:
* **The master's Sync interval must be the build's** (1 s, `logSyncInterval 0`). KF and the PI
  gains are worked out for it; the board doesn't read logMessageInterval. A master at 8/s
  with the 1 s build makes the first frequency estimate 8x too big.
* **Direct cable, or an unmanaged switch.** The board never sends IGMP joins, so a switch
  with IGMP snooping and a querier stops forwarding 224.0.1.129 to it (224.0.1.x is not in the
  always-flooded 224.0.0.x range).
* **The PHY's receive latency may not be constant**: an RMII PHY re-times the clock it
  recovers from the wire onto REF_CLK through a small FIFO, so t2 can move frame to frame
  on top of the 20 ns grain (how much isn't in this repo: measure it). PHY_RX_NS /
  PHY_TX_NS take out the fixed part only.

## 11.10 Limits

Slave only, one port, E2E delay (no peer delay), UDP/IPv4 (no PTP over raw Ethernet), domain
0, no best-master election (it follows the first master it hears and changes only after
4 s of silence), no Announce checks, no unicast negotiation (but unicast Sync/Follow_Up/
Delay_Resp work, so a hybrid-mode master is fine), correctionField in whole ns.

## Labs

1. Run `ptp_sim.py --scenario switch --interval 0.125 --fest 4` and find the sync rate at
   which the switch's jitter stops mattering more than drift.
2. Set `PHY_RX_NS = 10` in the model and the RTL: does the -5 ns bias go away? Why exactly 10?
3. Replace the path-delay average with a median of 3 (linuxptp's `tsproc`) and see what
   that does to the switch scenario.
4. Move the servo onto a RISC-V core: keep `ptp_clock` and the stamps in RTL, give the core
   t1..t4 and let it write `rate` and `step`.
