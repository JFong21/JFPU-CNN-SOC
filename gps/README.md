# GPS receiver (GPS = 1 build, guide 56)

A receive-only GPS L1 C/A receiver for the Nexys A7. The board has no radio, so the samples
come from a recording or a simulation, played to the board over Ethernet by a PC. Hardware
finds the satellites and tracks their code and carrier on 12 channels; firmware on the RISC-V
core decodes the navigation message and works out the position.

```
PC: gps_stream.py ──UDP──► netstack ─► gps_udp ─► FIFO ─► gps_core ─┬─ snapshot ─► gps_acq (128 delays at once)
                    (RMII)                                           ├─ gps_chan x 12 ─► gps_loop (PLL/FLL/DLL, bit sync)
                                                                     │       └─► nav bit records, 1 s measurement latches
                                         RISC-V fw/gps.c ◄─ Wishbone ┘   decode LNAV, satellite orbits, least squares ─► UART
```

Beginner guide: [docs/learn/56-gps-receiver.md](../docs/learn/56-gps-receiver.md).

## Results (simulation only)

| what | result |
|---|---|
| position, 25 s simulated recording, 15 satellites at 41-50 dB-Hz (12 tracked) | 4 fixes from 21 s on, 0.6-1.6 m from the true antenna position (whole chip, `make gps-soc-test`); noise only: the simulator has no ionosphere, troposphere, multipath or orbit/clock errors, which add several metres on a real recording |
| firmware vs the Python reference | the same fixes to under 1 mm, from the firmware's own channel starts |
| RTL vs the bit-exact model | every nav record and measurement latch identical (acquisition, 12 channels, a fade to 27 dB-Hz) |
| Ethernet input | 15.5 s over simulated RMII with a lost datagram filled: all 12 satellites tracked, subframes decoded, no intake stalls (`make gps-eth-test`; 15.5 s is too short for a fix, the first needs 21 s) |
| weak signals ([docs/weak.md](docs/weak.md)) | cold start down to ~35 dB-Hz (6 m error); after a fade, fixes down to 28 dB-Hz (7 m) and lock to 26 thanks to the 20 ms bit loop; 1 ms loops alone lose everything at 32 |
| CPU load | a fix takes ~3.7 M cycles (soft-float doubles, 37 ms at 100 MHz); acquisition ~39 ms per PRN (4 ms search), ~153 ms (16 ms search) |
| size / timing | open-source estimate only, see below; Vivado and the board not run |

## Files

| path | what |
|---|---|
| `model/gpslib.py` | IS-GPS-200 pieces: C/A codes, LNAV words/subframes and parity, ephemeris scale factors, satellite orbit and clock, WGS 84 |
| `model/gpssim.py` | signal simulator: 30-satellite constellation, light time, Doppler, nav bits, noise, 2-bit quantizer, fades; writes the recording + a JSON truth |
| `model/gpshw.py` | bit-exact model of the hardware: acquisition search, channels, loop engine (CORDIC, divider, gains), records, latches |
| `model/receiver.py` | the firmware in Python (acquisition decisions, bit handling, decoding, fix); `python3 receiver.py rec.bin` |
| `model/gen.py` | writes `fw/gps_params.h` (loop gains, thresholds) from the two above |
| `model/weak.py` | the weak-signal study ([docs/weak.md](docs/weak.md)) |
| `rtl/gps_core.sv` | sample intake, 12 channels, loop engine, acquisition, the CPU's registers (map in its header) |
| `rtl/gps_chan.sv`, `gps_ca.sv` | one channel: code NCO, carrier wipe-off (8-phase table), early/prompt/late correlators, start at a future sample, measurement latch |
| `rtl/gps_loop.sv` | the shared loop engine: PLL/FLL/DLL errors, loop filters, bit sync, 20 ms bit sums and the bit loop |
| `rtl/gps_acq.sv` | acquisition: 16 ms snapshot RAM, 128 parallel code delays, carrier bins, K ms non-coherent sums |
| `rtl/gps_udp.sv`, `gps_unit.sv` | the UDP input (sequence numbers, lost datagrams filled), clock crossing, slot 8 wrapper, file source for simulation |
| `dv/test_gps.py` | block tests (`make gps-test`): spec checks, RTL == model, UDP, firmware nav code on the PC, board lint |
| `dv/gps_soc_test.py`, `dv/gps_eth_test.py` | whole-chip tests (`make gps-soc-test`, `make gps-eth-test`) |
| `host/gps_stream.py` | plays a recording to the board in real time |
| `../fw/gps.c`, `gps_nav.h`, `gps_math.h`, `gps_hw.h` | firmware |
| `../board/nexys_a7_gps_top.sv` | board top (MMCM, Ethernet PHY clocks, pins) |

## Running it

```
pip install numpy scipy numba pytest           # numba makes the models fast
make gps-test                                  # ~2 min: block level
make gps-soc-test                              # ~30 min: whole chip, 25 s recording -> fixes
make gps-eth-test                              # ~25 min: whole chip over simulated Ethernet
python3 gps/model/gpssim.py /tmp/rec.bin --seconds 40 --cn0 38    # your own recording
python3 gps/model/receiver.py /tmp/rec.bin     # the reference receiver on it (seconds)
GPS_FILE=/tmp/rec.bin sim/obj/gps/Vsoc_top +sw=3 +cycles=4000000000   # the chip on it
```

On the board (not tried yet): `vivado -mode batch -source scripts/build.tcl -tclargs -top
nexys_a7_gps_top -prog gps`, program it, give the PC an address on 192.168.7.x, then
`python3 gps/host/gps_stream.py rec.bin` and watch the USB-UART (1 Mbaud).

## Sample format

Complex baseband at 2.048 MHz (exactly 2048 samples per 1 ms code period), 2-bit I and 2-bit Q.
Each sample is a nibble {I sign, I magnitude, Q sign, Q magnitude}: sign 1 = negative,
magnitude 1 = 3, else 1, so each part is one of -3, -1, +1, +3. Two samples per byte, the
earlier one in the low nibble. Over UDP: each datagram is a 32-bit big-endian sequence number
then 1024 sample bytes (1 ms), to port 1575 of 192.168.7.20 (MAC 02:4a:46:50:00:14). A gap of
1-64 datagrams is filled with blank bytes (0x00) so later samples stay on time.

`gps_stream.py --int8 --fs RATE` converts interleaved 8-bit I/Q (what most SDR tools record)
to this format. The firmware assumes the recording is at L1 baseband (`ifw` = 0 in
`fw/gps.c`; a recording at an intermediate frequency needs that word changed) and searches
±7 kHz, which covers satellite Doppler plus a few ppm of the recorder's oscillator error.

## Size and timing (open-source estimate, not Vivado)

`study/timing/gps/run_gps.sh` puts `gps_unit` (UDP stack + clock-crossing FIFO + `gps_core`) through
guide 31's flow: yowasp `read_slang`, native Yosys 0.60 `synth_xilinx`, then `study/timing/depth.py`
(raw x 0.865 is the calibrated estimate of Vivado post-synthesis, about ±4% on the core). It says
nothing about placement or routing, so the board build still has to show 100 MHz.

| | estimate |
|---|---|
| LUTs | ~26.6k as Yosys counts them (Yosys runs ~20% high, so maybe ~21k in Vivado) |
| flip-flops | ~19.1k (the 128 lanes' I/Q accumulators and shift-out registers are most of it) |
| DSP48 | 4 (the loop engine's multiplier, the acquisition's I² and Q²) |
| block RAM | 6 RAMB36 (16 ms snapshot, 32k x 4 bits) + 2 RAMB18 (FIFO), plus LUT RAM for loop state |
| worst path | 9.70 ns (sample register -> a channel's accumulator), so 100 MHz with little margin |
| next | netstack 9.4-9.5 ns (pre-existing), loop engine 9.4 ns, UDP input 9.2 ns |

The SoC around it (CPU, bus) is not in this run; its own paths are ~10 ns by the same estimate
(guide 52). On the XC7A100T (63k LUTs) the GPS build fits with room to spare.

The first run had five paths from 10.3 to 13.4 ns. All were fixed with registers that change
latency only (every RTL test is still bit exact with the model): two byte registers after the
FIFO (its memory read folds into the first as a block RAM read, slow clock-to-out), a nibble
register at the intake, the snapshot RAM output wiped and registered before the 128 lane adders,
the measurement and channel start-time compares made a clock ahead, and the loop engine's
bit-loop flags, gain set and bit-sync history read registered (one more state per update).
