# Acoustic data modem

Send short text messages through the air as sound. The Nexys A7 plays a message through its
mono audio jack (plug in any small powered or passive speaker) and listens with its onboard PDM
microphone, so a PC or phone, or a second board, can trade messages with it by sound. Type a line
on the board's USB serial port and it goes out as a ~0.2-3 s chirp-like burst; whatever the
board hears comes back on the serial port. All of it is RTL; no CPU.

```
 TX:  UART line ── message RAM ── CRC-16 ── scramble ── K=7 conv. code ── repeat + interleave
      ── DQPSK on 40 carriers ── sum of cosines (no IFFT) + cyclic prefix ── 2nd-order delta-sigma ── AUD_PWM

 RX:  M_DATA ── pdm_rx/cic/fir_dc (beamformer/rtl) ── 4096-sample ring ── Schmidl-Cox detector
      ── frame check ── 512-pt FFT (spectro/rtl) ── differential demod ── soft bits ── combine copies
      ── soft Viterbi ── descramble ── CRC-16 ── UART
```

| | |
|---|---|
| Sample rate | 100 MHz / 2048 = 48 828 Hz (the mic front end's rate) |
| Symbol | 512-sample FFT + 128-sample cyclic prefix = 640 samples, 13.1 ms |
| Carriers | 40, bins 12..51 = 1.14 to 4.86 kHz (95.4 Hz apart), differential QPSK |
| Coding | K=7 rate-1/2 convolutional code (the 802.11 / CCSDS one), soft Viterbi, CRC-16 |
| Modes (SW3..2) | every coded bit sent on 1, 2, 4 or 8 carriers: 3050, 1525, 763, 381 bit/s raw |
| A 36-byte message | 0.17 / 0.28 / 0.47 / 0.88 s on the air (mode 0 / 1 / 2 / 3) |
| Messages | 1 to 128 bytes |

The full story, from "what is a carrier" to the Viterbi decoder in RTL, is in the learning guide
[32. Sending data by sound](../docs/learn/32-acoustic-modem.md).

## Status

| | |
|---|---|
| Python model | done, bit exact with the RTL: `model/ammodel.py` |
| Channel model | `model/channel.py`: speaker roll-off, room echo (early reflections + reverb tail), clock offset, pink noise; `to_pdm` makes real mic bits for the board tests |
| RTL | done: `rtl/am_tx.sv`, `am_rx.sv`, `am_vit.sv`, `am_uart.sv`, `am_core.sv`, board top `board/nexys_a7_modem_top.sv` |
| Simulation | 22 tests pass (`make test`, ~7 min): TX samples and delta-sigma bits bit exact in all 4 modes; RX detector, frame check, every FFT, soft bit and decoded message bit exact; board top from the pins (PDM in, UART in/out, the button, a TX-to-RX loop through a simulated room) |
| Message error rate | **simulation only**: [docs/mer.md](docs/mer.md) |
| Size / timing | open-source estimate only (`make est`, guide 31's flow): ~6.5k LUTs, 6.1k FFs, 15 DSPs, 8 RAMB36 + 2 RAMB18; worst modem path estimated 7.0 ns (depth.py), nextpnr 81-82 MHz over 3 seeds, no one dominant path (it reads 30-45% slow on this design style, guide 31). The worst estimated path overall, 8.6 ns, is the beamformer's FIR (`fir_dc`, shared code) |
| Vivado 100 MHz | **not run yet** |
| Hardware | **not tried yet**; speaker, mic channel and loudness are guesses |
| Coverage | not measured |

## Try it on the board

1. `make bit` (Vivado 2023.2), program `build/nexys_a7_modem_top.bit`.
2. Plug a speaker into the audio jack. Open the USB serial port at 115200 8N1.
3. Press BTNC: the board says "Hello from the Nexys A7, over sound!". Type a line and press
   Enter: the board says that line. What the board hears is printed on the serial port, or `?`
   for a frame whose CRC failed.
4. From a PC, `python3 host/am_pc.py send "hello board"` plays a message (needs
   `pip install sounddevice`), and `python3 host/am_pc.py listen` decodes what the PC's mic hears.
   `--wav file.wav` works without a sound card in both directions.

| switch / LED | |
|---|---|
| SW1..0 | volume, 4 steps of 6 dB |
| SW3..2 | mode 0..3 (more copies = slower, survives more echo and noise) |
| SW15 | which half of the mic clock to sample (if the board hears nothing, flip it) |
| LED7..0 | messages received OK |
| LED13..8 | frames that failed the CRC |
| LED14 / LED15 | receiving a frame / sending |

The receiver decodes any mode: the mode is in the frame's header, which always goes at mode 2.

## What the simulations say (and don't)

- **Echo, not noise, is the limit.** Echo arriving later than the 2.6 ms cyclic prefix acts as
  noise from the frame itself, so the signal-to-interference ratio is stuck near the room's
  direct-to-reverberant ratio + 1 dB however loud the speaker is. That is why the modes repeat
  bits instead of only raising the volume. Close up (0.3 m) mode 0 works; across a desk use mode
  1, 2 or 3 above 10 dB SNR; across a room (echo louder than the direct sound) even mode 3 loses a
  third of messages at 30 dB. Numbers in [docs/mer.md](docs/mer.md).
- **Clock offset**: the PC's and the board's clocks differ by up to a few hundred ppm. The
  differential modulation needs no tracking for that; 128-byte messages lost 0-5% up to ±1000 ppm.
- **False frames**: a voice whose pitch period is close to 256 samples (190 Hz) looks like the
  preamble to the detector. The frame check (the preamble must match its known phases) rejects
  96% of those (16 288 detections in 20 minutes of four talkers, 579 passed); the header's CRC-8
  caught every one left. Expect that to slip sometimes: a random header passes the CRC-8 and the
  length check 1 time in 512, so this babble should make about one false header (a "?" line, and
  the receiver busy for that header's payload length) every ~20 minutes. No wrong message was
  delivered in 4800 trials.
- The rooms, the speaker and the mic are models. Real rooms, a real speaker's distortion and the
  real mic's gain will move the numbers.

## Files

| | |
|---|---|
| `model/ammodel.py` | the modem, bit exact with the RTL (TX, detector, frame check, demod, Viterbi) |
| `model/channel.py` | the simulated air: speaker, room, clock offset, noise, PDM mic |
| `model/gen.py` | writes `rtl/am_cfg.svh` and the `mem/*.hex` tables (`make gen`) |
| `model/mer.py` | the message error rate sweep (`make mer`, ~10 min on 3 cores) |
| `rtl/` | TX, RX, Viterbi, UART, core; reuses `beamformer/rtl` (mic front end) and `spectro/rtl` (FFT) |
| `dv/` | testbenches and `test_modem.py` (cocotb-free: Verilator runs + file compare) |
| `host/am_pc.py` | the PC side: send, listen, drive the board over serial |
| `scripts/est.sh`, `scripts/build.tcl` | open-source estimate; Vivado build |
