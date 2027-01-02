# fm: an FM broadcast receiver in hardware (stereo + RDS)

An FM radio done in RTL on the Nexys A7 with no CPU. The board has no radio, so the PC sends it the
FM band as numbers over Ethernet: 8-bit I/Q at 2.048 Msps, the format `rtl_sdr` records, from a
recording or made up by `host/fm_host.py`. The board tunes one station in the 2 MHz it is given,
demodulates it, recovers stereo from the 19 kHz pilot, applies de-emphasis and decodes RDS (station
name, radio text, programme identity and type, clock time). The mono mix plays on the audio jack through
an asynchronous sample-rate converter, because the PC's clock and the board's never agree. Stereo audio
(32 kHz, 16-bit) and the RDS groups go back to the PC. The VGA screen shows the band and multiplex
spectra, the tuning, signal quality and the RDS text. A USB keyboard tunes and seeks. **Receive only**:
nothing here transmits on any radio band. Learning guide:
[docs/learn/93-fm-radio.md](../docs/learn/93-fm-radio.md).

| | |
|---|---|
| `model/fm_model.py` | the specification: a bit-exact model of the receiver (mixer, filters, CORDIC discriminator, pilot PLL, stereo, de-emphasis, RDS demodulator and decoder, signal quality, ASRC) |
| `model/fm_screen.py`, `fm_proto.py` | the screen (spectra, seek, number fields, the character template) and the datagrams, bit exact |
| `model/fm_tx.py` | the band generator, written apart from the receiver: stereo multiplex with pilot and RDS (its own CRC and encoder), pre-emphasis, FM at 228 kHz, neighbours, echoes, noise, 8-bit conversion |
| `model/fm_design.py`, `fm_coefs.py`, `gen.py` | filter and de-emphasis design, the coefficients, and `rtl/fm_tables.svh` (coefficients, sine table, CORDIC, the RDS burst table, font, screen template) |
| `model/evaluate.py`, `gr_ref.py` | SINAD, separation, RDS errors, neighbours, multipath and the ASRC, against GNU Radio 3.10's stereo FM receiver on the same bytes: writes `model/results.md`, `results.png` |
| `rtl/` | `fm_mix`, `fm_fir` (one multiplier per filter, time shared), `fm_demod` (CORDIC), `fm_pll`, `fm_aud`, `fm_rds` (Costas + Gardner), `fm_rdsblk` (block sync + burst correction), `fm_rdsdec`, `fm_core`; `fm_asrc`, `fm_udp` (network side), `fm_ctl` (keys, seek), `fm_spec` (512-point FFT), `fm_text`, `fm_disp` (VGA) |
| `board/`, `constraints/`, `scripts/` | the Nexys A7 top (netstack for Ethernet, synth's PS/2 and delta-sigma blocks), the Vivado build, the open-source estimate |
| `host/fm_host.py` | stream a recording or the demo band at real time, save the stereo WAV, print RDS, read counters, configure; `--model` runs the model instead of the board |
| `dv/` | model, core, ASRC, screen and whole-board tests against the model |
| `../formal/fm_udp/` | the network side: flow control, FIFOs, configuration, reply lengths and timing (k-induction) |

Run: `make -C fm model | gen | test | board | formal | eval | demo | lint | est` (see the Makefile
header). Tests need Verilator 5 and `pip install numpy scipy pytest matplotlib`; formal needs
`formal/setup.sh`; the comparison needs GNU Radio 3.10 (`apt install gnuradio`, used through
`/usr/bin/python3.12`, or set `GR_PY`).

## The numbers

| | |
|---|---|
| input | 2.048 Msps, 8-bit unsigned I/Q, x = 2u - 255; the tuner is a 16-bit NCO (31.25 Hz steps) with a 4096-entry sine table, tuned in 100 kHz steps over +-1000 kHz |
| channel | HB1, HB2 (half band) and CH (pass +-96 kHz, stop +-128 kHz), each /2, to 256 kHz complex |
| demodulator | 16-iteration CORDIC phase, phase difference = the multiplex, 16-bit at 3.90625 Hz per LSB (75 kHz = 19,200) |
| stereo | second-order PLL on the 19 kHz pilot, L-R from the 38 kHz subcarrier made from the PLL's doubled phase; ST4 /4 and ST2 /2 to 32 kHz; blend = (pilot SNR - 30 dB) / 1.5 dB in sixteenths: mono below a 30 dB pilot SNR, full stereo at 54 dB; forced mono or stereo from the keyboard |
| de-emphasis | 50 us (Europe) or 75 us (Americas), a fitted first-order IIR at 32 kHz, or off |
| RDS | 57 kHz mix, R8 /8 and R2 /2 to 16 kHz, Costas loop, Gardner timing at 2 strobes a chip, biphase pairing, differential decoding, block sync on the offset words, burst correction up to 5 bits (keyboard: 0..5), sync lost after 20 bad blocks; PI, PTY, TP/TA, PS (8 characters), radiotext (64), clock time; PI, PTY/TP, PS and radiotext shown after two agreeing receptions, clock time, TA and a radiotext A/B change only from uncorrected blocks |
| ASRC | 2048-sample buffer, target fill 1024, 32 taps x 64 phases with linear interpolation between phases, a PI loop on the averaged fill; out at 48,828.125 Hz (a tick every 1024 clocks) into synth's interpolating delta-sigma on the PWM pin |
| quality | carrier level, CNR estimate from the envelope's spread, pilot SNR, RDS blocks-ok rate, ASRC ppm, all on screen and in the counters |
| screen | 640x480: band spectrum (512 bins over 2.048 MHz, the tuned channel marked), multiplex spectrum (0..128 kHz with the 19/38/57 kHz lines), the station name large, radiotext, and 34 number fields (frequency, levels, stereo, blend, PI, PTY name, clock, counters) |
| speed | the core takes a sample every 20 clocks at most (2.5 Msps at 50 MHz), the PC sends 2.048 Msps |

Full measurements against GNU Radio: [model/results.md](model/results.md).

## Protocol

The board is 192.168.7.10 (or 192.168.7.SW[7:0]).

Samples: UDP port 29200, 1032 bytes: `'F' 'M' 0 0`, a 32-bit sequence number (big-endian), then 512
I/Q pairs (I first). A datagram is taken only when the sample FIFO (1024) has room for all of it;
otherwise it waits in the stack. A gap of 1..64 in the numbers puts that many x 512 samples of
(128, 128) in its place (counted as lost); any other jump restarts the count (resync). Another length
or magic is dropped (bad).

Audio: from port 29200 to whoever sent the last samples, 1056 bytes: `'F' 'M' 'A'` ng, a 16-bit
sequence number, 0 0, two RDS group slots of 12 bytes (blocks A B C D, 16-bit big-endian; a status
byte with A's status in bits 7:6 down to D's in 1:0 (0 clean, 1 corrected, 2 bad or missing); a byte whose
bit 0 says block C was C'; 0 0), the first ng of them real, then 256 stereo frames (L, R: 16-bit
big-endian) at 32 kHz: 125 datagrams a second. Full FIFOs drop and count: the board never waits for
the PC.

Control: UDP port 29201.
- `'Q'`: answered `'F' 'M' 'S'` + 24 32-bit counters (big-endian): datagrams, bad, lost, resync,
  wait clocks, audio sent, audio frames dropped, groups dropped, samples, carrier mean, carrier
  variance, carrier power, pilot SNR (1/16 octave), pilot level, flags, PI, sync count << 16 | sync
  losses, blocks ok, blocks bad, groups, ASRC step, ASRC fill << 16 | underruns, resyncs << 16 |
  running, the configuration. flags = stereo (15), blend (14:10), RDS sync (9), PI valid (8), TP (7),
  TA (6), PTY (5:1), seeking (0). configuration = tune kHz (31:16), volume (14:10), mode (9:8),
  de-emphasis (7:6), burst fix (2:0).
- `'C'` + 12 bytes: tune kHz (16-bit signed), mode (0 auto, 1 mono, 2 stereo), de-emphasis (0 off,
  1 50 us, 2 75 us), volume (0..16), burst fix (0..5), flags (bit 0: clear RDS), band centre kHz
  (24-bit, shown on screen), 0, 0. Answered like `'Q'`.

`fm_model.py` has `cfg_bytes`, `fm_proto.py` packs and parses all of these.

## Keys (USB keyboard on the board's USB-host port)

Left / Right tune 100 kHz, Up / Down seek the next channel with a carrier (wrapping), M mode (auto,
mono, stereo), D de-emphasis (50 us, 75 us, off), + / - volume, R clear RDS (also done on every
retune).

## Limits

- Simulation only so far: no Vivado build or board run yet (the guide's "Try it" and
  `/mnt/project-files/fm/pc-steps.md` say how).
- RDS was compared against this project's own decoder fed GNU Radio's multiplex, not against an
  independent RDS decoder (redsea): building one was not allowed in the container used.
- No real recording was used: every band is made by `fm_tx.py`.
