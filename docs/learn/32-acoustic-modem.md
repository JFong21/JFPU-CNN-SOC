# 32. Sending data by sound

A modem turns bits into a signal that survives a channel, and back. Here the channel is the air
between a cheap speaker and the Nexys A7's microphone, which is a hard one: the room echoes, the
speaker can't play low notes, people talk, and the sender's clock is not the receiver's clock.
This guide builds an acoustic modem in RTL step by step and explains each choice: **modulation**
(how bits ride on sound), **synchronization** (finding a frame and its symbols), and **error
correction** (fixing what the room broke).

Files: `modem/` ([README](../../modem/README.md)). The spec of truth is `modem/model/ammodel.py`;
the RTL matches it bit for bit. **Every result here is from simulation.** Nothing has been tried on
the board, and Vivado has not been run.

## 32.1 The channel first

Before choosing a scheme, model what it has to survive (`modem/model/channel.py`):

| effect | model | what it does to a signal |
|---|---|---|
| small speaker | 300 Hz high-pass | nothing useful below ~500 Hz |
| room | direct sound + 6 early reflections + an exponentially decaying tail | every sound arrives many times, over 100s of ms |
| clocks | the receiver resamples by (1 + ppm) | a 200 ppm offset slips 1 sample every 5000 |
| noise | pink noise at a set in-band SNR | |
| mic | 500 Hz high-pass, 16-bit samples (the board tests also run the real PDM path: delta-sigma bits, CIC, FIR) | |

Three rooms: **near** (0.3 m, reverb time RT60 0.3 s, direct sound 12 dB louder than the echo,
"DRR +12"), **desk** (1 m, 0.4 s, DRR +4), **room** (2.5 m, 0.6 s, DRR -2: the echo is louder
than the direct sound).

The room is the key fact. A reverb time of 0.4 s means a sound is still audible 0.4 s later. Any
scheme that sends symbols faster than that hears each symbol smeared over the next ones
(intersymbol interference).

## 32.2 Modulation: OFDM

Two classic answers to echo:

- **Slow single tone (FSK).** Each symbol is long, echoes mostly land inside it. Simple, robust,
  but slow: tens of bits a second.
- **Many slow tones at once (OFDM).** Split the band into many narrow carriers, each running a
  slow symbol, and send them all at the same time. Each carrier sees an almost flat channel
  (one gain and phase), and the total rate is the sum.

The modem uses OFDM. One symbol is a 512-sample block in which each of 40 carriers is a cosine
with a whole number of cycles (bins 12..51 of a 512-point FFT at 48.8 kHz: 1.14 to 4.86 kHz,
95.4 Hz apart). Because each carrier fits a whole number of cycles in the block, an FFT of the
block separates them perfectly: carrier *k* lands in bin *k* only.

**Cyclic prefix.** Before each block the transmitter repeats its last 128 samples (2.6 ms). The
receiver throws the prefix away. Echo shorter than the prefix then only rotates and scales each
carrier, it doesn't leak between symbols. Echo *longer* than the prefix does leak, and in a room
that is most of it. Section 32.7 shows what that costs.

**Differential QPSK.** Each carrier carries 2 bits a symbol as a phase *step* from its previous
symbol: 45, 135, 225 or 315 degrees (Gray coded). The receiver compares each carrier with the same
carrier one symbol earlier: z = Y·conj(Y_prev). The room's unknown phase on that carrier cancels,
so no channel estimate is needed, and a small clock offset (a slowly turning phase) mostly cancels
too. The cost is ~2-3 dB versus coherent QPSK (the previous symbol is as noisy as this one).

**No IFFT on the TX side.** The transmitter just adds 40 cosines read from a 512-entry table at
indices k·n + phase (`am_tx.sv`). That is 40 table reads and adds per sample, with 2048 clocks per
sample available. The cyclic prefix is free: it is the same sum at n = 384..511.

**Out of the jack.** The board's audio output is one pin (AUD_PWM) into a low-pass filter. A
second-order delta-sigma modulator at 1.56 MHz turns each 16-bit sample into a bit stream whose
quantization noise is pushed far above the audio band (`am_tx.sv`, model `delta_sigma`).

## 32.3 Finding a frame: Schmidl-Cox

A frame is: preamble | reference | 3 header symbols | payload symbols.

The preamble uses only the even carriers. A signal made of only even bins repeats itself every
256 samples, so the preamble's 512-sample body is two equal halves. The detector
(Schmidl & Cox, 1997) runs on every sample:

    P += x[n-256] (x[n] - x[n-512])          correlation of the signal with itself 256 back
    R += (x[n] - x[n-256]) (x[n] + x[n-256]) energy of the same window

Noise doesn't repeat, so P/R stays small; the preamble makes P/R near 1. A frame is there while
16 P >= 6 R and R is above a floor. P/R stays high for a *plateau* about 450 samples long (the
cyclic prefix also repeats), so the receiver takes the middle of the plateau as its timing. That
needs no multiplication per sample beyond two products, and it is immune to the room's gain and
to the clock offset.

From the plateau's middle the receiver knows where every later symbol starts: 640 samples apart.
It starts each FFT window 48 samples early, inside the prefix, so that timing errors either way
stay within the prefix.

## 32.4 A false-frame problem, and a frame check

The sweep with babble noise (a recorded-voice-like signal with a 190 Hz pitch) found 174 false
frames in 30 seconds. A voiced sound is periodic; a pitch period near 256 samples (190 Hz at
48.8 kHz) repeats itself every 256 samples just like the preamble.

The fix uses what a voice cannot know: the preamble's carriers have fixed, pseudo-random phases.
After detection the receiver FFTs the preamble window and the reference window, multiplies each
even carrier's reference value by the conjugate of its preamble value, rotates each by the phase
step it should have, and adds them up. For a real frame the 20 rotated values line up (sum close
to the sum of their sizes); for a voice they point anywhere. Pass if 5·ΣRe >= 2·Σ|z|. The
reference phases were chosen by search so that a voice-like linear phase ramp scores as low as
possible (`ref_phases`, `impostor_score`). Frames that fail are dropped and the detector resumes
right after them.

## 32.5 Error correction: three layers

1. **CRC.** The header (length, mode) has a CRC-8; the payload has a CRC-16. They don't correct
   anything; they say when to print `?` instead of garbage.
2. **Convolutional code, soft Viterbi.** Every data bit makes two coded bits from the last 7
   bits (K=7, generators 133/171 octal, the code of 802.11 and space links). The receiver doesn't
   decide bits first: each coded bit arrives as a *soft* number -7..+7 (how sure it is), and the
   Viterbi decoder finds the one sequence of 64-state encoder moves that best explains all of
   them. Soft decisions are worth ~2 dB over deciding each bit first; the code itself gains several dB
more over sending the bits uncoded.
3. **Repetition across carriers (modes).** Mode m sends every coded bit on 1, 2, 4 or 8 carriers
   spread across the band (an interleaver: coded bit q lands on carrier position 33q mod 80, so
   neighbours in the code are far apart in frequency). The receiver adds the copies' soft values
   before the Viterbi decoder. A fade on a few carriers (a room's echoes cancel some frequencies)
   then rarely hits every copy.

The data are scrambled (the 802.11 7-bit LFSR) first so that a message of all zeros doesn't send
the same phase step on every carrier.

**The Viterbi decoder in RTL** (`am_vit.sv`): 64 states, add-compare-select two states a clock
(2-stage pipeline), path metrics 14 bits wide and allowed to wrap (only differences matter, and
the difference stays below 2^13), one 64-bit decision word per data bit in a block RAM, then a
traceback from state 0 (the encoder is flushed with 6 zeros). About 35 clocks per bit forward
and 2 back, so a whole 128-byte message decodes in well under a millisecond, less than one symbol.

## 32.6 The receiver's pipeline in RTL

`am_rx.sv` runs one symbol at a time from a 4096-sample ring buffer:

| step | what | clocks |
|---|---|---|
| load | 512 samples from the ring into the FFT | 514 |
| FFT | `spectro/rtl/sp_fft.sv`, reused as is | 5192 |
| scale | one block shift so the biggest carrier uses 16 bits | 80 |
| demod | z = Y·conj(Y_prev) per carrier, sum of \|z\| for the soft scale | ~45 |
| soft bits | z >> scale, clamp to ±7, add to its copy's sum | ~85 |
| store | soft values into the Viterbi input RAM | ≤80 |

About 6000 clocks for a symbol that lasts 1.3 million clocks: the hardware is idle 99.5% of the
time. That made it easy to keep everything single-ported and narrow. Timing was the real work:
the open-source estimate first showed a 14 ns path (the demod's multiply-add into a 9-bit address
decode); pipelining the passes and moving the per-carrier stores into distributed RAM got the
estimate to 8.8 ns. But nextpnr still said 49 MHz, and the two disagreed for a reason: two
comparisons against a constant multiple (the detector's 16 P >= 6 R and the frame check's
5 C >= 2 A) were written as multiplies, and Yosys built each from two cascaded DSP slices with
no registers, feeding the state machines' clock enables. depth.py doesn't time a DSP's
internals properly, so it missed them. Rewritten as shifts and adds into a flop (hit is
registered with the detector's step, the frame check got one more state), with the soft-bit
sum's read and add split over two clocks, the frame check's rotation flattened to one adder,
and the detector's multiplier inputs registered, nextpnr says 81-82 MHz (it reads 30-45% slow
here, guide 31) and depth.py 7.0 ns for the modem's worst path. The lesson: when two estimators disagree by 2x, read the path, not the
number. Vivado will have the last word.

## 32.7 Results (simulation only)

From `modem/model/mer.py`, 50 random 32-byte messages per point, random clock offset ±200 ppm,
bit-exact model through the simulated air (full tables: [modem/docs/mer.md](../../modem/docs/mer.md)).

![Message error rate against SNR in the three simulated rooms, one line per mode](../../modem/docs/img/mer.png)

Lowest in-band SNR at which at most 2% of messages failed (of 0, 5, 10, 15, 20, 30 dB). With 50
trials a point, "0 of 50 failed" only says the true rate is likely below ~6%, and neighbouring
modes that differ by a few trials (desk at 5 dB: 12% vs 18%) are within the noise:

| room | mode 0 (3052 bit/s) | mode 1 (1526) | mode 2 (763) | mode 3 (381) |
|---|---|---|---|---|
| near, 0.3 m, DRR +12 dB | 10 dB | 5 dB | 5 dB | 5 dB |
| desk, 1 m, DRR +4 dB | never (32% fail at 30 dB) | 10 dB | 10 dB | 10 dB |
| room, 2.5 m, DRR -2 dB | never (100%) | never (100%) | never (100%) | never (34% fail at 30 dB) |

Clock offset (128-byte messages, 20 dB): mode 3 near never failed up to ±1000 ppm; mode 1 on the
desk failed 0% at 0 ppm and 1-5% from ±100 to ±1000 ppm. A PC sound card is typically within
±100 ppm.

False frames in 20 minutes of each noise with no modem signal at all: pink 2 detections, white 0;
four overlapping voiced talkers 16 288 detections, of which 579 passed the frame check and **none**
passed the header's CRC-8. A random header passes the CRC-8 and the length check 1 time in 512, so about one
false header every ~20 minutes of that babble is expected; seeing none in 20 minutes is luck, not
a guarantee. Across all 4800 trials no wrong message was ever delivered with a good
CRC. (That is consistent with the CRC-16, whose miss rate on a garbled frame is
about 1 in 65 536; 4800 trials could not show a rate that low.)

What it shows:

- **Echo sets a ceiling.** The echo that arrives after the cyclic prefix is interference that
  grows with the signal. Measured signal-to-interference ratio is about DRR + 1 dB: ~13 dB near,
  ~5 dB on a desk, ~-1 dB across a room, whatever the volume. A longer prefix barely helps,
  because a 0.4 s reverb tail is 100x longer than any sensible prefix.
- **Repetition buys it back**, at the cost of speed: each doubling adds up to ~3 dB of combining
  gain and more frequency diversity. But only where decoding is the limit. At 0-5 dB SNR nearly
  every mode 2 and mode 3 failure is a frame that was never detected (the preamble is the same in
  every mode; `mer.json` keeps detected/header/ok per trial), so mode 3 is no better than mode 2
  there. Mode 3 pays off in the echoey room, where reverb rather than noise breaks the data
  symbols. Its header is still sent with 4 copies, but the header's 30 bits rarely fail.
- Clock offset costs little at these lengths, because the differential phase only compares
  neighbouring symbols; the few-percent loss on long messages at high offset comes from the
  timing drifting toward the edge of the cyclic prefix (the receiver doesn't track it).
- The detector fires ~14 times a second on overlapping voices. Each false trigger occupies the
  receiver for one or two symbols, so a real frame that starts during one can be missed. That
  is not in the sweep above.

## 32.8 What's left

- Vivado timing and size; then the board: does the mic hear the speaker, at what volume, which
  clock half (SW15).
- Better modulation for echo: a channel estimate per carrier with pilots, or a longer symbol
  (1024 points: 21 ms, twice the prefix) in the slow modes.
- A phone app or web page as the other end (the WAV path in `host/am_pc.py` is a start).

## Try this

1. `cd modem/model && python3 -c "import ammodel as M; print(M.rx(M.tx(b'hi', 0))[0]['data'])"` sends
   and receives a message with no channel at all.
2. In `channel.py`, give the desk room DRR +12 and rerun `mer.py --trials 5`: watch mode 0 start
   working.
3. Set `THR = 4` in `ammodel.py` and count babble false frames: why do more get through to the
   frame check?
