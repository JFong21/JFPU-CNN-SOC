# 53. A music synthesizer in hardware

Plug a USB keyboard into the Nexys A7, plug headphones or a speaker into its audio jack, and play.
This guide builds a 16-voice synthesizer in RTL and explains each piece: how a key press reaches
the FPGA, how a number becomes a pitch, why the obvious sawtooth sounds wrong at high notes and how
to fix it cheaply, FM synthesis, envelopes, a resonant filter, sharing 16 voices with one
multiplier, and getting clean sound out of a single pin. It also draws what you play as a
spectrogram on a VGA monitor, reusing the live spectrogram's engine (`spectro/`).

Files: `synth/` ([README](../../synth/README.md)). The spec of truth is `synth/model/symodel.py`;
the RTL matches it bit for bit. **Everything here is from simulation.** Vivado has not been run and
nothing has been tried on the board; size and timing are open-source estimates (guide 31).

```
 USB keyboard ─ PIC24 USB host on the board ─ PS/2 lines (F4, B2)
   ─ sy_ps2 (frames) ─ sy_keys (scan codes -> note on/off) ─┐
   SW[15:0] ────────────────────────────────────────────────┴ sy_engine: 16 voices, 48.8 kHz
        voice: oscillator ─ filter ─ x envelope ─ sum ─ volume ─ clamp ─ sample
   sample ─ sy_out: interpolate x32, 2nd-order delta-sigma at 1.56 MHz ─ AUD_PWM ─ jack
   sample ─ sp_engine (spectro/): FFT, scrolling picture ─ VGA
```

## 53.1 From a key to the FPGA

A USB keyboard speaks USB, which needs a host stack. The Nexys A7 solves that with a small
microcontroller (a PIC24) on the board: it is the USB host, and it presents the keyboard to the FPGA
as an old **PS/2 keyboard** on two wires (Digilent reference manual, "USB HID Host"):

- Both lines are **open drain**: idle high through a pull-up, the keyboard pulls them low. The
  FPGA's internal pull-ups must be on (`PULLUP true` in the XDC).
- Each byte is an **11-bit frame**: start bit 0, 8 data bits LSB first, odd parity, stop bit 1. The
  keyboard makes the clock (10..30 kHz) and the data is valid on its **falling edge**.
- Keys send **scan codes** (set 2). Pressing Z sends `1A`; releasing it sends `F0 1A` ("break").
  Arrows are "extended" keys: `E0 6B` is left. A held key **repeats** its press code about ten
  times a second (typematic), which a synth must ignore or every held note would restart.

`sy_ps2.sv` synchronizes both lines (two flops), then filters the clock: it only believes a new
level after 8 samples in a row, one every 16 clocks (1.28 us). The PS/2 clock's edges are slow
(a pull-up charging a cable), and a glitch near the threshold could look like an extra edge; one
extra edge would shift every following frame by a bit. For the same reason a frame that stops
half way is abandoned after 328 us of silence. Frames with a bad start, stop or parity bit, and
frames cut short, are dropped and flagged (`err`).

`sy_keys.sv` turns bytes into events. Two rows of the keyboard are laid out like a piano (Z S X D C V
G B H N J M ... from C; Q 2 W 3 E R 5 T 6 Y 7 U ... from the next C). A table maps each scan code to
a key number; a "held" bit per key stops the repeats; space is a sustain pedal, Esc releases
everything, and left/right arrows move the keyboard by an octave.

A lost byte can hang a note: if the `F0` of a release is lost, the key code that follows looks
like one more typematic repeat of a held key, so the note keeps sounding. Two rules keep that
small: Esc also forgets which keys are held, so after Esc the stuck key plays again on its next
press; and a lost frame (`err`) drops a pending `E0`/`F0`, so a release whose key code was lost
can't turn the *next* key press into a release.

## 53.2 A number that is a pitch: the phase accumulator

Every voice keeps a 32-bit **phase**: one full cycle of the waveform is 2^32. Each sample it adds a
fixed **increment**: `phase += inc`. If the sample rate is FS = 100 MHz / 2048 = 48,828 Hz, a note
of frequency f needs `inc = f / FS * 2^32`. A4 (440 Hz) is `inc = 38,702,176`. The phase wraps around
by itself (it's just 32-bit overflow), so this costs one adder per voice and nothing else.

How accurate is that? Rounding inc to an integer moves the pitch by at most 1/inc of itself. For
the lowest piano key that's 3 parts in 10 million: the worst note of the 88 is off by **0.0003
cents** (a cent is 1/100 of a semitone; a trained ear hears about 5). The board's crystal
(tens of ppm) is a hundred times worse than the table. All 128 increments sit in a ROM
(`mem/sy_note.hex`, written by `model/gen.py`), and so does a reciprocal used in the next section.

## 53.3 Waveforms, and why a plain sawtooth sounds wrong

From the phase t (0..1) the shapes are one line each: a saw is `2t - 1`, a square is +1 for half a
cycle and -1 for the other, a triangle folds the saw. A sine reads a 4096-entry table and
**interpolates** between neighbours (two ROM ports and one multiply), so its own distortion is far
below anything you could hear (THD+N of the samples: 92.6 dB).

The problem is the saw's jump. A perfect jump contains harmonics at every multiple of the note,
forever. A digital signal can only hold frequencies below FS/2 = 24.4 kHz; everything above
**folds back** (aliases) to a frequency that has nothing to do with the note. Play C7 (2093 Hz) with
the plain saw (SW15 up): harmonic 12 is at 25.1 kHz and comes back at 23.6 kHz, harmonic 13 at
21.5 kHz... and those reflections land between the real harmonics, a metallic, out-of-tune hiss
that moves the wrong way when you bend the pitch. The top picture of
[quality.md](../../synth/docs/quality.md) shows it.

The fix used here is **PolyBLEP** (polynomial band-limited step): keep the cheap saw, but round off
the jump over one sample on each side with a small polynomial correction. Let `dt = inc` (the phase
step of one sample). Near the wrap:

```
  if t < dt:          x = t / dt         saw += (1 - x)^2      (just after the jump)
  if t > 1 - dt:      x = (1 - t) / dt   saw -= (1 - x)^2      (just before it)
```

Everywhere else the saw is untouched. The division `t / dt` would need a divider; instead the note
ROM stores a reciprocal of each note's increment, so `x = ((d >> sh) * rcp) >> 17`: one shift and
one multiply (`sy_engine.sv`, states `S_SAW*`). A square is the difference of two corrected saws half
a cycle apart, so it gets both corrections for free.

Measured on the model (which the RTL matches bit for bit), aliasing power relative to the
harmonics drops by about 20 dB: from -13.7 to -33.3 dB for C7 and from -10.1 to -28.5 dB at the
top note C8. That's the whole trick of cheap "virtual analog" synths. The triangle is left plain:
its harmonics fall 12 dB per octave (the saw's fall 6), so its aliases start much quieter.

## 53.4 FM: two sines, many sounds

Frequency modulation (John Chowning, 1973) makes bells and electric pianos from two sines: a
**modulator** sine wobbles the phase of the **carrier**:

```
  out = sin(phase + I * sin(phase2))       phase2 runs at ratio x the note
```

The ratio decides which partials appear (1:1 gives all harmonics, like a reed; 3.5:1 gives
inharmonic partials, a bell); the index I decides how many (0 is a pure sine, bigger is brighter).
Here I follows the voice's envelope, so a note starts bright and mellows as it dies, the way a
struck or plucked instrument does. Waveforms 5..7 are e-piano (1:1, I up to 1.5), bell (3.5:1, I up
to 3) and metal (1.414:1, I up to 2.5). It costs a second phase accumulator per voice and four
multiplies.

## 53.5 Envelopes

A note's loudness over time is its **envelope**: attack (rise), decay (fall to a sustain level
while the key is held), release (fall to silence after the key comes up): ADSR. Each voice keeps a
24-bit level. The attack adds a constant each sample (a straight line); decay and release move
1/2^k of the remaining distance each sample, which is an **exponential**, the shape real sounds
decay with, and costs only a shift (`L -= (L >> k) + 1`; the `+ 1` makes it actually arrive).
SW4..3 pick organ (2 ms attack, full sustain), pluck (1 ms, decays with a 0.34 s time constant),
pad (0.4 s attack, 70% sustain, 0.67 s release) or bell (0.5 ms attack, 1.34 s decay). A voice whose
level falls below -72 dB is free again.

## 53.6 A resonant filter

A synth's character mostly comes from a low-pass filter on a bright waveform. This one is the
**Chamberlin state-variable filter**, two integrators in a loop, per voice:

```
  low  += f * band
  high  = x - low - q * band
  band += f * high               output: low
```

`f = 2 sin(pi fc / FS)` sets the cutoff, `q` sets the damping: q = 1.41 is flat, q = 0.25 rings
+10 dB at the cutoff (resonance). With SW11 on, the envelope adds to f, so each note opens the
filter and closes it as it decays: the classic "pluck" sweep in the middle of the demo. The
catch is stability: this filter only stays stable while f is below about 1.03 (for every q used),
so f is clamped at 0.9, which caps the cutoff near 7 kHz. That's why cutoff code 0 means
**bypass** rather than "7 kHz". The states are 22-bit and saturate instead of wrapping, and a test
drives the worst case (top cutoff, envelope fully open, most resonance, a full square) to show
they never reach the clamp.

## 53.7 Sixteen voices, one multiplier

At 100 MHz there are 2048 clocks per sample. A voice needs about 10 multiplies, so instead of 16
copies of the hardware, one engine visits the 16 voices in turn every sample (**time
multiplexing**). Each voice's state (note, key, phases, level, filter states: 148 bits) lives in a
16-entry LUT RAM; the engine loads a voice, runs it through a state machine, writes it back, adds
its output to the mix. One DSP48 does every multiply; its operands are set in one state and the
product comes out three states later through two registers (which Vivado can put inside the
DSP). Worst case, all 16 voices on FM with the filter and its envelope: **710 of the 2048 clocks**,
measured in the RTL test. There is room for about 40 voices.

Picking a voice for a new note (`S_SCAN`, 16 clocks): the same key's voice if it is still
sounding (retrigger), else a free one, else the quietest released one, else the quietest of all
(voice **stealing**). A stolen voice keeps its level and phase and attacks from there, so it doesn't
click. The sustain pedal marks released keys instead of releasing them, and lets them all go when
it comes up.

The mix is summed, shifted by the volume switches, and clamped to ±24575. Loud chords on loud
volume clip: the 7-segment display shows a `C` for 0.3 s. (The first render of the demo clipped
14,000 samples on "loud" until it was turned down: headroom is a real design decision.)

## 53.8 One pin to an audio jack

The board's audio output is one pin into a 4th-order analog low-pass filter. It is open drain:
drive 0 or let a pull-up raise it. So the FPGA must turn 16-bit samples into a fast 1-bit stream
whose average follows the sound. `sy_out.sv` does it in two steps:

1. **Interpolate.** The bit stream runs 32x faster than the samples. Holding each sample for 32
   steps (a staircase) leaves copies of the sound around 48.8 kHz, 97.7 kHz... A straight line from
   one sample to the next instead (one adder: add `(cur - prev)` each step) drops those copies from
   -18.9 dB to -37.4 dB at the pin before the analog filter even sees them.
2. **Delta-sigma.** The acoustic modem's 2nd-order modulator (guide 32): two integrators and a
   1-bit quantizer with feedback, one step every 64 clocks (1.5625 MHz). It pushes the
   quantization noise up out of the audio band.

Result, at the pin in 20 Hz..20 kHz: noise + distortion 63 dB below the largest sine it can carry,
about 10 bits. Not hi-fi, but clean for a headphone jack; each doubling of the modulator rate
would add ~15 dB, at the price of faster edges on an open-drain pin with a pull-up (the modem's
rate was kept). The board filter's cutoff isn't in Digilent's manual text; the tests assume a
Butterworth at 15 kHz, as the modem's did.

## 53.9 Checking it

The model is written first and is the specification: integers only, floor shifts, explicit clamps,
so it can be compared with the RTL exactly. Then (`make -C synth test`, 12 tests, ~3 min):

- **engine** against the model, every sample: all 8 waveforms x 4 envelopes with filter, resonance,
  filter envelope and volume settings; 20 notes into 16 voices (stealing, retrigger, pedal,
  panic); high notes with PolyBLEP on and off and clipping; all 16 voices on the slowest paths.
- **keyboard**: PS/2 waveforms at random clock rates, with glitches shorter than the filter, bad
  parity, frames cut short; bytes, errors and events must equal the model's.
- **audio out**: the pin's bits against the model, including held limits and full-scale noise.
- **board top**: key presses on the PS/2 pins with switch changes, all the way to the audio pin,
  bit exact; LEDs, the 7-segment digits and VGA sync checked.
- **floors**: the quality numbers above held to limits, the filter's worst case, generated files
  current, lint.

`make -C synth render` plays a 12.7 s tune through the whole board top in simulation (~15 min) and
writes the WAV from the audio pin's bits through the filter model; it is checked bit exact on the
way.

![demo spectrogram](../../synth/docs/img/demo_spectrogram.png)

## 53.10 Size and timing (estimates, no Vivado)

| | LUT | FF | DSP | RAMB36 | LUT RAM |
|---|---|---|---|---|---|
| synth alone (no spectrogram) | 2.4k | 1.3k | 1 | 2 | 25 RAM32M |
| board top with the spectrogram | 3.7k | 2.3k | 18 | 36 + 2 RAMB18 | 25 RAM32M |

Yosys counts (they read ~20% high, guide 31). Worst path by depth.py was 8.2 ns (`sy_out`'s
interpolator and modulator adders in series into the modulator bit). The review moved the
interpolator add and both `- fb` terms into registers that update between steps (the next step is
32 clocks away), so a step is now two adds; bit exact as before. Engine 7.6 ns after the multiplier got its second register (it was
9.7 ns, and the note-name divider by 12 for the display was 9.6 ns before it became a table).
nextpnr can't place the spectrogram's cascaded column RAM, so it routes the top without it: 82-86
MHz over 3 seeds, 80% of the worst path routing. nextpnr read 30-45% slow on earlier designs here,
so 100 MHz looks likely but is **not shown**; Vivado decides.

## 53.11 What's left

- Vivado: timing at 100 MHz, resources. Then the board: does the PIC24 pass every keyboard (some
  USB keyboards with hubs inside aren't supported), how loud is it, which settings sound good.
- More voices or more per voice: the engine uses 35% of its time.
- Pitch bend and velocity: a PS/2 keyboard has neither; a MIDI input (31,250 baud UART on a Pmod)
  would bring both, and the voice already takes any increment.
- A CPU: everything here is fixed function. Presets, sequencing or an arpeggiator would be natural
  firmware jobs on the SoC.

## Try this

1. Play C7 and higher with SW2..0 = saw and flip SW15: hear the aliasing come and go. Watch the
   spectrogram: the aliases are the lines that slant down when the harmonics go up.
2. Saw, pluck envelope, cutoff code 7, resonance 2, SW11 on: the filter sweep.
3. Hold a chord, press space, let go of the keys, play a melody over it, release space.
4. In the model, change `FM_RATIO` and `FM_INDEX`, run `make gen` and `make test`, and listen to
   your own bell with `make render`.
5. In `symodel.interp_ds`, replace the straight line with a staircase (`xs.append(np.full(32,
   cur))`) and run `make quality`: how much higher is the image of the 5 kHz tone?
