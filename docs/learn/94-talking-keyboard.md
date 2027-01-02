# 94. A talking keyboard: text to speech with no CPU

`tts/` turns the Nexys A7 into a machine that reads aloud. Type on a USB keyboard plugged into the
board (or send text from a PC terminal over the USB cable) and it speaks what you typed on the audio
jack. The VGA screen shows what you typed, the sounds (**phonemes**) it decided to say, with the one
being spoken lit up, and a scrolling chart of the voice's pitch and its three main resonances.

There is no processor anywhere: every step from a key to a loudspeaker voltage is a state machine,
a ROM or a multiplier in the fabric, and the whole chain is checked against a Python model that
produces the same audio samples bit for bit.

What you'll meet:

- why English spelling needs a **dictionary and a set of rules**, and how to *learn* the rules from
  a public pronunciation dictionary (CMUdict) as a decision tree that fits in 40 block RAMs
- **numbers** read as words ("2027" → "two thousand twenty seven") and **spelling** mode
- **prosody**: how long each sound lasts, where the voice goes up and down, and why a question rises
- a **formant synthesizer**: a buzz for the vocal folds, a hiss for air, and a handful of resonators
  that shape them into vowels and consonants, all run by a tiny microprogram on one multiplier
- **resampling** 16 kHz speech to 48.8 kHz and a **delta-sigma** output on one pin (from guide 53)
- measuring honestly: pronunciation on words the system never saw, and intelligibility scored by an
  independent speech recognizer, side by side with eSpeak NG

![the VGA screen from the RTL's own pins at the end of the board test: the title and status row (mode, speed, pitch, words said, words that needed the rules), what was typed, the phonemes of the last phrase (cyan from the dictionary, yellow from the rules) and the pitch (yellow) and formant (red, green, blue) chart](img/94-screen.png)

## 94.1 The chain

```
USB keyboard --(board's PIC24: PS/2)--> sy_ps2 -> tt_kbd (scan codes -> ASCII) --+
USB-UART (115,200 8N1) -------------------------> tt_uart_rx -------------------+-> tt_edit (line editor)
                                                                                      |
          tt_front: words -> phonemes (dictionary search, letter-to-sound tree, numbers) <-+
                 | phrase RAM (512 tokens) + a queue of phrases                  +-> tt_con (text RAM) -> tt_vga
          tt_prosody: a frame every 4.92 ms: durations, pitch, smoothed targets ---+-> chart RAM ------^
                 | 17 numbers a frame
          tt_coef: frame -> resonator coefficients (cos and exp tables, one multiplier)
          tt_dsp: 80 samples a frame at 16,276 Hz (a 74-instruction microprogram, one 24x18 multiplier)
          tt_up: x3 to 48.8 kHz -> sy_out (synth's interpolator + 2nd-order delta-sigma) -> audio jack
```

Everything runs on the 100 MHz board clock. The audio rate is 100 MHz / 6144 = 16,276 Hz, so a
sample has 6144 clocks; the sample engine needs about 400 of them.

## 94.2 From letters to sounds

English spelling is famously irregular: *though, through, tough, cough*. Text-to-speech systems
handle it in two layers: a **dictionary** of words whose pronunciation you just store, and **rules**
for everything else.

**The rules, learned.** [CMUdict](https://github.com/cmusphinx/cmudict) (BSD licence, copied in
`tts/LICENSE-cmudict`) lists about 125,000 English words (133,000 pronunciations) with their pronunciations in 39 phonemes (the
ARPAbet: `HH AH0 L OW1` for *hello*, the digit being the vowel's stress). `model/lts.py` first
**aligns** letters to phonemes (each letter makes 0, 1 or 2 phonemes; an EM loop learns which pairs
go together) and then grows a **decision tree**: to pronounce a letter, look at it, then at the
letter after, the letter before, two after, and so on; stop as soon as the context decides. The tree
is pruned so a branch only stays if it fixes at least two training letters. The shipped tree has
40,419 nodes of 36 bits each; `tt_front` walks it one level a clock, searching a node's children
(sorted by letter) for the next context letter.

A tree picks each letter's phonemes on its own, so the result can have no stressed vowel or two.
A last pass (`lts.fix_stress`, the same in RTL) keeps exactly one primary stress.

**The dictionary.** 2048 entries: 99 function words (*the, of, and*: flagged so they don't get
pitch accents), the number words, the letter names for spelling, and then the most frequent words
of 14 public-domain books (NLTK's Gutenberg selection) *that the tree gets wrong*. A word the tree
already says right doesn't need an entry. `tt_front` finds a word with a binary search: 11 probes,
each comparing the word with an entry's key byte by byte from a 32 KB ROM.

Then the rest of the front end: a single letter other than *a* and *I* is said as its name ("x" →
"ex"); up to four digits are read as a number, longer ones digit by digit; `, ; :` end a phrase with
a comma's tune, `. ! Enter` a statement's, `?` a question's. A phrase longer than 128 phonemes is cut.
Spelling mode (SW1) says each letter key's name as you press it.

## 94.3 Prosody: how long and how high

Speech isn't a string of equal beeps. `tt_prosody` turns each phoneme into one to three **segments**
(a stop like *t* is silence, a burst and aspiration) from a table, and for each 4.92 ms frame
computes targets for 17 parameters: voicing, aspiration and frication amplitudes, three formant
frequencies and bandwidths, the nasal zero, five parallel-branch amplitudes and the pitch.

- **Durations** (in 8ths): a stressed vowel ×8/8, secondary ×6/8, unstressed ×4/8; a vowel before a
  voiced consonant (*bead* vs *beat*) ×5/4; the last syllable of a phrase ×12/8; the speed switches
  scale it all; a comma pauses 150 ms, a full stop 300 ms.
- **Pitch** declines slowly through a phrase (0.25 Hz a frame) from the pitch switch's top note to
  30 Hz below it. Stressed vowels of content words get an accent (+20 Hz). The last accent (the
  **nucleus**) gets +18 Hz and then the tune of the phrase: down 20 Hz for a statement, up 8 for a
  comma (more to come), and for a question a rise of 10 Hz plus 3 Hz a frame up to 70 Hz.
- **Smoothing**: each parameter moves a fraction of the way to its target each frame
  (`x += (t − x) >> r`; formants r = 2, amplitudes jump), so vowels glide into each other.

Like everything here, these numbers were chosen by listening to the model and by the recognizer
score in 94.6, not from a textbook; a real system tunes hundreds of them.

## 94.4 A formant synthesizer in one multiplier

The voice is a **source-filter** model. The source is either a buzz (a Rosenberg glottal pulse
shape from a 256-entry table, read at the pitch rate) or noise (a 32-bit xorshift). The filter is a
set of **resonators**, each a two-pole filter `y[n] = A·x[n] + B·y[n−1] + C·y[n−2]` whose centre
frequency F and bandwidth BW give `C = −exp(−2πBW/Fs)`, `B = 2·exp(−πBW/Fs)·cos(2πF/Fs)`, `A = 1−B−C`.

- the **cascade** branch (vowels, nasals): a nasal zero and nasal pole, then F1..F5 in a row
- the **parallel** branch (fricatives, bursts): F2..F6 side by side, each with its own gain and the
  alternating signs that keep their sum from cancelling

`tt_coef` turns each frame into the resonators' coefficients and gains with quarter-wave cosine and exp tables (one 19×19
multiplier, 13 steps a resonator) into the idle half of a double-buffered bank; the banks swap at the
frame boundary. `tt_dsp` then runs a **74-instruction microprogram** per sample (multiply-accumulate,
store with round and saturate, move, output) on a 32-entry register file with one 24×18 multiplier:
five clocks an instruction, ~370 clocks a sample out of 6144. The program is generated by
`model/gen.py` from the same list the Python model executes, so the two can't drift apart.

`tt_up` raises the rate ×3 with a 48-tap polyphase low-pass (7.2 kHz), and synth's `sy_out` (guide
53) interpolates ×32 and drives the jack's pin with a second-order delta-sigma modulator.

## 94.5 The screen

80 × 18 text cells (the 8 × 8 font, rows doubled) above a 640 × 192 chart. `tt_con` owns the text RAM:
after reset it copies a template, then echoes typed keys (with scrolling), fills the phoneme panel
when a phrase starts and rewrites the status row every frame (numbers through a small double-dabble).
`tt_vga` reads cells and the chart RAM (one 28-bit column per frame: F1..F3, pitch, voiced) and draws a
pixel every fourth clock; the phoneme being spoken is drawn inverted.

## 94.6 Checks

| check | what it shows |
|---|---|
| `make -C tts test` (15) | the synthesizer sample for sample, its 48.8 kHz stream; the frame engine frame for frame (statement, question, every phoneme, a long phrase, speed and pitch switches, Esc); the front end token for token (numbers, spelling, the ring full, 300 random CMUdict words and junk) |
| `make -C tts board` | the whole board from its pins: a sentence over the UART pin, a question on the PS/2 pins with a backspace, a switch change: editor bytes and screen operations, phrases, every frame and sample, the audio pin, and a whole VGA frame, all against the models; the bench also follows HS and VS at the pins from power-up (800 x 525 timing, pulse widths, no colour in blanking) and checks every pixel sits where the syncs put it |
| `make -C formal tt_edit` | the line editor for any input (below) |
| `make -C tts eval` | the measurements in 94.7 |

**The proof.** `formal/tt_edit` checks by k-induction, for any keys at any rate, any switches, a
front end that reads whenever it likes and a screen that answers whenever it likes: the FIFO counts
and pointers agree and stay in bounds; a byte the front end reads is the one written to that slot,
*after* the write landed (the FIFO's write is a clock late so it fits in LUT RAM, see below); the
pending word never grows past its 40 keys; a screen operation is held until answered and dropped the
clock after; abort is one clock. `formal/mutate.py` plants 4 bugs and the proof catches all of them.

Found during the work, in simulation against the models:

- the screen handshake: the editor drops its request the clock *after* the screen's answer, so the
  screen saw every typed character twice ("HHii") until it learned to ignore the request for that
  clock (the proof now checks both sides of the rule)
- the chart's grid line at 5 kHz was also drawn at the top of the chart: a 7-bit row number wrapped
- the first resonators started at 0 Hz and 0 bandwidth, which is a marginally unstable filter: loud
  noise in silence until the tracks got going (they now start at rest values, and every formant and
  bandwidth has a floor)
- a nasal coefficient overflowed 18 bits at Q10 (now Q9), the 48.8 kHz interpolator's first version
  summed the wrong taps, the pitch track reset to the switch's pitch instead of 125 Hz
- two arrays written in a process with an asynchronous reset (the output FIFO and the phoneme
  positions) would have become 3,400 flip-flops in Vivado (see guide 31's blind spot): their writes
  moved to processes of their own. An independent review found four more the open-source estimate
  had counted as LUT RAM (the key FIFO and the pending word in tt_edit, the word's letters and the
  phrase queue in tt_front, about 850 bits that Vivado would have made flip-flops); their writes are
  now decoded in processes without a reset too
- the testbenches counted DUT outputs at the very first clock edge, before the asynchronous reset had
  taken effect, when Verilator's random start values are showing: a random `q_pop` or `in_take`
  skipped the first phrase or byte, so whether a test passed depended on the Verilator build's random
  values. Every bench now ignores its DUT's outputs while reset is held
- the board test took its VGA frame by the picture's own pixel counters and never looked at HS and VS.
  Following the sync pins from power-up showed one spurious VS/HS pulse right after reset (the sync
  pipeline's three stages weren't initialized); they now start idle, and the bench checks the sync
  timing and where each pixel lands for every frame of the run

## 94.7 What it reaches

From `tts/results.md` (the bit-exact model, so the board's own audio). Nothing was run on a board.

**Pronunciation of words it has never seen.** The tree trained *without* a held-out 10 % of CMUdict
(a fixed hash of the word decides), scored on the 12,269 held-out words that are not in the
dictionary: **49.3 %** of words exactly right with stress, **56.8 %** ignoring stress, and a phoneme
error rate of **9.7 %**. So roughly every other unfamiliar word comes out wrong somewhere, usually
one sound (a vowel's quality or where the stress falls). Caveat: the letter-phoneme alignment was
estimated on all of CMUdict; the tree itself never saw the held-out words.

**Running text.** On 249k words of four books that took no part in choosing the dictionary, 98.5 %
of tokens come out exactly as CMUdict says (62 % are dictionary hits; the tree alone gets 57.8 %).
That number flatters: the shipped tree was trained on every CMUdict word, so the running-text words
it handles were in its training data. The held-out number above is the honest one for new words.

**Intelligibility.** Whisper tiny.en (an independent open speech recognizer, run with sherpa-onnx)
transcribed 100 sentences from *Alice* and *Sense and Sensibility* spoken by this design and by
eSpeak NG 1.51:

| | word error rate |
|---|---|
| this design (16 kHz, default switches) | **54.6 %** |
| eSpeak NG, en-us | **36.0 %** |

**The gap is real: the recognizer gets about half again as many of our words wrong as eSpeak's.**
eSpeak is a mature system with thousands of hand-written rules, a large dictionary and a voice tuned
for years; this one fits its rules in 40 block RAMs, has one segment table and simple prosody, and
was tuned on 30 sentences. A small recognizer is also harsh on any synthetic voice (isolated rare
words fail 97 % vs 91 % for eSpeak; those words were in the shipped tree's training data, so
that row is about the voice and the recognizer, not about guessing new words), and no human listening test was done.

**Size and speed** (`make -C tts est`, the open-source flow of guide 31; estimates, not Vivado):
about 5.3k LUTs (+200 as LUT RAM), 3.8k flip-flops, 7 DSPs, 43 RAMB36 + 20 RAMB18 (the tree alone is
40 of them), so roughly 8 % of the LUTs and 40 % of the block RAM of the XC7A100T. The first estimate
was a logic depth of 10.7 ns and 50-55 MHz in nextpnr. Seven paths were split, each checked to stay bit
exact:

- the ×3 interpolator did tap index → multiply → accumulate → round → saturate in one clock: now a
  four-stage pipeline (its outputs are ready ~150 clocks after the sample, long before their ticks)
- the sample engine's round-and-saturate after the accumulator: three registered steps while the next
  instruction is fetched and multiplied
- the pitch target (declination line, floor, question rise) and the duration products (two multiplies
  in a row, then a third and a compare): one multiply a clock
- the coefficient engine's 19 × 19 multiplier took two DSPs in a row: cos and sin reach exactly 1.0
  (2^17), so they go on the DSP's 25-bit side and every other operand fits the 18-bit side
- the stress pass's 40-way read of the word's phonemes and the screen's phoneme-name lookup: registered
  a clock before they're used

After that: worst logic depth 8.1 ns (the front end's ring count), nextpnr 80-88 MHz over three
seeds. For comparison, synth/ (guide 53) showed 80-84 MHz in nextpnr and met 100 MHz in Vivado; nextpnr
has been 30-45 % pessimistic against Vivado here (guide 31). 100 MHz is likely but not shown: Vivado
wasn't run. Everything depends on the 100 MHz clock (the audio rate is clock / 6144, the UART and
pixel rates too), so if it doesn't close, the fix is another register, not a slower clock.

## 94.8 Try it

- `make -C tts demo` writes `tts/demo.wav` from the model: a short self-introduction.
- `python3 tts/host/tt_say.py --model "Your sentence here." --wav out.wav` says anything;
  `--speed 12 --pitch 200`, `--spell`, `--word` as the switches.
- With a board (`tts/scripts/build.tcl` in Vivado): a USB keyboard in the USB host port, headphones in
  the jack, a VGA monitor. Type, and press Enter (or `.`/`?`) to hear the sentence. SW0 speaks each
  word as it ends, SW1 spells, SW3..2 speed, SW5..4 pitch. Esc stops. Or
  `python3 tts/host/tt_say.py COM6 "Hello from the PC."` over the USB cable.
- Type a word it mispronounces, then add it to the dictionary: `build_dict` in `model/tables.py`
  takes the most frequent wrong words; put yours in `FUNCTION_WORDS`-style forced entries,
  `make -C tts gen`, rebuild. Which words would *you* spend the 2048 entries on?
- Change `GAIN` in `model/tables.py` to 1: the tree gets 3.5x bigger and 4 points better on held-out
  words. Does it still fit?
