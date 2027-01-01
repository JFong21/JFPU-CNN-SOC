# 90. Which song is this? A song recognizer in hardware

`songid/` turns the Nexys A7 into a song recognizer, the kind of thing Shazam does on a phone.
Hold the board near a speaker (it has its own microphone) or send it a few seconds of audio over
Ethernet, and it says which song is playing and how far into the song the clip is, or that it
doesn't know the song. It knows the songs in a **library** the PC sends it over Ethernet, about 25
two-minute songs. A VGA monitor shows the sound as a scrolling picture of its frequencies with the
chosen peaks marked, a bar of votes for every song, and the winner's title. There is no CPU: an FFT,
a peak finder, a hash table in block RAM and a bank of counters do it all, about 100 times faster
than real time.

What you'll meet:

- why you can't recognize music by comparing the sound itself, and what survives noise, level and
  a room: the **peaks of a spectrogram**
- a **two-dimensional maximum filter** done as two one-dimensional ones, with a memory that
  remembers the last 32 frames
- **landmark hashes**: two peaks make a 19-bit key that doesn't care when the clip started
- a **hash table in block RAM**, built on the PC, sorted so the board only needs bucket ends
- the **offset vote**: how a histogram turns thousands of weak, mostly wrong matches into one sure
  answer, and tells you where in the song you are
- measuring a recognizer honestly: recognition against noise and clip length, **false matches** on
  songs it doesn't know, and where they come from
- a **formal proof** that found a real race in the network side, and a board test that found a
  missing header byte

The songs are made up: `songid/model/si_music.py` writes a song from a seed (tempo, key, scale,
chords, sections that repeat like a pop song's, a melody, pad, bass, drums, sometimes an arpeggio),
so nothing copyrighted is ever needed. The PC tool can also take your own WAV files.

![the VGA screen after a 7-second clip with noise: the song found at 1:01, 35 votes against 2](img/90-screen.png)

## 90.1 Why not compare the sound?

A recording of a song in a café is not the song. It is quieter or louder, it has people talking
over it, the room adds echoes, the phone's microphone cuts the bass. Compare the samples one by one
with the original and nothing matches. Compare the **spectrum** (how much of each frequency there
is, moment by moment) and it's closer, but still everything moves: the level, the noise floor, the
colour of the sound.

What survives is where the **loud spots** are. A strong note at 440 Hz stays the strongest thing
near 440 Hz at that moment, whatever the level, and mostly even with noise or echoes on top. So the
recognizer throws almost everything away and keeps only the **peaks** of the spectrogram: points in
time and frequency that are louder than everything around them. The peaks of a song, drawn as dots,
look like a star map, and the same stars show up in a noisy clip of it. This is the idea of Avery
Wang's 2003 paper on Shazam, and everything below follows from it.

## 90.2 From the microphone to 8 kHz

The board's MEMS microphone gives a **PDM** stream: one bit at 1.5625 MHz whose density of ones is
the sound. The beamformer (`beamformer/rtl/`, guide 11) already turns that into 16-bit samples: a
CIC filter divides the rate by 16, a FIR by 4 and a DC blocker removes the offset, giving
24.4 kHz. `si_dec3` divides by 3 more, to **8,138 Hz**: a 96-tap low-pass (cut at 3.55 kHz, 65 dB
down where anything could fold back) run one multiply a clock, since a sample comes only every
2,048 clocks.

Why so slow? Music's identity is in its notes, and almost all of them are between 100 Hz and
4 kHz. A lower rate means a 512-point FFT covers more time (63 ms), so the peaks are steadier, and
each frequency bin is 15.9 Hz wide, about a semitone at middle C. Clips from Ethernet come already
at 8,138 Hz.

## 90.3 The spectrogram

Every 256 samples (31.8 times a second) the engine takes the last 512, multiplies them by a Hann
window and runs spectro's FFT (`spectro/rtl/sp_fft.sv`, guide 41, 26-bit words so nothing
overflows). For each of the 256 bins it keeps **L = 8 log2(re² + im²)** in 9 bits: the leading one's
position times 8 plus the next three bits (`log2q`, the same as spectro's). A factor of 2 in power
is 8 steps, 3 dB. A log has two gifts here: the level of the whole clip becomes a constant added to
every L, and "louder than its neighbours" doesn't care about constants.

## 90.4 Peaks: a maximum filter in two directions

A **peak** at frame c, bin b: L[c][b] is the largest value within ±10 bins and ±12 frames (a
rectangle 21 bins by 25 frames, 330 Hz by 0.8 s), L is at least `thr` (160), and b is between 6 and
250 (95 Hz to 4 kHz). Ties need a rule the model and the RTL share: in frequency the lower bin wins;
in time, a peak must be larger than everything in the earlier frames and not smaller than anything
in the later ones, so of two equal values only the earlier counts. At most K = 3 peaks a frame,
the largest.

Comparing every cell with 525 neighbours would be slow. The rectangle splits into two lines: first
each frame's **frequency maximum** FM[t][b] = the largest L within ±10 bins of b, and a flag: is b
itself that largest? That costs 21 reads a bin, once, when the frame arrives (`FMX`, about 5,400
clocks), and the result goes into a ring memory holding the last 32 frames (8,192 x 10 bits).
Then a bin of the frame 12 frames back is a peak if its own flag is set and, at the same bin, the
12 FM values before it are smaller and the 12 after it aren't larger (`PKT`, 24 reads a bin). The
rectangle's maximum is the maximum of the column maxima: two cheap passes instead of one expensive
one. The peaks pass through a three-entry sorted list (largest first, lower bin on a tie), and go
out in rising bin order.

So the board finds peaks 12 frames (0.4 s) late, because it needs the frames after a peak to be
sure of it. A 5-second clip gives about 50 peaks: roughly 10 a second.

## 90.5 Pairs: landmarks that don't care when you started

A single peak says "bin 37 at some moment". Every song has bin 37 in it somewhere, and the moment
means nothing, since the clip could have started anywhere. Two peaks say much more:
**(f1, f2 - f1, t2 - t1)**: this frequency, then that one so many frames later. The frequency
difference and the time difference are the same wherever the clip starts, and together the three
numbers are rare.

`si_pair` keeps a ring of the peaks of the last 32 frames. Each new peak pairs with every ring
peak up to 31 bins away, oldest first, as long as that ring peak has been used fewer than 4 times
(the **fan-out**). The key packs f1 (8 bits), f2 - f1 + 31 (6 bits) and t2 - t1 - 1 (5 bits) into
**19 bits**; the pair goes to the matcher with t1, the time of its first peak. A 5-second clip makes
about 100 pairs.

## 90.6 The library: a hash table the PC builds

The PC fingerprints each song exactly as the board does (the same model) and stores every pair as
an **entry**: {song (5 bits), t1 (13 bits), tag (5 bits)}, 23 bits. 65,536 entries fit in 46 block
RAMs, which is about **27 two-minute songs** (2,300 entries a song, 19 a second).

To find the entries of a key quickly, the key is hashed: multiplied by an odd constant mod 2^19, the
top 14 bits pick one of 16,384 **buckets**, the low 5 bits become the **tag**. Multiplying by an odd
number mixes the bits (neighbouring keys land in far-apart buckets) and can be undone, so bucket
and tag together still are the whole key: an entry whose bucket and tag match is exactly the same
pair, no false hits from the hash. The PC sorts the entries by bucket, so each bucket's entries sit
together, and the board needs only one more memory: where each bucket ends (16,384 x 17 bits). A
bucket starts where the previous one ends. An average bucket holds 4 entries.

One more rule came out of the measurements (90.12): a song keeps at most **4 entries of any one
key**. Songs repeat things: a bass note on every beat, a drum figure every bar. Each repetition is
the same key at a different time, and a clip of *another* song with the same figure at the same
tempo would collect votes from all of them.

## 90.7 The vote

For each pair of the clip, `si_match` reads its bucket and walks the entries, two clocks each. An
entry with the same tag is a **hit**: this song has the same pair at time t_lib. If the clip is
really that song, starting at frame t0 of it, then t_lib = t1 + t0 for every true hit. So each hit
votes for **(song, t_lib - t1)**, and the true song's votes pile up on one offset while chance hits
(the same pair in another song, or elsewhere in this one) scatter.

The counters are 8-bit, one for each song and offset, offsets in steps of 4 frames (a peak can move
a frame either way, and the clip's start falls between frames): 32 songs x 2,048 offsets = 65,536
counters, 16 block RAMs. A vote is read, add one (stopping at 255), write: three clocks. Each song
also keeps its best count and where it was, updated when a counter passes it, so the decision at the
end needs no search: the song with the most votes wins (**s1, c1**), the next best is **s2, c2**, and
it's a **match when c1 ≥ minv (8) and c1 ≥ c2 + margin (4)**. The offset says where in the song the
clip starts; the screen shows it as minutes and seconds. Between clips every counter is cleared:
65,536 clocks, 1.3 ms.

Think of what this does with noise. Half the clip's peaks may be noise, and most of its pairs hit
nothing or hit the wrong song. It doesn't matter: wrong hits spread over 65,536 counters, while the
right song needs only 8 of its pairs to survive and land on one counter.

## 90.8 One frame at a time

`si_engine` runs the pieces in turn for each frame: the samples into a 1,024-sample ring, then
window and FFT (`LOAD`, `FFT`, about 5,000 clocks), the logs (`POW`, with the spectrogram column for
the screen), the frequency maxima (`FMX`), the peaks of the frame 12 back (`PKT`), the pairs, and
the lookups and votes of each pair. About **16,000 clocks a frame**, against 393,000 clocks between
frames of real audio: 100 times faster than real time, so a 10-second clip from Ethernet takes 0.1 s.
A **cut** (the end of a clip) finishes the frames left, decides, sends the result, clears the
counters and starts the next clip.

From the microphone the clips are cut back to back every `win` frames (320 by default, 10 s); from
Ethernet the PC ends each clip with an `'E'` datagram.

## 90.9 The screen

640 x 480: the last 320 frames of spectrogram (10 s), 2 pixels a frame, bins 0 to 255 up the screen
in a 16-colour heat map, with each frame's peaks drawn white 12 frames after the column (when the
peak finder gets to it). Under it, a bar for every song, as tall as its best vote count, green for
the match. At the top the source and the live frame count, then MATCH or NO MATCH, the title from a
title memory the PC writes, the position in the song, c1 and c2; at the bottom the clip's frames,
peaks, pairs, hits and votes. The text is the chess computer's 8 x 8 font (chesshw/).

## 90.10 Ethernet

`si_udp` sits on netstack's UDP port (guide 14). The PC writes the library with `'W'` datagrams
(480 words each: the bucket ends, the entries, the titles, the configuration), sends clips as `'A'`
datagrams of up to 700 samples and ends them with `'E'`; the answer `'R'` carries the result, the
counts and the engine's clocks. Every datagram carries a sequence number that the answer repeats,
and the PC sends one request at a time and repeats it after a timeout, which makes the protocol
survive a lost frame with one reply slot on the board. The details are in `songid/README.md`.

## 90.11 Checks

| check | what it shows |
|---|---|
| `make -C songid model` (10 tests) | the all-frames-at-once FFT and log against spectro's one-frame model; the peak rule against a slow version written from the definition above (on song spectra and on random values full of ties); pairs and keys; the library layout and the repeat cap; the vote and decision rules (saturation, ties, negative offsets); the /3 filter's response; six songs found with their offset and three unknown songs not matched; datagrams; the generated tables |
| `make -C songid test` (3) | the engine against the model bit for bit: every pair, every result, the spectrogram memory with its marks, the vote bars, over clips with noise, unknown songs, a configuration change, a clip cut without a result, clips shorter than a frame and longer than the screen; the core's VGA pins against the model's picture; the microphone pin: PDM bits through the whole chain sample for sample, then microphone clips |
| `make -C songid board` (2) | the whole board with a PC on its Ethernet pins: a library loaded, clips answered exactly as the model, bad datagrams counted and harmless, the microphone switch |
| `make -C formal si_udp` | the network side for any datagrams (below) |
| `make -C songid eval` | the measurements in 90.12 |

The model is the specification, so the RTL can only be as right as the model; what the model
reaches is measured against the truth the synthesizer knows (which song, where).

**The proof.** `formal/si_udp` checks, by k-induction (for every length of run), that for any bytes
in any datagrams at any pace: no library write lands outside its memory or anywhere but where the
datagram's address says, the stack is only held where it may be, samples go in only when there is
room, a cut goes to the engine only when it can take one, and the replies are well-formed
AXI-Stream of the right length. It found a real race at once: an `'S'` datagram right behind an
`'E'` was let through in the one clock between the `'E'`'s cut going out and the engine saying it
was busy, so the second cut went to an engine that wasn't ready. Now the first byte also waits while
a cut is in flight. `formal/mutate.py` plants 8 bugs in `si_udp` (the race, a bound one too big, a
missing length check...) and the proof catches every one.

**The board test** found the other one: the write command's header is seven bytes (command,
sequence, region, a 24-bit address), but the RTL counted six, reading the low sequence byte as the
region. Every unit test passed, because they drive the engine directly; only the whole board with a
PC on its pins sent a real `'W'` datagram.

Two simulator lessons: Verilator evaluated an `automatic` variable declared with an initializer
inside `always_comb` only once, so it went stale (use a `wire`); and a text memory read straight into
the pixel logic gave a picture that changed when the testbench merely *looked* at the memory. It is
now a registered read, as block RAM likes anyway.

## 90.12 What it reaches

`make -C songid eval` (the bit-exact model, so the board's own answers; `songid/model/results.md`).
27 songs in the library, clips starting anywhere in a song, 54 clips a cell:

| added | 3 s clip | 5 s clip | 10 s clip |
|---|---|---|---|
| nothing | 69 % | 89 % | 96 % |
| white noise, 10 dB SNR | 44 % | 83 % | 93 % |
| white noise, 5 dB | 50 % | 72 % | 87 % |
| white noise, 0 dB | 6 % | 41 % | 85 % |
| another song, 0 dB | 28 % | 59 % | 83 % |
| a room (echoes, RT60 0.5 s) | 4 % | 35 % | 85 % |
| a room and 5 dB noise | 2 % | 17 % | 54 % |

No clip in any of these was ever given the **wrong** song: when the board isn't sure, it says no
match. Length is what helps most: every second adds about 10 peaks and 20 pairs, while a wrong song
gets nothing steadier from it. Echoes hurt more than noise, because a room smears each note over
time and moves the peaks; an app on a phone can afford far denser peaks than this board can store.

**False matches.** Clips of 48 songs that aren't in the library: 6 matched out of 432 (1.4 %), all
4 of them on 10-second clips, which have the most chances. That number was 13 before the cap of 4 entries per key: looking at the
votes of the false matches showed pairs from the low bins (bass) with the same time difference again
and again, a repeated bass figure at the same tempo in two songs. Made-up songs from one synthesizer
share more than real music does, so real songs should do better here. Raising minv to 10 halves the
false matches and costs 7 % of the right answers; the board leaves minv at 8, and it's a register.
The rate depends on the clip's length, because a longer clip gives a wrong song more chances to
pile up 8 votes: an independent check with 27 other songs in the library and 96 others not in it
(two clips each) gave no false match in 192 five-second clips, but 10 in 192 ten-second clips
(5 %), and 10 seconds is the microphone's clip. With minv 10 a second check gave 4 false matches
in 384 ten-second clips (1 %) for 209 instead of 214 right answers out of 216, and none in 384
five-second clips for 174 instead of 185: for the microphone, load `minv` 10.

**Where in the song.** Two-thirds of the right answers put the start within one offset bin
(0.13 s). Most of the rest point at another place where the song repeats the same part, which the
votes show: the true place got nearly as many. A board can't tell a chorus from its repeat.

**Level** doesn't matter until the clip is 36 dB down (the peak threshold is absolute, but far
below a normal level). **Library size** doesn't either: the same clips of four songs score the same
against 4, 8, 16 or 27 songs, with no wrong answers; a model-only library four times bigger (108
songs, which needs the DDR2) gives the same kind of numbers. **The microphone chain** (a PDM
modulator model and the board's filters) loses nothing measurable against the same audio handed
over directly.

Things that were tried and didn't earn their cost: a bigger fan-out (peaks are sparse enough that 4
is rarely reached), denser peaks in the clip than in the library (slightly better in a room, more
false matches, and a second peak finder), and adding the counts of neighbouring offset bins (which
fixes the 57 % of right answers whose votes straddle a bin edge, but gains only 3 %).

On the chip: not built yet (Vivado runs on another PC). The memories are 80 of the A7-100T's 135
block RAMs (entries 46, counters 16, screen 10, index 8) plus spectro's FFT.

## 90.13 Try it

- `make -C songid demo` runs random clips through the model, some of songs it doesn't know.
  `python3 songid/host/si_host.py wav --seed 3` writes a song to play to the board's microphone.
- Change the peak rectangle (`PF`, `PT` in `si_model.py`) and run `make eval --quick`: smaller
  means more peaks, more entries a song, fewer songs in the library. Where is the best trade?
- Add an echo to a clip and watch the peaks move on the screen. Why do echoes hurt more than
  noise at the same level?
- Make two songs share a drum loop (`si_music.py`) and see whether the board confuses them. What
  would you change: the library's repeat cap, minv, or the key?
- The counters take 1.3 ms to clear between clips. How would you make that free?
