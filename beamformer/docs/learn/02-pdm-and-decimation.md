# 2. PDM and decimation

## What a PDM microphone sends

A digital MEMS microphone has a tiny ADC inside, but instead of 16-bit words it sends **one bit
per clock** at a few MHz: pulse-density modulation. A loud positive pressure makes mostly 1s,
a negative one mostly 0s, silence an even mix. The FPGA supplies the clock (we use
100 MHz / 32 = **3.125 MHz**; the mic accepts 1 to 3.25 MHz).

One bit can't be accurate on its own; the trick is **noise shaping**. The modulator inside the
mic (a delta-sigma modulator, `model/acoustics.py: pdm()` is a 2nd-order one) keeps a running
error and feeds it back, so the quantization error is pushed to high frequencies where we don't
care. `img/pdm_spectrum.png` shows a 1 kHz tone: in the audio band the noise floor is ~110 dB
below the tone; above ~20 kHz the noise climbs steeply and reaches the signal's level near 1 MHz.

So to get good audio out we need a **low-pass filter** that removes everything above the audio
band, and since the filtered signal no longer needs 3.125 million samples a second, we
**decimate** (keep 1 sample in N). Filter-then-decimate is one job: a decimation filter.

## Aliasing: why filter before decimating

Keeping every Nth sample makes the new sample rate fs/N, and any frequency f above fs/(2N)
"folds" down and lands on top of a lower one (exactly like a wagon wheel spinning backwards
on film). After folding there is no way to separate it from real audio. So before we keep 1 in
N, everything that would fold onto our band (0-5 kHz) must already be gone. The red bands in
`img/decimation.png` are exactly those: frequencies within 5 kHz of a multiple of 48.8 kHz.

## The rate plan

```
  3.125 MHz, 1 bit  --CIC, /16-->  195.3 kHz, 18 bit  --FIR, /4-->  48.83 kHz, 16 bit
```

Why two stages? Doing all /64 with one FIR would need a very long filter running at 3 MHz. A
CIC is cheap at high rates but has a droopy, wide transition; a FIR is sharp but costs
multiplies. So the CIC does the heavy rate reduction, and the FIR, now at a much lower rate,
does the sharp cut.

## CIC: a filter with no multipliers

A CIC (cascaded integrator-comb) of order N and decimation R is:

```
   N integrators at the input rate:  y = y + x            (running sums)
   keep every R-th value
   N combs at the output rate:       y = x - x_previous
```

One integrator + one comb = the sum of the last R inputs, a moving average (boxcar). N of them
in a row is a boxcar smoothed N times. `dv/test_model.py::test_cic_is_repeated_moving_sum`
checks exactly that against `np.convolve`.

Its frequency response is `|sin(pi f R / fs) / (R sin(pi f / fs))|^N`: the blue curve in
`img/decimation.png`. The nulls land on multiples of the output rate (195 kHz, 390 kHz...),
exactly the frequencies that would fold onto DC, which is why the CIC is the classic first
stage. Order 4 (N = 4) makes them deep enough for PDM noise.

**Gain and bit growth.** A boxcar of R adds R inputs, so the gain is R^N = 16^4 = 65536.
Inputs are +1 or -1, so outputs fit in +-65536: 17 bits plus a sign = **18 bits**
(`BF_CIC_W`). The integrators themselves overflow constantly, and it doesn't matter: in
two's complement, wrap-around errors cancel in the combs as long as every register is as wide
as the final output (Hogenauer's result). The RTL just lets them wrap; the model wraps them the
same way (`bfmodel.wrap`). `test_extremes_bitexact` drives full-scale input to prove it.

## FIR: the sharp part

After the CIC the signal is at 195.3 kHz. A 48-tap FIR low-pass (`fir_coeffs()`, designed with
the Parks-McClellan/remez method) passes 0-5 kHz and stops everything above 20 kHz by at
least 67 dB (orange curve; 16-bit coefficients cost a few dB against the ideal design). Together (black curve) the worst leak into the band from anything
that could fold is **-71 dB** (`make eval` prints it).

Decimating by 4 afterward means we only need **every 4th output** of the FIR. So the hardware
only computes those: 48 multiply-adds per mic per output, 384 for all 8 mics, every 2048 clocks.
One multiplier does it with time to spare (guide 4).

The coefficients are quantized to 16-bit integers (Q15: 32768 = 1.0) that add up to exactly
32768, so DC passes with gain exactly 1, and they're symmetric, which makes the filter
**linear phase**: every frequency is delayed by the same 23.5 samples, so the waveform shape
(and the timing between mics, which is what we care about) isn't distorted. Every mic gets the
identical filter, so its delay is identical too and cancels out of the beamforming.

## Then a high-pass

Finally each channel passes a first-order high-pass near 500 Hz (the DC blocker, guide 3).
That removes the mic's DC offset and low rumble, which carry almost no direction information
for an array this size (guide 1).

## The audio you end up with

48.83 kHz, 16-bit, roughly 500 Hz to 5 kHz per mic: telephone-plus quality, which is all
direction finding needs and is good enough to listen to the steered beam.
