# 3. Fixed point

The FPGA has no floating point here; every value is an integer of a chosen width. The rules
for choosing are simple, and every one of them shows up in this design.

## Widths follow the worst case

| signal | width | why |
|---|---|---|
| PDM bit | 1 | +1 or -1 |
| CIC registers, output | 18 signed | gain 65536, so +-65536 needs 17 bits + sign |
| FIR coefficients | 16 signed (Q15) | 32768 = 1.0; largest tap 3951 |
| FIR product | 34 signed | 18 x 16 |
| FIR accumulator | 48 signed | 48 products: +6 bits, rounded up to a DSP48's accumulator |
| FIR / DC-blocker / beam output | 16 signed | ordinary audio samples |
| DC-blocker state | 24 signed | 16 bits + 4 fraction bits + headroom for the high-pass's overshoot |
| delays | 13 unsigned (Q5.8) | up to 25.3 samples, 1/256 sample steps |
| interpolation product | 26 signed | 17-bit difference x 9-bit fraction |
| beam sum | 20 signed | 8 terms of 16 bits: +3 bits |
| power accumulator | 32 + BLOCK_LOG2 | squares are < 2^30, summed over 2^11 samples |

## Wrap-around or saturate?

Two ways to handle a result that doesn't fit:

- **Wrap** (just drop the top bits). Correct only when you can prove the *final* answer fits,
  like in the CIC. Cheap: it's what an adder does anyway.
- **Saturate** (clamp to the largest/smallest value). Needed where a real overflow can happen,
  like the FIR output: a full-scale PDM input gives a CIC output of 65536, and after the
  FIR's `>> 16` that is 32768, one more than a 16-bit signed number holds. The RTL's `sat16()`
  turns it into 32767. Without that, a loud clap would flip to a huge negative value: a click.

`test_extremes_bitexact` feeds all-ones, all-zeros, random and alternating bits, checks that
the model actually hit +32767 and -32768 at the FIR and DC blocker, and that the RTL matched it
bit for bit there.

## Rounding

Dropping low bits with an arithmetic shift rounds toward minus infinity, which adds a small
negative bias (half an LSB on average). The FIR adds half an LSB first, `(acc + 2^15) >> 16`,
which rounds to nearest. Everywhere else the bias doesn't matter (the beam average's `>> 3`
loses 3 bits of an already-noisy signal, and the DC blocker removes any constant offset
anyway). The model does exactly the same shifts, so the RTL can be checked bit for bit.

## The DC blocker

```
    y[n] = x[n] - x[n-1] + a * y[n-1],     a = 1 - 2^-4 = 0.9375
```

`x[n] - x[n-1]` kills DC; the feedback `a * y[n-1]` keeps everything above a corner frequency
of about fs(1-a)/(2 pi) = 48828 x 0.0625 / 6.28 ~ **490 Hz**. Choosing `a = 1 - 2^-k` makes the
multiply a shift: `a*y = y - (y >> 4)`. No multiplier.

The catch: with integer y, the `y >> 4` term throws away the bottom 4 bits every sample, and a
small y never decays (it gets stuck, a "limit cycle"). So the state keeps **4 extra fraction
bits**: the hardware stores 16 x y in a 24-bit register and only shifts down for the output.

## Fractional delays in integer form

A delay of 12.65625 samples is stored as round(12.65625 x 256) = 3240, Q5.8. The top 5 bits
(12) pick which two history samples to read, the bottom 8 (168) are the interpolation weight
f/256:

```
    term = x0 + ((x1 - x0) * f) >> 8        x0 = x[n-12], x1 = x[n-13]
```

One multiply per term, and the result always lies between x0 and x1, so it can't overflow.
