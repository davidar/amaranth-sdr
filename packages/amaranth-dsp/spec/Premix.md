# Shifting a signal in frequency

A software-defined radio digitises a wide slice of spectrum at once, here 60 MHz of it, and then picks out the
narrow channels it cares about with arithmetic. The first step of picking out a channel is to slide the whole
slice up or down in frequency so that the wanted channel lands somewhere convenient. This file specifies that
step as this repository does it. It is written for someone who knows software and is curious about the radio
side.

It is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: Cryptol is a small functional language,
close to Haskell, whose types are bit widths (`[12]` is a 12-bit word). The code blocks are the specification
and they run (`cryptol Premix.md`). The FPGA block `amaranth_dsp.premix.Premix` is formally proved to produce
exactly these numbers for every input (`formal/`, proof `premix`).

```cryptol
module Premix where
```

## Samples are complex numbers

The radio chip delivers 60 million samples a second, and each sample is a pair of 12-bit signed integers called
I and Q. Think of the pair as one complex number, I + jQ. A pure tone at frequency f shows up as a point going
round a circle f times a second: anticlockwise for frequencies above the centre of the slice, clockwise for
those below. A real signal is a sum of many such rotating points.

Seen that way, shifting everything by some frequency is easy to state: multiply every sample by a point that is
itself going round the unit circle at the shift frequency. Rotations add, so every tone in the signal ends up
turning that much faster or slower. The radio name for this multiplication is *mixing*, and the thing producing
the rotating point is an *oscillator*.

## An oscillator that is a lookup table

Computing cosines at 60 million a second would be expensive, and here it is unnecessary. The shifts wanted are
whole numbers of MHz, and the sample rate is 60 MS/s, so a 1 MHz rotation comes back to exactly where it started
every 60 samples. Sixty values of cosine and sixty of sine are the whole oscillator, with no rounding error that
builds up over time.

The values are cos and sin of 2 pi n / 60, scaled by 2047 (the largest 12-bit signed value) and rounded.
Cryptol has no trigonometry, so the numbers are written out; a test compares them with the Python that designed
them (`amaranth_dsp.ddc.osc_table`).

```cryptol
oscCos : [60][12]
oscCos =
  [  2047,  2036,  2002,  1947,  1870,  1773,  1656,  1521,  1370,  1203
  ,  1024,   833,   633,   426,   214,     0,  -214,  -426,  -633,  -833
  , -1023, -1203, -1370, -1521, -1656, -1773, -1870, -1947, -2002, -2036
  , -2047, -2036, -2002, -1947, -1870, -1773, -1656, -1521, -1370, -1203
  , -1024,  -833,  -633,  -426,  -214,     0,   214,   426,   633,   833
  ,  1024,  1203,  1370,  1521,  1656,  1773,  1870,  1947,  2002,  2036 ]

oscSin : [60][12]
oscSin =
  [     0,   214,   426,   633,   833,  1023,  1203,  1370,  1521,  1656
  ,  1773,  1870,  1947,  2002,  2036,  2047,  2036,  2002,  1947,  1870
  ,  1773,  1656,  1521,  1370,  1203,  1023,   833,   633,   426,   214
  ,     0,  -214,  -426,  -633,  -833, -1023, -1203, -1370, -1521, -1656
  , -1773, -1870, -1947, -2002, -2036, -2047, -2036, -2002, -1947, -1870
  , -1773, -1656, -1521, -1370, -1203, -1023,  -833,  -633,  -426,  -214 ]
```

To rotate at k MHz instead of 1 MHz, step through the same table k entries at a time, wrapping at 60. The only
state the oscillator has is where in the table it is.

```cryptol
type Phase = [6]

advance : Phase -> [6] -> Phase
advance phase step = if next >= 60 then drop (next - 60) else drop next
  where next = zext phase + zext step : [7]
```

## The multiplication

With c + js the oscillator's point for this sample, the output is (I + jQ)(c - js), which multiplied out is
(Ic + Qs) + j(Qc - Is). Using c - js, the mirror image of the oscillator's point, means the signal is shifted
*down* by the oscillator's frequency.

Everything is integers. Two 12-bit numbers multiply to 24 bits and the sum of two such products needs 25. The
result is then divided by 256, rounding towards minus infinity (an arithmetic shift right, `>>$`), and 16 bits
are kept. Since the table's amplitude is 2047, about 2^11, a sample comes out about 2^11 / 2^8 = 8 times its
input value: the block turns 12-bit samples into 16-bit ones.

```cryptol
type Sample = ([12], [12])                  // (I, Q), signed

times : [12] -> [12] -> [25]
times a b = sext (sext a * sext b : [24])

sums : Sample -> Sample -> ([25], [25])
sums (c, s) (i, q) = (times i c + times q s, times q c - times i s)

rotate : Sample -> Sample -> ([16], [16])
rotate osc x = (drop (re >>$ 8), drop (im >>$ 8))
  where (re, im) = sums osc x

oscillator : Phase -> Sample
oscillator phase = (oscCos @ phase, oscSin @ phase)

mix : Phase -> Sample -> ([16], [16])
mix phase x = rotate (oscillator phase) x
```

Keeping 16 bits of a 17-bit number could lose the sign. It does not, because the largest a sum can be is about
2048 * 2047 * sqrt 2: cosine and sine are never both large. As a property, which `:prove` shows for every table
entry and every sample (signed comparisons are `<$`, `>=$`):

```cryptol
property fits (phase : Phase) (i : [12]) (q : [12]) = phase < 60 ==> ok re /\ ok im
  where (re, im) = sums (oscillator phase) (i, q)
        ok x = (x >>$ 8) <$ 32768 /\ (x >>$ 8) >=$ -32768
```

## One tick of the clock

Samples arrive at 60 million a second but the FPGA's clock runs faster, so in some clock ticks there is a sample
(`valid`) and in others there is not. Each sample is mixed with the oscillator's current point, and the
oscillator then moves on by `step` table entries. `step` is how far down the signal is shifted, in MHz, 0 to 59.
Shifting up by 1 MHz is the same thing as shifting down by 59, since the table wraps.

```cryptol
type In  = { valid : Bit, step : [6], i : [12], q : [12] }
type Out = { valid : Bit, i : [16], q : [16] }

tick : { phase : Phase } -> In -> ({ phase : Phase }, Out)
tick s x = ( { phase = if x.valid then advance s.phase x.step else s.phase }
           , { valid = x.valid, i = i', q = q' } )
  where (i', q') = mix s.phase (x.i, x.q)
```

The oscillator never points outside its table:

```cryptol
inTable : { phase : Phase } -> Bit
inTable s = s.phase < 60
```
