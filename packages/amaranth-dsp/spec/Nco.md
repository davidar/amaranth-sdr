# A tunable oscillator

To pick one radio channel out of a wide slice of spectrum, the slice is first shifted in frequency so that the
wanted channel sits at the centre ([Premix.md](Premix.md) explains why multiplying by a rotating point does
that). `Premix` can only shift by whole MHz, because its oscillator is a 60-entry table that repeats exactly.
This file specifies the oscillator used when the shift has to be *any* frequency, set at run time: a numerically
controlled oscillator, NCO for short. It is written for someone who knows software and is curious about the
radio side.

It is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: Cryptol is a small functional language,
close to Haskell, whose types are bit widths (`[32]` is a 32-bit word). The code blocks are the specification
and they run (`cryptol Nco.md`). The oscillator inside the FPGA block `amaranth_dsp.tunable_ddc.TunableDdc` is
formally proved to produce exactly these numbers (`formal/`, proof `nco_table`).

```cryptol
module Nco where

import QuarterWave
```

## The angle is an integer that wraps

The oscillator's job is to produce, for each sample, a point on a circle a little further round than the last.
So its state is an angle, and each sample adds a fixed amount to it.

The angle is kept as a 32-bit unsigned integer that counts in units of 1/2^32 of a full turn. That choice makes
the wrap-around at a full turn free: it is the ordinary overflow of 32-bit addition. There is no modulo and no
rounding error that accumulates, however long the oscillator runs.

```cryptol
type Angle = [32]                 // in units of 1/2^32 of a turn
```

The amount added per sample sets the frequency. Adding `inc` each sample goes round `inc` / 2^32 of a turn per
sample, so at 60 million samples a second the frequency is `inc` / 2^32 * 60 MHz, and the smallest step in
frequency is 60 MHz / 2^32, about 0.014 Hz.

## From angle to cosine and sine

A table of sines for all 2^32 angles is out of the question, and unnecessary. Only the top 12 bits of the angle
are used, which divides the circle into 4096 directions. And a table for 4096 directions needs only 1024
entries, because a sine wave is the same shape four times over: the first quarter rising, then the same
backwards, then both again negated. Cosine is sine a quarter turn ahead, so it comes out of the same table.

The table ([QuarterWave.cry](QuarterWave.cry)) holds that first quarter: entry k is the sine of the angle in the
*middle* of direction k, scaled so that 1.0 is 65535. Sampling at the middle of each step, not its start, is
what makes the table read backwards for the second quarter with no special cases.

Of the 12 bits, the top two say which quarter of the circle the angle is in, and the other ten say how far into
that quarter. `rising` and `falling` are the table read forwards and backwards at that position; which of them
is the sine, which the cosine, and with what sign, depends on the quarter. The results are signed 17-bit
numbers, since the table's 16-bit values can be negated.

```cryptol
oscillator : Angle -> ([17], [17])                      // (cosine, sine), signed, 1.0 is 65535
oscillator angle =
    if      quarter == 0 then ( falling,  rising)
    else if quarter == 1 then (-rising,   falling)
    else if quarter == 2 then (-falling, -rising)
    else                      ( rising,  -falling)
  where quarter  = take angle : [2]
        position = take (drop`{2} angle) : [10]
        rising   = zext (quarterWave @ position) : [17]
        falling  = zext (quarterWave @ (1023 - position)) : [17]
```

Two things one would expect of an oscillator, as properties. A quarter turn further on, the point (c, s) has
become (-s, c), which is what turning a point by 90 degrees does. And the point really is on a circle: c^2 + s^2
is 65535^2 to within about two parts in 100 000, for every direction. `:prove` shows both for all angles.

```cryptol
property quarterTurn (angle : Angle) = oscillator (angle + 0x40000000) == (- s, c)
  where (c, s) = oscillator angle

property onTheCircle (angle : Angle) = gap <= 90000
  where (c, s) = oscillator angle
        r2     = sext c * sext c + sext s * sext s : [36]
        one    = 65535 * 65535 : [36]
        gap    = if r2 > one then r2 - one else one - r2
```

## One tick of the clock

Samples arrive at 60 million a second but the FPGA's clock runs faster, so in some clock ticks there is a sample
(`valid`) and in others there is not. Each sample gets the cosine and sine of the current angle, and the angle
then moves on by `inc`. The first sample gets angle 0.

```cryptol
type In  = { valid : Bit, inc : [32] }
type Out = { valid : Bit, cos : [17], sin : [17] }

tick : { angle : Angle } -> In -> ({ angle : Angle }, Out)
tick s x = ( { angle = if x.valid then s.angle + x.inc else s.angle }
           , { valid = x.valid, cos = c, sin = v } )
  where (c, v) = oscillator s.angle
```
