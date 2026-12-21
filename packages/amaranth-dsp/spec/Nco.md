# Numerically controlled oscillator

The oscillator of `TunableDdc`: cosine and sine at a frequency set at run time, for a mixer of the kind
described in [Premix.md](Premix.md), where the shift is not limited to whole MHz.

This file is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: the code blocks are the
specification, and `cryptol Nco.md` loads them. The oscillator inside the gateware block
`amaranth_dsp.tunable_ddc.TunableDdc` is formally proved to produce exactly these numbers (`formal/`, proof
`nco_table`). The notation is summarised in [formal/CRYPTOL.md](../../../formal/CRYPTOL.md).

```cryptol
module Nco where

import QuarterWave
```

## Phase accumulator

The state is a phase: a 32-bit unsigned integer in units of 2^-32 of a turn. A full turn is then the overflow of
32-bit addition, and no error accumulates however long the oscillator runs.

```cryptol
type Angle = [32]                 // in units of 1/2^32 of a turn
```

Each sample adds `inc` to the phase, so the frequency is `inc` / 2^32 of the sample rate. At 60 MS/s the
resolution is 60 MHz / 2^32, about 0.014 Hz.

## Phase to amplitude

The top 12 bits of the phase select one of 4096 directions. By the symmetry of the sine, a table of its first
quarter is enough ([QuarterWave.cry](QuarterWave.cry), 1024 entries): entry k is sin(pi/2 * (k + 1/2) / 1024),
scaled by 65535 and rounded. The half-step offset places each entry at the middle of its direction, so that the
second quarter is the same table read in reverse, with no special case at the ends.

Of the 12 bits, the top two give the quadrant and the other ten the position within it. `rising` and `falling`
are the table read forwards and in reverse at that position; the quadrant decides which is the cosine and which
the sine, and their signs. The results are 17-bit signed.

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

Two properties, proved for all phases. A quarter turn takes (c, s) to (-s, c). And c^2 + s^2 is within about
two parts in 100 000 of 65535^2.

```cryptol
property quarterTurn (angle : Angle) = oscillator (angle + 0x40000000) == (- s, c)
  where (c, s) = oscillator angle

property onTheCircle (angle : Angle) = gap <= 90000
  where (c, s) = oscillator angle
        r2     = sext c * sext c + sext s * sext s : [36]
        one    = 65535 * 65535 : [36]
        gap    = if r2 > one then r2 - one else one - r2
```

## Per clock

Samples arrive with a `valid` strobe, not on every clock. A valid sample gets the cosine and sine of the current
phase, and the phase then advances by `inc`. The first sample gets phase 0.

```cryptol
type In  = { valid : Bit, inc : [32] }
type Out = { valid : Bit, cos : [17], sin : [17] }

tick : { angle : Angle } -> In -> ({ angle : Angle }, Out)
tick s x = ( { angle = if x.valid then s.angle + x.inc else s.angle }
           , { valid = x.valid, cos = c, sin = v } )
  where (c, v) = oscillator s.angle
```
