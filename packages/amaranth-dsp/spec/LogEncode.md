# Logarithmic level code

The receivers in this repository report how strong a signal was (its RSSI, or the power in a frequency band) as
one byte. This file defines what that byte means. It is written for someone who knows software and is curious
about the radio side.

Signal levels span a huge range: a nearby transmitter can be a million times stronger than a distant one that is
still perfectly readable. Reported linearly in a few bits, every weak signal reads as zero, which is what an
earlier version did, for most frames that arrived intact. People who work with radio therefore use a logarithmic
scale (decibels). The code below is a cheap integer approximation of one: it needs no multiplier and no table, it
keeps eight steps for every doubling of the level, and it covers 24 bits of level in one byte. It is the same
idea as a floating-point number with a 5-bit exponent and a 3-bit mantissa.

This file is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: Cryptol is a small functional
language, close to Haskell, whose types are bit widths (`[24]` is a 24-bit word). The code blocks are the
definition and they run: `cryptol LogEncode.md`, then for example `logEncode 1000`. The FPGA version,
`amaranth_dsp.logenc.log_encode`, is formally proved to give exactly this for every input (`formal/`, proofs
`logenc_w*`).

```cryptol
module LogEncode where
```

Levels below 16 are their own code, so small values lose nothing. Above that, find the position of the highest
set bit, call it `leading` (4 for the level 16, 23 for the largest level). The code is `(leading - 2) * 8`, plus
the three bits just below that highest bit. At level 16 this gives 16, so the two rules join without a jump.

```cryptol
logEncode : [24] -> [8]
logEncode v = if v < 16 then drop v else (leading - 2) * 8 + drop below
  where leading = drop (lg2 (zext v + 1 : [25])) - 1 : [8]      // lg2 rounds up, so this is floor (log2 v)
        below   = (v >> (leading - 3)) && 7                      // the three bits under the leading one
```

One step of the code is a factor of 2^(1/8) in level. If the level is a power, that is 0.376 dB per step; if it
is an amplitude, 0.753 dB.

Two things one would hope are true of such a code, stated as properties. `:prove` has Cryptol prove each for
every possible input: a stronger signal never gets a smaller code, and the code never exceeds 175.

```cryptol
property monotonic (a : [24]) (b : [24]) = a <= b ==> logEncode a <= logEncode b

property bounded (v : [24]) = logEncode v <= 175
```
