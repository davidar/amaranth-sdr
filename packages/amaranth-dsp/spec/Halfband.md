# Doubling the sample rate

Sometimes a stream of samples has to be turned into one with twice as many samples a second that represents the
same signal: here, on the way to the transmitter, which wants its samples faster than the modulators produce
them. This file specifies how that is done in this repository. It is written for someone who knows software and
is curious about the radio side.

It is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: Cryptol is a small functional language,
close to Haskell, whose types are bit widths (`[16]` is a 16-bit word, `[8][16]` a list of eight of them). The
code blocks are the specification and they run (`cryptol Halfband.md`). The FPGA block
`amaranth_dsp.interp.Halfband2` is formally proved to produce exactly these numbers for every input (`formal/`,
proofs `halfband_b*`).

```cryptol
module Halfband where
```

## What the new samples should be

Half of the output samples are easy: they are the input samples. The other half fall in the gaps, one between
each pair of input samples, and have to be made up.

The obvious guess for a sample in a gap is the average of its two neighbours. That draws straight lines between
the input samples, which is roughly right for a slowly changing signal and visibly wrong for a fast one: a
straight line cuts the corner of every peak. A better guess looks further out. The signal is smooth (it
contains no frequencies above half the input sample rate, or the input samples could not represent it), and for
a smooth signal the value in a gap is pinned down quite precisely by several samples on each side. The best
weights for combining them fall out of filter design; they are symmetric, the nearest neighbours count most,
and they alternate in sign going outwards.

This repository uses four samples on each side. The weights are these, as fractions of 16384, nearest
neighbour first. They are designed in Python (`amaranth_dsp.interp.halfband_taps`, a windowed-sinc design), and
a test checks that the numbers here are the ones it produces.

```cryptol
weights : [4][16]
weights = [4972, -1131, 282, -27]
```

They add up to 4096, a quarter of 16384, so the eight of them (each is used on both sides) add up to a half.
The result is then doubled, which is the gain the name "halfband filter" implies and which makes a constant
input come out as the same constant.

## One sample in a gap

Samples are signed integers `n` bits wide (16 on the transmit path; the proofs cover several widths). The
last eight input samples are kept, newest first, and the new sample belongs in the middle of them, between
the fourth and the fifth.

The sum is exact. It is given 20 bits more than a sample has, which is as much as it can ever need: one for
adding two samples, 16 for a weight, and three for adding up the four terms and for the sign. Dividing by 8192
(16384, and the doubling) rounds towards minus infinity, and a result too large for the sample width is clamped
to the largest or smallest value that fits, where plain truncation would wrap it around to the opposite sign.

```cryptol
weighted : {n} (fin n, n >= 2) => [8][n] -> [n + 20]
weighted history = sum [ sext w * (sext a + sext b) | w <- weights | a <- newer | b <- older ]
  where newer = reverse (take`{4} history)            // nearest neighbour first
        older = drop`{4} history

clamp : {n} (fin n, n >= 2) => [n + 20] -> [n]
clamp x = if x >$ most then drop most else if x <$ least then drop least else drop x
  where most  = zext (~zero : [n - 1])
        least = - most - 1

finish : {n} (fin n, n >= 2) => [n + 20] -> [n]
finish total = clamp (total >>$ 13)

between : {n} (fin n, n >= 2) => [8][n] -> [n]
between history = finish (weighted history)
```

Two properties, for 16-bit samples. A constant signal stays that constant. And a signal that alternates between
two values, which is the fastest change the input can represent and exactly what the interpolator is meant to
remove, gives their average in the gap: the alternation is gone and only the level is left. `:prove` shows both
for every value.

```cryptol
property constantStays (c : [16]) = between (repeat c) == c

property alternationAverages (a : [16]) (b : [16]) = between [a, b, a, b, a, b, a, b] == drop (mean >>$ 1)
  where mean = sext a + sext b : [17]
```

## One tick of the clock

The block is driven from its output side: whoever consumes the fast stream asks for the next sample
(`request`). Requests alternate between the two kinds of output.

- An *even* request is answered with an input sample, and it is also the moment the block takes a new sample
  from its source, which it adds to the front of its history. The sample it answers with is the fourth most
  recent before that one: the output runs a few samples behind the input, because a sample in a gap needs the
  four inputs that come after it.
- An *odd* request is answered with the sample in the gap, `between` of the history.

A sample is a complex number, a pair (I, Q) (see [Premix.md](Premix.md)); the two halves are treated alike and
separately.

```cryptol
type State n = { i : [8][n], q : [8][n], odd : Bit }
type In n    = { request : Bit, i : [n], q : [n] }
type Out n   = { valid : Bit, i : [n], q : [n] }

tick : {n} (fin n, n >= 2) => State n -> In n -> (State n, Out n)
tick s x =
    if ~ x.request then (s, { valid = False, i = zero, q = zero })
    else if s.odd  then ( { s | odd = False }
                        , { valid = True, i = between s.i, q = between s.q } )
    else                ( { i = [x.i] # take s.i, q = [x.q] # take s.q, odd = True }
                        , { valid = True, i = s.i @ 3, q = s.q @ 3 } )
```
