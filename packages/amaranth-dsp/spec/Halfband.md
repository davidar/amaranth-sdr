# Interpolation by two

Doubles the sample rate of a complex sample stream. This is the first stage of the transmit interpolator, which
brings the modulators' output up to the DAC rate.

This file is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: the code blocks are the
specification, and `cryptol Halfband.md` loads them. The gateware block `amaranth_dsp.interp.Halfband2` is
formally proved to produce exactly these numbers for every input (`formal/`, proofs `halfband_b*`). The notation
is summarised in [formal/CRYPTOL.md](../../../formal/CRYPTOL.md).

```cryptol
module Halfband where
```

## Method

Interpolating by two means inserting a zero after every sample and low-pass filtering the result at half the
original bandwidth. With a halfband filter, every second coefficient is zero except the centre one, and the work
halves: the even output samples are the input samples, delayed, and each odd one is a symmetric weighted sum of
the inputs around it.

The filter here has 15 taps, so an odd output uses four inputs on each side. Their weights, in units of 1/16384
and nearest first, come from a Kaiser-windowed sinc design (`amaranth_dsp.interp.halfband_taps`); a test checks
that these are the values it produces.

```cryptol
weights : [4][16]
weights = [4972, -1131, 282, -27]
```

The weights sum to 4096, a quarter, so both sides together sum to a half. The result is doubled (the gain of 2
that interpolation by two needs), which makes the gain at DC exactly 1.

## An odd output

Samples are `n`-bit signed integers (16 on the transmit path; the proofs cover six widths). The last eight
inputs are held newest first, and the output being computed lies between the fourth and the fifth.

The sum is exact in n + 20 bits: one for the sum of two samples, 16 for a weight, three for the sum of four
terms. It is divided by 8192 (the 1/16384 and the doubling), rounding towards minus infinity, and saturated to
n bits.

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

For 16-bit samples: a constant input gives the same constant, and an input alternating between two values,
which is the input's Nyquist frequency and what the filter exists to remove, gives their mean. `:prove` shows
both for all values.

```cryptol
property constantStays (c : [16]) = between (repeat c) == c

property alternationAverages (a : [16]) (b : [16]) = between [a, b, a, b, a, b, a, b] == drop (mean >>$ 1)
  where mean = sext a + sext b : [17]
```

## Per clock

The block is pulled from its output: the consumer raises `request` for each output sample, and requests are
answered alternately.

- Even: the answer is the fourth most recent input (the filter's delay). The block also takes a new input from
  its source on this request and puts it at the front of the history.
- Odd: the answer is `between` of the history.

I and Q are filtered separately and identically.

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
