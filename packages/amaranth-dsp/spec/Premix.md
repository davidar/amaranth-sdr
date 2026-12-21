# Frequency shift by a whole number of MHz

Shifts a 60 MS/s complex sample stream in frequency by a whole number of MHz. This is the first stage of the
channelisers, which need the channels they extract to sit on a particular frequency grid.

This file is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: the code blocks are the
specification, and `cryptol Premix.md` loads them. The gateware block `amaranth_dsp.premix.Premix` is formally
proved to produce exactly these numbers for every input (`formal/`, proof `premix`). The notation is summarised
in [formal/CRYPTOL.md](../../../formal/CRYPTOL.md).

```cryptol
module Premix where
```

## Mixing

A sample is a complex number I + jQ, with I and Q 12-bit signed integers. In this representation a component at
frequency f is a phasor rotating f times a second, and multiplying the stream by a phasor that rotates at -f
moves every component down by f. That multiplication is called mixing, and the source of the rotating phasor an
oscillator. With c + js the oscillator's value for a sample, the product is

```text
(I + jQ)(c - js) = (Ic + Qs) + j(Qc - Is)
```

## Oscillator

At 60 MS/s an oscillator at a whole number of MHz repeats every 60 samples, so it is a 60-entry table, exact for
all time: cos and sin of 2 pi n / 60, scaled by 2047 and rounded. Cryptol has no trigonometric functions, so the
values are listed; a test compares them with the Python that generates them (`amaranth_dsp.ddc.osc_table`).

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

A shift of k MHz steps through the table k entries per sample, modulo 60. The table index is the oscillator's
only state.

```cryptol
type Phase = [6]

advance : Phase -> [6] -> Phase
advance phase step = if next >= 60 then drop (next - 60) else drop next
  where next = zext phase + zext step : [7]
```

## Arithmetic

A product of two 12-bit values has 24 bits and the sum of two products 25. The sum is shifted right by 8
(arithmetic shift, so rounding towards minus infinity) and its low 16 bits are kept. The table's amplitude of
2047 makes the gain 2047/256, about 8: a 12-bit input fills the 16-bit output.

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

Keeping 16 of the remaining 17 bits loses nothing, because cos and sin are never both large: the sum is at most
about 2048 * 2047 * sqrt 2 in magnitude. Proved for every table entry and every sample:

```cryptol
property fits (phase : Phase) (i : [12]) (q : [12]) = phase < 60 ==> ok re /\ ok im
  where (re, im) = sums (oscillator phase) (i, q)
        ok x = (x >>$ 8) <$ 32768 /\ (x >>$ 8) >=$ -32768
```

## Per clock

Samples arrive with a `valid` strobe, not on every clock. A valid sample is mixed with the current table entry,
and the index then advances by `step`: the downward shift in MHz, 0 to 59. An upward shift of 1 MHz is step 59.

```cryptol
type In  = { valid : Bit, step : [6], i : [12], q : [12] }
type Out = { valid : Bit, i : [16], q : [16] }

tick : { phase : Phase } -> In -> ({ phase : Phase }, Out)
tick s x = ( { phase = if x.valid then advance s.phase x.step else s.phase }
           , { valid = x.valid, i = i', q = q' } )
  where (i', q') = mix s.phase (x.i, x.q)
```

Invariant: the index stays inside the table.

```cryptol
inTable : { phase : Phase } -> Bit
inTable s = s.phase < 60
```
