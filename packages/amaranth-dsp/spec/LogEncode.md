# Logarithmic level code

The 8-bit code in which the receivers report signal level (RSSI, band power). A linear 16-bit level read zero
for anything weaker than about -48 dBFS, which on hardware was most frames that arrived intact. This code is
logarithmic instead, eight steps per octave over a 24-bit level, and needs no multiplier or table: in effect a
floating-point number with a 5-bit exponent and a 3-bit mantissa.

This file is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: the code blocks are the
definition, and `cryptol LogEncode.md` loads them (try `logEncode 1000`). The gateware version,
`amaranth_dsp.logenc.log_encode`, is formally proved to compute it for every input (`formal/`, proofs
`logenc_w*`). The notation is summarised in [formal/CRYPTOL.md](../../../formal/CRYPTOL.md).

```cryptol
module LogEncode where
```

Levels below 16 encode as themselves. Above that, with `leading` the index of the highest set bit (4 to 23), the
code is `(leading - 2) * 8` plus the three bits below that bit. The two rules meet at 16.

```cryptol
logEncode : [24] -> [8]
logEncode v = if v < 16 then drop v else (leading - 2) * 8 + drop below
  where leading = drop (lg2 (zext v + 1 : [25])) - 1 : [8]      // lg2 rounds up, so this is floor (log2 v)
        below   = (v >> (leading - 3)) && 7                      // the three bits under the leading one
```

One step is a factor of 2^(1/8) in level: 0.376 dB if the level is a power, 0.753 dB if it is an amplitude.

The code is monotonic and never exceeds 175; `:prove` shows both for all inputs.

```cryptol
property monotonic (a : [24]) (b : [24]) = a <= b ==> logEncode a <= logEncode b

property bounded (v : [24]) = logEncode v <= 175
```
