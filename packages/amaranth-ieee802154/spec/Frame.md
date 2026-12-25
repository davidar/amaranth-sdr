# IEEE 802.15.4 receiver: symbol decisions and framing

What a 2.4 GHz O-QPSK receiver does once its front end has turned the samples into a stream of frequency-sign bits:
decide which of the 16 symbols each 160-sample stretch carries, and turn the decisions into frames (preamble, SFD,
PHR, PSDU, FCS). After IEEE Std 802.15.4-2020, sections 12.1 (PPDU format) and 12.2 (O-QPSK modulation and
spreading), and the receiver of this package (`amaranth_ieee802154.rx`, whose numpy model is `model.rx_model`).

This file is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: the code blocks are the
specification, and `cryptol Frame.md` loads them (try `ppdu [0x05, 0x00]`). The folded receiver `ZigbeeRxBank`
is formally proved to follow `frame` and `evaluate` below for every bin (`formal/`, proofs `zbank_frame`,
`zbank_eval` and `zbank_count`), and the symbol evaluator of `ZigbeeRx` to reach the same decisions (`zrx_eval`,
`zrx_count`). The notation is summarised in [formal/CRYPTOL.md](../../../formal/CRYPTOL.md).

```cryptol
module Frame where

import Fcs
```

## Chips and what the receiver sees of them

Each 4-bit symbol is sent as 32 chips (section 12.2.5, Table 12-1). Symbol 0's sequence is below, chip c0 first
(`sym0 @ j` is chip j). Symbols 1 to 7 are it rotated right by 4 chips per step, and symbols 8 to 15 are symbols 0 to
7 with every odd-numbered chip inverted.

```cryptol
type Symbol = [4]

sym0 : [32]
sym0 = 0b11011001110000110101001000101110

chips : Symbol -> [32]
chips s = if s < 8 then rotated else rotated ^ 0x55555555
  where rotated = sym0 >>> (4 * zext (drop`{1} s) : [32])
```

Even chips go out on I and odd chips on Q, as half-sine pulses with Q half a chip late, so the signal is MSK: over
each chip interval the carrier phase turns a quarter cycle one way or the other. The receiver of this package does
not track the phase; it looks only at the sign of that turn, one bit per chip interval. Over interval n (from the
middle of chip n - 1 to the middle of chip n) the phase rises when the two chips are equal and n is odd, or differ
and n is even. Interval 0 depends on the previous symbol's last chip, so it is left out of every comparison.

```cryptol
frequencySigns : Symbol -> [32]           // bit n (counted from the least significant) = interval n
frequencySigns s = reverse [ n > 0 /\ (if n ! 0 then c @ (n - 1) == c @ n else c @ (n - 1) != c @ n)
                           | n <- [0 .. 31 : [5]] ]
  where c = chips s
```

At 10 MS/s a chip is 5 samples and a symbol 160. The front end gives one frequency-sign bit per sample (over the
5 samples before it), so a symbol is 160 bits with each chip's sign repeated 5 times. Bit p is the sign of interval
p / 5; the first 5 bits (interval 0) are masked off, which leaves 155 that count. (The 16 patterns are built once, as a
table: a solver then sees constants, not the rotations that make them.)

```cryptol
type SymLen = 160

pattern : Symbol -> [SymLen]
pattern s = patterns @ s
  where patterns = [ reverse [ frequencySigns t ! (p / 5) | p <- [0 .. 159 : [8]] ] | t <- [0 .. 15] ]

counted : [SymLen]
counted = ~zero << 5

nbits : [8]
nbits = 155
```

## Symbol decisions

The receiver keeps the last 162 bits, newest at the top: bit 161 is the sample after the one a symbol is expected
to end on, bit 160 that sample, bit 0 the oldest. A decision compares three 160-bit windows of it, the symbol
ending on time and one sample early or late, with all 16 patterns, and counts the bits that disagree.

```cryptol
type History = [162]

window : History -> [2] -> [SymLen]       // 0: on time, 1: one sample early, otherwise one sample late
window h o = if o == 0 then drop`{2} (h >> 1) else if o == 1 then drop`{2} h else drop`{2} (h >> 2)
```

The bits that disagree, among the 155 that count, are `masked`; `count` adds them up. It is written here added up
eight positions at a time, then four of those (32 positions), then the five, which is the order the gateware adds
them in: any order gives the same number (`groupedCountIsTheCount` below), and this one lets a solver compare the
two directly.

```cryptol
masked : History -> [2] -> Symbol -> [SymLen]
masked h o s = (window h o ^ pattern s) && counted

ones : {n} (fin n) => [n] -> [8]
ones x = sum [ zext [b] | b <- x ]

count : [SymLen] -> [8]
count d = sum [ sum [ ones g | g <- groupBy`{8} w ] | w <- groupBy`{32} d ]

mismatches : History -> [2] -> Symbol -> [8]
mismatches h o s = count (masked h o s)

property groupedCountIsTheCount (d : [SymLen]) = count d == ones d
```

The 48 candidates are tried in a fixed order, offset by offset (on time, early, late) and within an offset symbol
by symbol. Candidate k is offset k / 16 and symbol k mod 16. The decision is the candidate with the fewest
mismatches, and of several with the fewest, the first in that order.

```cryptol
type Decision = { best : [8], sym : Symbol, off : [2] }

candidate : History -> [6] -> [8]
candidate h k = mismatches h (drop`{4} (k >> 4)) (drop`{2} k)

decide : History -> Decision
decide h = foldl keep (try 0) [1 .. 47]
  where try k = { best = candidate h k, sym = drop`{2} k, off = drop`{4} (k >> 4) }
        keep d k = if (try k).best < d.best then try k else d
```

`keep` replaces the decision only with a strictly better one, which is what makes ties go to the first. Stated
without the fold, for any 48 counts: the result is the first of the smallest.

```cryptol
scan : [48][8] -> ([8], [6])
scan cs = foldl (\(b, j) k -> if cs @ k < b then (cs @ k, k) else (b, j)) (cs @ 0, 0) [1 .. 47 : [6]]

property scanFindsTheFirstSmallest (cs : [48][8]) =
     all (\k -> cs @ k >= b) [0 .. 47 : [6]]
  /\ cs @ j == b
  /\ all (\k -> k >= j \/ cs @ k > b) [0 .. 47 : [6]]
  where (b, j) = scan cs
```

### One candidate at a time

A receiver need not compare all 48 at once. `evaluate` is the decision taken one candidate per step: a trigger
(the sample after the expected end of a symbol) takes a snapshot of the history, each later step compares one
candidate with the best so far, and the 48th reports the decision. A new trigger starts over, and `hold` (the
receiver in reset) stops it. It is written per clock: `valid` says whether this clock is a step at all.

```cryptol
type Evaluator = { run : Bit, k : [6], best : [8], sym : Symbol, off : [2], snap : History }
type EvaluatorIn = { valid : Bit, hold : Bit, trigger : Bit, history : History }
type Decided = { decided : Bit, best : [8], sym : Symbol, off : [2] }

evaluate : Evaluator -> EvaluatorIn -> (Evaluator, Decided)
evaluate s i = evaluateCounted s { valid = i.valid, hold = i.hold, trigger = i.trigger, history = i.history
                                 , count = candidate s.snap s.k }
```

The step itself, given the count of the candidate it is on. A circuit that counts in a pipeline of its own is
checked in two parts: its counter against `candidate`, and the rest against `evaluateCounted` with its count.

```cryptol
type CountedIn = { valid : Bit, hold : Bit, trigger : Bit, history : History, count : [8] }

evaluateCounted : Evaluator -> CountedIn -> (Evaluator, Decided)
evaluateCounted s i =
  if ~ i.valid then (s, zero)
   | i.hold then (zero, zero)
   | i.trigger then ({ (zero : Evaluator) | run = True, snap = i.history }, zero)
   | s.run then ({ s | run = ~ final, k = s.k + 1, best = d.best, sym = d.sym, off = d.off }
                , if final then { decided = True, best = d.best, sym = d.sym, off = d.off } else zero)
  else (s, zero)
  where c    = i.count
        d    = if s.k == 0 \/ c < s.best then { best = c, sym = drop`{2} s.k, off = drop`{4} (s.k >> 4) }
               else { best = s.best, sym = s.sym, off = s.off }
        final = s.k == 47
```

48 steps after a trigger it decides what `decide` decides, for any history:

```cryptol
property evaluateDecides (h : History) = out.decided /\ out.best == d.best /\ out.sym == d.sym /\ out.off == d.off
  where d = decide h
        (s0, _) = evaluate zero { valid = True, hold = False, trigger = True, history = h }
        steps = [ (s0, zero) ] # [ evaluate s { valid = True, hold = False, trigger = False, history = zero }
                                 | (s, _) <- steps ]
        (_, out) = steps @ (48 : [6])
```

## Frames

A PPDU (section 12.1) is a preamble of four zero octets, the start-of-frame delimiter 0xA7, the PHY header (the
PSDU's length in its low 7 bits) and the PSDU, whose last two octets are the FCS (`Fcs.md`). Octets go out low
nibble first, and a nibble is a symbol.

```cryptol
sfd : [8]
sfd = 0xA7

ppdu : {n} (fin n, n <= 127) => [n][8] -> [2 * (6 + n)]Symbol
ppdu psdu = join [ [drop`{4} b, take`{4} b] | b <- zero # [sfd, `n] # psdu : [6 + n][8] ]
```

### The receiver

Before a frame the receiver searches: on every sample it compares the last symbol's worth of bits with symbol 0
(`count` mismatches, for the sample numbered `nd`). The first sample with at most `hmax` mismatches opens a window of
`win` more samples; the best sample in it fixes where symbol 0 ends, and so where the next symbol ends (`target`, one
symbol later). From then on it takes a decision per symbol (above) at each target, and moves the target one symbol
on, by one sample less or more when the decision found the symbol early or late. That tracks a clock error of
1/160, ±6250 ppm, far more than the standard's ±40 ppm on each side.

The decisions make the frame: zeros of the preamble (at most `maxZeros` once locked), the two SFD nibbles, the two PHR
nibbles, then two nibbles per PSDU octet, the FCS checked in line. A preamble or SFD symbol with more than
`nbits - tSym` mismatches, a symbol out of place, or too many zeros abort the frame. After an abort or a frame the
search waits until the sample `resumeAfter` samples past the last decision before it looks again (`armed`), so that
the end of one frame cannot be taken for the start of the next.

```cryptol
hmax, tSym, maxZeros, resumeAfter, minLenCrc : [8]
hmax = nbits - 106             // a search hit: at least 106 of 155 bits agree
tSym = 98                      // a preamble or SFD symbol needs at least 98 of 155
maxZeros = 12
resumeAfter = 32
minLenCrc = 5                  // shorter PSDUs never pass the FCS check (an all-zero one would)

win : [3]
win = 4                        // the window is the hit and the 4 samples after it
```

The receiver's state is that of the search window and of the frame being received. `state` is a number, as in the
gateware:

```cryptol
search, pre, sfd2, phr0, phr1, d0, d1 : [3]
search = 0; pre = 1; sfd2 = 2; phr0 = 3; phr1 = 4; d0 = 5; d1 = 6

type Receiver =
  { state : [3]
  , armed : Bit, resume : [16]                            // the search may look; else from sample `resume` on
  , inwin : Bit, bestH : [8], bestN : [16], wcnt : [2]    // the search window: best count, its sample, how far
  , target : [16]                                         // the sample the current symbol ends on
  , zeros : [4], nib : [4]                                // preamble zeros so far, a symbol waiting for its pair
  , cnt : [7], length : [7], crc : Crc                    // PSDU octets so far, the PHR's length, the FCS register
  , ackReq : Bit, seq : [8]                               // from the PSDU's first and third octets
  , cand : [8], rssi : [8] }                              // signal level at the latest target, and at the SFD

idle : Receiver
idle = { zero | armed = True }
```

What it is given per clock: whether the clock carries a sample at all (`valid`), `hold` (the receiver in reset), the
sample's number and signal level, the search's comparison for sample `nd`, and a symbol decision when one is ready.
What it reports: the frame's start (with the length and the level held at the SFD), each octet, and the frame's end
with the FCS verdict and the two fields an acknowledgement needs; and on every clock whether it is locked to a frame
(`busy`) and whether that lock is past the first confirmed preamble symbol (`carrier`, the carrier sense of CCA).

```cryptol
type Sample =
  { valid : Bit, hold : Bit, n : [16], energy : [8]
  , searchValid : Bit, count : [8], nd : [16]
  , decided : Bit, best : [8], sym : Symbol, off : [2] }

type Event =
  { sof : Bit, length : [7], rssi : [8]
  , byteValid : Bit, byte : [8]
  , endValid : Bit, crcOk : Bit, ackReq : Bit, seq : [8]
  , busy : Bit, carrier : Bit }
```

One clock. On a valid clock the receiver searches while it is not locked; otherwise a decision, if there is one,
moves the target and advances the frame. The signal level is kept from the sample a symbol ends on (`cand`), and
held for the frame (`rssi`) when the SFD's second nibble is accepted; the decision that accepts it comes long after
that sample, and takes the level kept before this clock.

```cryptol
frame : Receiver -> Sample -> (Receiver, Event)
frame s i = (s', { e | busy = s'.state != search, carrier = s'.state != search /\ (s'.state != pre \/ s'.zeros != 0) })
  where
    (s', e) = if ~ i.valid then (s, zero)
               | i.hold then (idle, zero)
              else ({ r | cand = if i.n == s.target then i.energy else s.cand }, ev)
    (r, ev) = if s.state == search then (look s i, zero)
               | i.decided then symbol s i
              else (s, zero)
```

The search: once armed (or when it reaches the resume sample) a hit opens the window, and the window closes after
the hit and `win` more samples on the best of them (the earliest, on a tie).

```cryptol
look : Receiver -> Sample -> Receiver
look s i =
  if ~ (i.searchValid /\ (s.armed \/ i.nd == s.resume)) then s
   | ~ s.inwin then (if i.count <= hmax then { a | inwin = True, bestH = i.count, bestN = i.nd, wcnt = 0 } else a)
   | zext s.wcnt == win - 1 then { w | inwin = False, state = pre, zeros = 0, target = w.bestN + 160 }
  else w
  where a = { s | armed = True }
        better = i.count < s.bestH
        w = { a | bestH = if better then i.count else s.bestH, bestN = if better then i.nd else s.bestN
                , wcnt = s.wcnt + 1 }
```

A decision. Every decision moves the target; an abort sends the receiver back to the search, disarmed until the
sample `resumeAfter` past the target the decision was for.

```cryptol
symbol : Receiver -> Sample -> (Receiver, Event)
symbol s i =
  if s.state == pre then
    (if weak then (abort t, zero)
      | i.sym == 0 then (if s.zeros == drop maxZeros then abort z else z, zero)
      | i.sym == drop`{4} sfd /\ s.zeros != 0 then ({ t | state = sfd2 }, zero)
     else (abort t, zero))
  | s.state == sfd2 then
    (if i.sym == take`{4} sfd /\ ~ weak then { t | state = phr0, rssi = s.cand } else abort t, zero)
  | s.state == phr0 then ({ t | nib = i.sym, state = phr1 }, zero)
  | s.state == phr1 then
    (if len == 0 then (abort h, { start | endValid = True, crcOk = verdict h }) else ({ h | state = d0 }, start))
  | s.state == d0 then ({ t | nib = i.sym, state = d1 }, zero)
  | s.state == d1 then
    (if zext s.cnt + 1 == (zext s.length : [8]) then (abort o, { octet | endValid = True, crcOk = verdict o
                                                                , ackReq = o.ackReq, seq = o.seq })
     else (o, octet))
  else (t, zero)
  where
    t = { s | target = s.target + (if i.off == 1 then 159 else if i.off == 2 then 161 else 160) }
    abort x = { x | state = search, armed = False, resume = s.target + zext resumeAfter, inwin = False }
    weak = i.best > nbits - tSym
    z = { t | zeros = s.zeros + 1 }
    // the PHR: the length is its low 7 bits
    len = drop`{1} i.sym # s.nib
    h = { t | length = len, cnt = 0, crc = 0, ackReq = False, seq = 0 }
    start = { (zero : Event) | sof = True, length = len, rssi = s.rssi }
    // a PSDU octet: into the FCS register, and its fields
    b = i.sym # s.nib
    o = { t | crc = crcByte s.crc b, cnt = s.cnt + 1, state = d0
            , ackReq = if s.cnt == 0 then b ! 5 else s.ackReq, seq = if s.cnt == 2 then b else s.seq }
    octet = { (zero : Event) | byteValid = True, byte = b }
    verdict x = x.crc == 0 /\ x.length >= drop minLenCrc
```

### Invariant

`valid` holds on every clock, whatever the input; the proof against the gateware establishes it as well. It bounds
the state to the seven numbers and the search window's best count to a hit.

```cryptol
valid : Receiver -> Bit
valid s = s.state <= 6 /\ s.bestH <= hmax
```

## Round trip

`receive` gives the receiver one strong decision per symbol of a PPDU, as a search that has just locked on the
first preamble symbol would see them (sample numbers are left out: no target is ever reached).

```cryptol
locked : Receiver
locked = { idle | state = pre, target = 1 }

receive : {n} (fin n) => [n]Symbol -> [n]Event
receive syms = drop`{1} [ e | (_, e) <- steps ]
  where steps = [(locked, zero)] #
                [ frame s { (zero : Sample) | valid = True, n = 2, decided = True, sym = y } | (s, _) <- steps | y <- syms ]
```

For a PSDU of three octets and its FCS, the receiver reports the start with the length after the PHR, the five
octets one per two symbols, and the end with a good FCS on the last one. (The first preamble symbol went to the
search, hence `drop`{1}`.) `:check roundTrip` tests this on random PSDUs.

```cryptol
property roundTrip (payload : [3][8]) =
     (events @ 10).sof /\ (events @ 10).length == 5
  /\ [ (events @ k).byte | k <- [12, 14 .. 20 : [8]] ] == psdu
  /\ [ e.byteValid | e <- events ] == zero # 0b0101010101
  /\ [ e.endValid | e <- events ] == zero # 0b1
  /\ (events ! 0).crcOk
  where psdu = payload # [drop c, take c] where c = fcs payload
        events = receive (drop`{1} (ppdu psdu))
```
