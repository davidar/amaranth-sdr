# Cryptol, as far as the specifications use it

The specifications in `packages/*/spec/` are written in [Cryptol](https://github.com/GaloisInc/cryptol), a small
pure functional language for describing computations on bits. Its syntax is close to Haskell's. This page covers
the parts of it the specifications use, and is itself a Cryptol file: `cryptol CRYPTOL.md` loads it, and
`:prove` then proves every `property` below. The full language is in
[Programming Cryptol](https://github.com/GaloisInc/cryptol/tree/master/docs).

A Markdown file is a Cryptol module when it has code blocks fenced as `cryptol`; everything else is commentary.

```cryptol
module CrashCourse where
```

## Types are widths

`Bit` is one bit (`True`, `False`). `[8]` is a sequence of 8 bits, used as an 8-bit number. `[4][8]` is a
sequence of four of those. Tuples and records are as in Haskell; a record field is read with `.`, a tuple
component with `.0`, `.1`.

A hex or binary literal has the width of its digits: `0x3` is a `[4]`, `0b101` a `[3]`. A decimal literal takes
whatever width its context gives it, or is given one with a type annotation.

```cryptol
type Header = { kind : [4], length : [8] }

example : Header
example = { kind = 0x3, length = 20 }

property literals = example.length == 0x14 /\ (0x3 : [4]) == 0b0011 /\ (3 : [24]) == 0x000003
```

`{ r | length = 5 }` is the record `r` with one field replaced.

## Arithmetic wraps, and has no sign

`+`, `-`, `*` work modulo 2^n on `[n]`, like unsigned integers in C. Nothing widens automatically: to get a
16-bit product of two bytes, widen the operands first.

A `[n]` has no signedness. It is in the operation: `<`, `>>`, `/` treat their operands as unsigned, and `<$`,
`>>$`, `/$` as two's complement. To widen there are two functions, and the target width comes from the type:

- `zext` pads with zeros (the value as an unsigned number is kept);
- `sext` copies the top bit (the value as a signed number is kept).

`drop` (below) narrows, keeping the low bits.

```cryptol
property wraps        = (200 : [8]) + 100 == 44
property widening     = zext (0xF0 : [8]) == (0x00F0 : [16]) /\ sext (0xF0 : [8]) == (0xFFF0 : [16])
property signedShift  = (0xF0 : [8]) >> 2 == 0x3C /\ (0xF0 : [8]) >>$ 2 == 0xFC
property signedOrder  = (0xF0 : [8]) > 1 /\ (0xF0 : [8]) <$ 1
property product      = (sext (0xF0 : [8]) : [16]) * sext (0x10 : [8]) == - 256
```

Bitwise operators are `&&`, `||`, `^` (XOR) and `~`. On single bits the same things are usually written `/\`,
`\/`, `^`, `~`, and `==>` is implication. `zero` is all zeros at any type, so `~zero` is all ones.

## Sequences, most significant bit first

A number is a sequence of bits with the most significant first. Element 0 is therefore the *top* bit:

- `x @ i` is element i counting from the front, `x ! i` from the back, so `x ! 0` is the least significant bit;
- `a # b` joins two sequences (`a` becomes the high part);
- `take` and `drop` keep or remove elements at the front, and how many comes from the type, or is given
  explicitly as in ``take`{4} x``;
- `split` cuts a sequence into equal parts and `join` is the inverse; `reverse` reverses.

The same functions work on sequences of anything, which is how a specification moves between bytes and bits.

```cryptol
property indexing = (0x80 : [8]) @ 0 == True /\ (0x01 : [8]) ! 0 == True
property joining  = (0xA : [4]) # (0x5 : [4]) == 0xA5
property halves   = take`{4} (0xA5 : [8]) == 0xA /\ drop`{4} (0xA5 : [8]) == 0x5
property bytes    = split 0x1234 == [0x12, 0x34 : [8]] /\ join [0x12, 0x34 : [8]] == 0x1234
property lsbFirst = reverse (0b0001 : [4]) == 0b1000
```

`<| x^^4 + x + 1 |>` is a polynomial with one-bit coefficients written as a bit pattern, here `0b10011`. The
CRC specifications state their generators this way.

```cryptol
property polynomial = <| x^^4 + x + 1 |> == (0b10011 : [5])
```

## Building sequences

`[1, 2, 3]` is a literal and `[0 .. 7]` a range. A comprehension has one or more arms: arms separated by `|`
run in parallel, like `zip`, and generators separated by `,` within an arm nest.

```cryptol
property comprehension = [ 2 * x | x <- [1, 2, 3 : [8]] ] == [2, 4, 6]
property parallel      = [ x + y | x <- [1, 2, 3 : [8]] | y <- [10, 20, 30] ] == [11, 22, 33]
property summing       = sum [ x * y | x <- [1, 2, 3 : [8]] | y <- [10, 20, 30] ] == 140
```

Sequences can be infinite (`[inf]`), and evaluation is lazy, so a sequence may be defined in terms of itself.
This is how a specification writes the successive states of a shift register: the first state, followed by the
step function applied to every state.

```cryptol
counter : [inf][8]
counter = [0] # [ c + 3 | c <- counter ]

property stream = take counter == [0, 3, 6, 9]
```

`foldl f start xs` is the left fold.

## Definitions

A function is defined by equations, with its type above it. Local definitions follow in a `where` block.
Lambdas are `\x -> ...`. There are no statements, loops or assignment: a state machine is a function from a
state and an input to a new state and an output.

Widths can be type variables. They are introduced in braces, constrained before `=>`, and may appear in
arithmetic in the types; `fin n` says that n is finite. An explicit width is passed with a backtick.

```cryptol
average : {n} (fin n, n >= 1) => [n] -> [n] -> [n]
average a b = drop (total >> 1)
  where total = zext a + zext b : [n + 1]

property averaging = average 250 (252 : [8]) == 251 /\ average`{4} 15 15 == 15
```

## Properties

A `property` is a boolean function. `:prove name` hands it to an SMT solver and proves it for all arguments, or
prints a counterexample; `:check name` tests it on random arguments, for the cases where the solver does not
finish. The specifications state what they expect to be true of themselves this way.

```cryptol
property averageIsBetween (a : [8]) (b : [8]) = a <= b ==> a <= average a b /\ average a b <= b
```
