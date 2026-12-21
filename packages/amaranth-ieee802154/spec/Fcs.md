# IEEE 802.15.4 frame check sequence

IEEE 802.15.4 is the radio standard underneath Zigbee and Thread. Every frame it sends ends in a 16-bit checksum,
the frame check sequence (FCS), so that a receiver can throw away frames that were damaged on the air. This file
is the specification of that checksum, written for someone who knows software and is curious about the radio
side.

It is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: Cryptol is a small functional language,
close to Haskell, whose types are bit widths (`[16]` is a 16-bit word, `[n][8]` a list of n bytes). The code
blocks are the specification and they run: `cryptol Fcs.md`, then for example `fcs [0x02, 0x00, 0x6A]`. The
byte-at-a-time version that the FPGA receiver and transmitter share (`amaranth_ieee802154.rx.crc16_byte`) is
formally proved to compute exactly what is written here (`formal/`, proof `crc16_byte`).

After IEEE Std 802.15.4-2020, section 7.2.11.

```cryptol
module Fcs where
```

## The definition

The FCS is a CRC (cyclic redundancy check). The mathematical definition: read the frame's bits as the
coefficients of a very long polynomial, divide by a fixed "generator" polynomial, and keep the remainder. All
arithmetic is on single bits, where addition is XOR. Cryptol can write the generator down as it appears in the
standard:

```cryptol
generator : [17]
generator = <| x^^16 + x^^12 + x^^5 + 1 |>
```

Nobody implements a CRC by long division. Dividing by a fixed polynomial one bit at a time comes down to a 16-bit
register that is shifted one place per message bit and, depending on the bit that falls out, XORed with the
generator. That is a handful of gates in hardware and a few instructions in software.

Two details fix the exact form. The register starts at zero. And bytes go on the air least significant bit
first, so the register is kept "mirrored": bit 0 is the bit that goes out first, each step shifts it one place
down, and the generator is mirrored to match. (`drop generator` leaves out the x^16 term, which is the bit that
falls out; reversed, what remains is the constant 0x8408 found in every implementation of this CRC.)

```cryptol
type Crc = [16]

crcBit : Crc -> Bit -> Crc
crcBit crc bit = (crc >> 1) ^ (if (crc ! 0) ^ bit then reverse (drop generator) else zero)
```

One byte is eight such steps, least significant bit first (`reverse`, because Cryptol writes the most
significant bit first), and a frame is its bytes in order. `foldl` is the usual left fold.

```cryptol
crcByte : Crc -> [8] -> Crc
crcByte crc byte = foldl crcBit crc (reverse byte)

fcs : {n} (fin n) => [n][8] -> Crc
fcs frame = foldl crcByte zero frame
```

The FCS is appended to the frame, low byte first. Under the name CRC-16/KERMIT this same checksum turns up in
many other protocols.

## Checking a received frame

The receiver does not compute the FCS and compare. It runs the same register over the whole frame including the
FCS at the end, and looks for zero: for any frame, appending its own FCS brings the register back to zero. That
is a property of the definition above, stated here for frames of 5 bytes; `:prove appendedFcsGivesZero` has
Cryptol prove it for every one of the 2^40 such frames.

```cryptol
property appendedFcsGivesZero (frame : [5][8]) = fcs (frame # [drop c, take c]) == zero
  where c = fcs frame
```
