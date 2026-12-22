# IEEE 802.15.4 frame check sequence

The 16-bit CRC that ends every IEEE 802.15.4 frame (IEEE Std 802.15.4-2020, section 7.2.11). The same CRC is
known elsewhere as CRC-16/KERMIT.

This file is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: the code blocks are the
specification, and `cryptol Fcs.md` loads them (try `fcs [0x02, 0x00, 0x6A]`). The byte update shared by the
gateware receiver and transmitter, `amaranth_ieee802154.rx.crc16_byte`, is formally proved equal to `crcByte`
below (`formal/`, proof `crc16_byte`). The notation is summarised in
[formal/CRYPTOL.md](../../../formal/CRYPTOL.md).

```cryptol
module Fcs where
```

## Definition

The FCS is the remainder of the frame, read as a polynomial with coefficients modulo 2, on division by the
generator:

```cryptol
generator : [17]
generator = <| x^^16 + x^^12 + x^^5 + 1 |>
```

It is computed with a 16-bit register, preset to zero, that takes one step per bit of the frame. Bytes are
transmitted least significant bit first, so the register is kept bit-reversed: bit 0 is the first bit out, a
step shifts right, and the generator is reversed to match. `drop generator` removes the x^16 term, which is the
bit shifted out; reversed, the rest is the constant 0x8408.

```cryptol
type Crc = [16]

crcBit : Crc -> Bit -> Crc
crcBit crc bit = (crc >> 1) ^ (if (crc ! 0) ^ bit then reverse (drop generator) else zero)
```

A byte is eight steps, least significant bit first, and a frame is its bytes in order. The FCS is appended to
the frame low byte first.

```cryptol
crcByte : Crc -> [8] -> Crc
crcByte crc byte = foldl crcBit crc (reverse byte)

fcs : {n} (fin n) => [n][8] -> Crc
fcs frame = foldl crcByte zero frame
```

## Checking a frame

A receiver runs the register over the whole frame, FCS included, and accepts if the result is zero: appending a
frame's own FCS returns the register to zero. Stated here for 5-byte frames, which `:prove` covers exhaustively.

```cryptol
property appendedFcsGivesZero (frame : [5][8]) = fcs (frame # [drop c, take c]) == zero
  where c = fcs frame
```
