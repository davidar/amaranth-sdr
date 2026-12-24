# Bluetooth LE link layer: framing, whitening, CRC

The bit-level format of a Bluetooth LE packet on the uncoded 1 Mbit/s PHY, and the receiver that recovers bytes
from it once the access address has been found. After the Bluetooth Core Specification, Vol 6 Part B, sections
2.1 (packet format), 3.1.1 (CRC) and 3.2 (whitening).

This file is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: the code blocks are the
specification, and `cryptol Link.md` loads them (try `transmit 37 0x555555 [0x40, 0x00]`). The gateware receiver
`BleRx` is formally proved to follow `tick` below for every input (`formal/`, proof `blerx_link`), and so is
every bin of the folded receiver `BleRxBank` (proof `blerxbank_link`). The notation
is summarised in [formal/CRYPTOL.md](../../../formal/CRYPTOL.md).

```cryptol
module Link where
```

## Packet format

In transmission order:

```text
preamble (8 bits) | access address (32 bits) | PDU (2 + length bytes) | CRC (24 bits)
                                              \_________ whitened ___________________/
```

- Preamble: alternating bits, 01010101 or 10101010. It carries no information; the receiver's gain and timing
  settle during it.
- Access address: identifies the link. 0x8E89BED6 for advertising, chosen at random for each connection.
- PDU: a header byte, a length byte, then `length` bytes of payload.
- CRC: 24 bits, over the PDU.

Bytes are sent least significant bit first.

Finding the preamble and access address in the sampled signal is the demodulator's job and is not specified
here. This file starts where that ends: an indication that a packet starts, with its channel number, and then
one bit at a time.

## Whitening

A receiver recovers bit timing and its decision threshold from the transitions in the signal, so a long run of
equal bits degrades it. The PDU and CRC are therefore XORed with a pseudo-random sequence, and the receiver XORs
with the same sequence to undo it. The sequence depends only on the channel number; it is not a cipher.

It is the output of a 7-bit linear-feedback shift register with polynomial x^7 + x^4 + 1. The standard numbers
the register's positions 0 to 6; position k is bit k of the word here (`x ! k`). Initially position 0 is 1 and
positions 1 to 6 hold the channel index, most significant bit in position 1. The fixed 1 excludes the all-zero
state, which the register would never leave.

```cryptol
type Lfsr = [7]

whiteningStart : [6] -> Lfsr
whiteningStart channel = reverse channel # [True]
```

Each step outputs position 6, moves every bit up one position, and feeds the output into position 0 and, by
XOR, into position 4.

```cryptol
whiteningStep : Lfsr -> (Bit, Lfsr)
whiteningStep lfsr = (out, (lfsr << 1) ^ (if out then 0b0010001 else zero))
  where out = lfsr ! 6
```

The sequence for a channel:

```cryptol
whitening : [6] -> [inf]
whitening channel = [ l ! 6 | l <- states ]
  where states = [whiteningStart channel] # [ (whiteningStep l).1 | l <- states ]
```

## CRC

A 24-bit CRC with polynomial x^24 + x^10 + x^9 + x^6 + x^4 + x^3 + x + 1, computed by shift register over the
PDU bits in transmission order. The x^24 term is the bit shifted out, so it is not part of the constant.

The register is preset to CRCInit: 0x555555 on the advertising channels, and a value agreed at connection setup
otherwise. A receiver with the wrong CRCInit therefore rejects every packet.

```cryptol
type Crc = [24]

crcPoly : Crc
crcPoly = <| x^^10 + x^^9 + x^^6 + x^^4 + x^^3 + x + 1 |>

crcStep : Crc -> Bit -> Crc
crcStep crc bit = (crc << 1) ^ (if (crc ! 23) ^ bit then crcPoly else zero)
```

## Transmit

The bits after the access address: the PDU's bytes, each least significant bit first, then the CRC register
from position 23 down, all XORed with the whitening sequence.

```cryptol
transmit : {n} (fin n) => [6] -> Crc -> [n][8] -> [8 * n + 24]
transmit channel crcInit pdu = (bits # crc) ^ take (whitening channel)
  where bits = join (map reverse pdu)
        crc  = foldl crcStep crcInit bits
```

## Receive

The receiver consumes one bit per step and is written as a state machine, since the length of the packet is
known only once its second byte has arrived.

State:

```cryptol
type Receiver =
  { inFrame : Bit                   // between the start and the last CRC bit
  , lfsr : Lfsr, crc : Crc          // the whitening and CRC registers
  , byte : [8], nbit : [3]          // the bits of the current byte so far, in place, and how many that is
  , nbyte : [9]                     // whole PDU bytes received
  , length : [8]                    // the PDU's length byte, once received (nbyte >= 2)
  , inCrc : Bit                     // the PDU is complete; the bits arriving now are the CRC
  , ncrc : [5]                      // CRC bits received
  , mismatch : Bit }                // one of them was not what the CRC register sent
```

What a step can report: a completed PDU byte (the header and length bytes included, the CRC not), or the end of
the packet with the CRC verdict.

```cryptol
type Event = { byteValid : Bit, byte : [8], endValid : Bit, crcOk : Bit }

nothing : Event
nothing = zero
```

State at the start of a packet:

```cryptol
begin : [6] -> Crc -> Receiver
begin channel crcInit = { zero | inFrame = True, lfsr = whiteningStart channel, crc = crcInit }
```

A received bit is de-whitened, and is then one of:

1. A CRC bit, the PDU being complete. It is compared with the corresponding bit of the local CRC register. The
   packet ends after 24 of them, and the CRC is good if all 24 matched.
2. A PDU bit that does not complete a byte. It enters the CRC register and the byte being assembled.
3. A PDU bit that completes a byte. The byte is reported. The second byte is the length, and the PDU ends after
   2 + length bytes.

The length byte is taken as received: if it was corrupted, the packet ends in the wrong place and the CRC fails.
Nothing in the bits ends a packet early (only the user can, with `abort` below), so a packet runs for at most
2 + 255 bytes and the CRC.

```cryptol
receiveBit : Receiver -> Bit -> (Receiver, Event)
receiveBit s airBit =
  if s.inCrc then
    if s.ncrc == 23 then ({ inCrc | inFrame = False }, { nothing | endValid = True, crcOk = ~ mismatch' })
                    else (inCrc, nothing)
  | s.nbit < 7 then ({ inPdu | nbit = s.nbit + 1 }, nothing)
  else ({ inPdu | byte = 0, nbit = 0, nbyte = nbyte', length = length'
                , inCrc = nbyte' >= 2 /\ nbyte' == 2 + zext length' }
       , { nothing | byteValid = True, byte = byte' })
  where
    (key, lfsr') = whiteningStep s.lfsr
    bit   = airBit ^ key
    s'    = { s | lfsr = lfsr' }
    // a CRC bit: compared with what the register sends next
    mismatch' = s.mismatch || (bit != s.crc ! 23)
    inCrc     = { s' | crc = s.crc << 1, ncrc = s.ncrc + 1, mismatch = mismatch' }
    // a PDU bit: into the CRC and into the byte, least significant bit first
    byte'   = s.byte || ((zext [bit]) << s.nbit)
    inPdu   = { s' | crc = crcStep s.crc bit, byte = byte' }
    nbyte'  = s.nbyte + 1
    length' = if nbyte' == 2 then byte' else s.length
```

### Per clock

The gateware is compared with this specification clock by clock, so `tick` wraps `receiveBit` as a function of
what the demodulator presents on one clock:

- `start`: the access address was found; `channel` and `crcInit` apply to the packet now beginning.
- `bitValid`: `airBit` is the next bit of the packet, still whitened.
- `abort`: the receiver's user gives up on the packet, for instance because its length byte is out of range
  for the link. The packet ends at the end of this clock, with no end event and no CRC verdict, and the
  receiver goes back to waiting for a start. A byte or an end that this clock's bit completes is still reported:
  the abort takes effect after it. Outside a packet `abort` does nothing.

Any of them may be set on the same clock, and on most clocks none is. The demodulator does not search for a
packet while one is in progress, so `start` does not occur mid-packet.

`BleRx` behaves this way (`abort` in `amaranth_ble/rx.py`): it returns to sync search at once, and the next
start sets up the bit-level state afresh. Its sample ring and timing run on untouched, so the search resumes on
the true recent past of the signal.

```cryptol
type Demod = { start : Bit, channel : [6], crcInit : Crc, bitValid : Bit, airBit : Bit, abort : Bit }

tick : Receiver -> Demod -> (Receiver, Event)
tick s i = if i.abort /\ s''.inFrame then ({ s'' | inFrame = False }, e) else (s'', e)
  where s' = if i.start then begin i.channel i.crcInit else s
        (s'', e) = if s'.inFrame /\ i.bitValid then receiveBit s' i.airBit else (s', nothing)
```

### Invariant

`valid` holds on every clock, whatever the input; the proof against the gateware establishes it as well. It
bounds the counters, whose fixed-width arithmetic would otherwise wrap silently.

```cryptol
valid : Receiver -> Bit
valid s = s.nbyte <= 257 /\ s.ncrc <= 24
       /\ (s.inFrame ==> s.ncrc < 24 /\ (~ s.inCrc /\ s.nbyte >= 2 ==> s.nbyte < 2 + zext s.length))
```

## Round trip

`receive` runs the receiver over a sequence of bits, one per clock.

```cryptol
receive : {n} (fin n) => [6] -> Crc -> [n] -> [n]Event
receive channel crcInit air = drop`{1} [ e | (_, e) <- steps ]
  where steps = [(begin channel crcInit, nothing)] #
                [ tick s { start = False, channel = channel, crcInit = crcInit, bitValid = True, airBit = b
                       , abort = False }
                | (s, _) <- steps | b <- air ]
```

For a PDU with three payload bytes, on any channel and with any CRCInit, the receiver reports the five bytes
sent, one on every eighth bit, then the end of the packet with a good CRC on the last bit, and nothing else.
`:check roundTrip` tests this on random packets.

```cryptol
property roundTrip (channel : [6]) (crcInit : Crc) (header : [8]) (payload : [3][8]) =
     [ (events @ k).byte | k <- [7, 15 .. 39 : [8]] ] == pdu
  /\ [ e.byteValid | e <- events ] == join (repeat`{5} 0b00000001) # zero
  /\ [ e.endValid | e <- events ] == zero # 0b1
  /\ (events ! 0).crcOk
  where pdu    = [header, 3] # payload
        events = receive channel crcInit (transmit channel crcInit pdu)
```
