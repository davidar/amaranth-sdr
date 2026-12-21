# Bluetooth LE packets: whitening, bytes, length, CRC

This is the specification of what a Bluetooth Low Energy packet looks like as a sequence of bits, and of how a
receiver turns those bits back into bytes. It is written for someone who knows software and is curious about the
radio side; no hardware background is assumed.

The file is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module. Cryptol is a small functional
language, close to Haskell, whose types are bit widths: `[8]` is a byte, `[24]` a 24-bit word, `[n][8]` a list of
n bytes. The prose here is the documentation and the code blocks are the specification itself. They run: load
the file with `cryptol Link.md` and try `transmit 37 0x555555 [0x40, 0x00]`. The FPGA receiver in this package,
`BleRx`, is formally proved to behave as the code below says, for every possible input (`formal/`, proof
`blerx_link`).

Nothing here describes how the FPGA design is built. It follows the Bluetooth Core Specification, Vol 6 Part B,
sections 2.1 (packet format), 3.1.1 (CRC) and 3.2 (whitening).

```cryptol
module Link where
```

## The packet

A radio sends one bit at a time. A BLE packet at the basic 1 Mbit/s rate is this sequence of bits, first on the
left:

```text
preamble (8 bits) | access address (32 bits) | PDU (2 + length bytes) | CRC (24 bits)
                                              \_________ whitened ___________________/
```

- The **preamble** is 01010101 or 10101010. It carries no information; it gives the receiver a moment to lock on
  to the signal before anything important arrives.
- The **access address** says whose packet this is, a bit like a port number. All advertising packets (the
  "I am here" broadcasts) use 0x8E89BED6; each connection between two devices picks a random one.
- The **PDU** is the payload as far as this layer cares: a header byte, a length byte, then `length` more bytes.
- The **CRC** is a checksum over the PDU, so that the receiver can tell a damaged packet from a good one.
- **Whitening** scrambles the PDU and CRC bits, for a reason explained below.

Bytes are sent least significant bit first.

A receiver has two quite different jobs. The first is to notice, in a noisy radio signal, that a preamble and an
access address just went by. That is signal processing and statistics, and it is not specified here. The second
starts once that has happened: someone says "a packet starts now, on this channel", and then hands over one bit
at a time. That is this file.

## Whitening

Radios are bad at long runs of the same bit. The receiver keeps its sense of timing, and of where "0" ends and
"1" begins, from the changes in the signal, and a payload of a hundred zero bytes would give it none. So before
sending, the bits are XORed with a fixed pseudo-random sequence, and the receiver XORs with the same sequence to
get them back. It is not encryption: the sequence depends only on the radio channel number, which everyone knows.

The sequence comes from a linear-feedback shift register (LFSR), the hardware world's cheap random number
generator: a few bits of state, shifted along one place per step, with one XOR. Here the state is 7 bits. The
standard numbers them "position 0" to "position 6"; position k is bit k of the word below (`x ! k` in Cryptol).

The state starts with position 0 set to 1 and positions 1 to 6 holding the channel number (0 to 39), most
significant bit in position 1. Because of that leading 1 the state is never all zeros, which matters: all zeros
is the one state an LFSR never leaves.

```cryptol
type Lfsr = [7]

whiteningStart : [6] -> Lfsr
whiteningStart channel = reverse channel # [True]
```

One step: the bit in position 6 is the output. Every bit moves up one position, and the output bit is fed back in
at position 0 and also XORed into position 4.

```cryptol
whiteningStep : Lfsr -> (Bit, Lfsr)
whiteningStep lfsr = (out, (lfsr << 1) ^ (if out then 0b0010001 else zero))
  where out = lfsr ! 6
```

The whole sequence for a channel, as an endless list. (Cryptol is lazy, so `[inf]` is fine; `states` is defined
in terms of itself, the way one writes the Fibonacci numbers in Haskell.)

```cryptol
whitening : [6] -> [inf]
whitening channel = [ l ! 6 | l <- states ]
  where states = [whiteningStart channel] # [ (whiteningStep l).1 | l <- states ]
```

## CRC

A CRC (cyclic redundancy check) is a checksum that is good at catching the kinds of damage radios cause. The
mathematical definition is "treat the message as a huge polynomial with 0/1 coefficients and take the remainder
after dividing by a fixed polynomial". The practical definition, the one everybody implements, is another shift
register: feed the message bits through it one at a time, and whatever is left in the register at the end is the
checksum.

BLE uses a 24-bit register and the polynomial x^24 + x^10 + x^9 + x^6 + x^4 + x^3 + x + 1. Cryptol can write a
polynomial as a bit pattern directly; the x^24 term is the bit that falls off the top of the register, so it is
left out.

The register does not start at zero. It starts at a value called CRCInit: 0x555555 for advertising packets, and
for a connection a value the two devices agreed when they connected. (So a receiver following the wrong
connection sees every CRC fail.)

```cryptol
type Crc = [24]

crcPoly : Crc
crcPoly = <| x^^10 + x^^9 + x^^6 + x^^4 + x^^3 + x + 1 |>

crcStep : Crc -> Bit -> Crc
crcStep crc bit = (crc << 1) ^ (if (crc ! 23) ^ bit then crcPoly else zero)
```

## Sending

Now a whole packet, after the access address, is short to write down. Take the PDU's bytes, each least
significant bit first (`reverse`, because Cryptol writes the most significant bit first). Run them through the
CRC register and append what is left in it: as a 24-bit word, its first bit is position 23, which is the order
the standard sends it in. XOR the lot with the whitening sequence.

The type says that n bytes in give 8n + 24 bits out, and Cryptol checks that the code agrees.

```cryptol
transmit : {n} (fin n) => [6] -> Crc -> [n][8] -> [8 * n + 24]
transmit channel crcInit pdu = (bits # crc) ^ take (whitening channel)
  where bits = join (map reverse pdu)
        crc  = foldl crcStep crcInit bits
```

## Receiving

The receiver is the same computation backwards, but it has to work bit by bit as the bits arrive, and it does not
know how long the packet is until the length byte has gone by. So it is written as a state machine: a record of
what it remembers, and a function from (state, next bit) to (new state, what happened).

What it remembers:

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

What one step can report: a PDU byte is complete (the header and length bytes are reported too, the CRC is not),
or the packet has ended, with a verdict on its CRC.

```cryptol
type Event = { byteValid : Bit, byte : [8], endValid : Bit, crcOk : Bit }

nothing : Event
nothing = zero
```

A packet starts with fresh state:

```cryptol
begin : [6] -> Crc -> Receiver
begin channel crcInit = { zero | inFrame = True, lfsr = whiteningStart channel, crc = crcInit }
```

One received bit. It is un-whitened first. Then there are three cases, tried in this order:

1. We are past the PDU, so this is a CRC bit. Compare it with the next bit our own CRC register would send. After
   24 of them the packet is over, and the CRC was good if all 24 matched.
2. It is a PDU bit that does not complete a byte. Feed it to the CRC register and put it in its place in the byte.
3. It completes a byte. Report the byte. The second byte of the PDU is the length, and the PDU is over after
   2 + length bytes.

The length byte is believed as received. If it was damaged, the packet "ends" in the wrong place and the CRC
fails, which is the right outcome. Nothing ends a packet early, so a packet is at most 2 + 255 bytes and 24 CRC
bits long.

A note on reading the code: there is no assignment in Cryptol. `{ s | nbit = 5 }` is a copy of the record `s`
with one field changed. The outcome is at the top, and the named pieces it is built from are in the `where`
block underneath.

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

### One tick of the clock

The FPGA does not work "one received bit at a time"; it works one clock tick at a time (120 million a second
here), and in most ticks nothing arrives. So that the specification can be compared with it tick for tick, this
wraps `receiveBit` in a function that is called on every tick with whatever the signal-processing front end has
to say:

- `start`: a preamble and access address were just found; use this `channel` and `crcInit` for the packet.
- `bitValid`: `airBit` is the next bit of the packet, as received (still whitened).

Both can be true in the same tick. Usually neither is. The front end does not look for a new packet until the
current one has ended, so `start` never comes in the middle of one.

```cryptol
type Demod = { start : Bit, channel : [6], crcInit : Crc, bitValid : Bit, airBit : Bit }

tick : Receiver -> Demod -> (Receiver, Event)
tick s i = if s'.inFrame /\ i.bitValid then receiveBit s' i.airBit else (s', nothing)
  where s' = if i.start then begin i.channel i.crcInit else s
```

### What is always true

An invariant: a statement about the state that holds at every tick, whatever arrives. The proof against the FPGA
design establishes this as well. It is what guarantees the counters above never overflow their bit widths, which
in Cryptol (as in C with unsigned integers) would silently wrap around.

```cryptol
valid : Receiver -> Bit
valid s = s.nbyte <= 257 /\ s.ncrc <= 24
       /\ (s.inFrame ==> s.ncrc < 24 /\ (~ s.inCrc /\ s.nbyte >= 2 ==> s.nbyte < 2 + zext s.length))
```

## Receiving what was sent

To tie the two halves together: feed the bits `transmit` produces into the receiver, one per tick.

```cryptol
receive : {n} (fin n) => [6] -> Crc -> [n] -> [n]Event
receive channel crcInit air = drop`{1} [ e | (_, e) <- steps ]
  where steps = [(begin channel crcInit, nothing)] #
                [ tick s { start = False, channel = channel, crcInit = crcInit, bitValid = True, airBit = b }
                | (s, _) <- steps | b <- air ]
```

For a PDU with three payload bytes, on any channel and with any CRCInit, the receiver reports exactly the five
bytes that were sent, one every eighth bit, then the end of the packet on the last bit with a good CRC, and
nothing else. `:check roundTrip` in Cryptol tests this on random packets.

```cryptol
property roundTrip (channel : [6]) (crcInit : Crc) (header : [8]) (payload : [3][8]) =
     [ (events @ k).byte | k <- [7, 15 .. 39 : [8]] ] == pdu
  /\ [ e.byteValid | e <- events ] == join (repeat`{5} 0b00000001) # zero
  /\ [ e.endValid | e <- events ] == zero # 0b1
  /\ (events ! 0).crcOk
  where pdu    = [header, 3] # payload
        events = receive channel crcInit (transmit channel crcInit pdu)
```
